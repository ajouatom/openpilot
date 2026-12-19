#!/usr/bin/env python3
"""Prepare the pinned C3X/C4 AGNOS artifact on a PC. No network, device I/O or flashing."""

import argparse
import hashlib
import json
import lzma
import re
import shutil
import stat
import zipfile
from pathlib import Path

# ajouatom/agnos-builder, Actions run 50452228671, artifact 17295539522.
ZIP_SHA256 = "f26e66a540ee692b2d7807aba9f03eaf02e660e7de4545f31c0127e553933346"
VERSION = "20.8-carrot-bt1"
PROVENANCE = {
  "builder_commit": "5c2b04a79c801e26439d9ed0c9bce07e43b7e196",
  "kernel_base": "17cbf506c481e84827f309d5f55f7df71a0694f7",
  "agnos_version": VERSION,
  "openpilot_manifest_commit": "270da7f94ec42c473b6436263a91e2b8f195d49d",
}
BASE = f"https://github.com/ajouatom/agnos-builder/releases/download/agnos-{VERSION}"
MANIFEST = "agnos-c3x-c4.json"
METADATA = ("VERSION", "PROVENANCE", "SHA256SUMS", "UPSTREAM", "BLUETOOTH.md", MANIFEST)
PARTITIONS = ["xbl", "xbl_config", "abl", "aop", "devcfg", "boot", "system"]
IMAGE = re.compile(r"(boot-c3x-c4|boot-c3-c3clone|system)-[0-9a-f]{64}\.img\.xz")
SHA256 = re.compile(r"[0-9a-f]{64}")


def verify_contents(archive: zipfile.ZipFile) -> tuple[dict[str, str], dict[str, str]]:
  """Check the builder's flat file layout. Never extract paths supplied by the archive."""
  names = set()
  images = set()
  for entry in archive.infolist():
    name = entry.filename
    if entry.orig_filename != name or name in names or stat.S_IFMT(entry.external_attr >> 16) not in (0, stat.S_IFREG):
      raise ValueError(f"unsafe or duplicate ZIP entry: {name!r}")
    names.add(name)
    if match := IMAGE.fullmatch(name):
      images.add(match[1])
    elif name not in (*METADATA, "agnos-c3-c3clone.json") or entry.file_size > 1024 * 1024:
      raise ValueError(f"unexpected ZIP entry: {name!r}")
  if len(names) != len(METADATA) + 4 or images != {"boot-c3x-c4", "boot-c3-c3clone", "system"}:
    raise ValueError("unexpected AGNOS artifact layout")

  sums = {}
  for line in archive.read("SHA256SUMS").decode("ascii").splitlines():
    digest, _, name = line.partition("  ")
    if not SHA256.fullmatch(digest) or name in sums:
      raise ValueError("invalid SHA256SUMS")
    sums[name] = digest
  if sums.keys() != names - {"SHA256SUMS"}:
    raise ValueError("SHA256SUMS does not cover the artifact")

  provenance = archive.read("PROVENANCE").decode("ascii").splitlines()
  if len(provenance) != len(PROVENANCE) or dict(line.split("=", 1) for line in provenance) != PROVENANCE:
    raise ValueError("unexpected builder provenance")
  if archive.read("VERSION") != (VERSION + "\n").encode():
    raise ValueError("wrong AGNOS version")

  manifest = json.loads(archive.read(MANIFEST))
  if [p["name"] for p in manifest] != PARTITIONS:
    raise ValueError("unexpected partition layout")
  cache = {}
  for part in manifest[-2:]:
    name = part["name"]
    prefix = "boot-c3x-c4" if name == "boot" else "system"
    asset = f"{prefix}-{part['hash_raw']}.img.xz"
    digest = part["compressed_hash"]
    if part["url"] != f"{BASE}/{asset}" or not SHA256.fullmatch(digest) or sums.get(asset) != digest:
      raise ValueError(f"invalid C3X/C4 {name} asset")
    if archive.getinfo(asset).file_size != part["compressed_size"] or part["compressed_size"] <= 0:
      raise ValueError(f"invalid {name} compressed size")
    cache[asset] = f"cache/{name}-{digest}.img.xz"
  return sums, cache


def add_firmware(firmware_dir: Path, output: Path, local: list[str]) -> None:
  """Verify the five non-sparse images against the pinned raw hashes, then name them for Rust's cache."""
  manifest = json.loads((output / MANIFEST).read_bytes())
  for part in manifest[:-2]:
    name = part["name"]
    matches = list(firmware_dir.glob(f"{name}-*.img.xz"))
    if len(matches) != 1 or matches[0].is_symlink() or not matches[0].is_file():
      raise ValueError(f"expected exactly one regular {name} firmware file")
    # The largest firmware partition in this pinned manifest is 3.2 MiB.
    with matches[0].open("rb") as src:
      compressed = src.read(8 * 1024 * 1024 + 1)
    digest = hashlib.sha256(compressed).hexdigest()
    filename = f"{name}-{digest}.img.xz"
    if len(compressed) > 8 * 1024 * 1024 or matches[0].name != filename:
      raise ValueError(f"invalid {name} compressed size or SHA-256 filename")
    decoder = lzma.LZMADecompressor(format=lzma.FORMAT_XZ, memlimit=128 * 1024 * 1024)
    raw = decoder.decompress(compressed, max_length=part["size"] + 1)
    if not decoder.eof or decoder.unused_data or len(raw) != part["size"]:
      raise ValueError(f"invalid {name} XZ stream or raw size")
    if part["sparse"] or hashlib.sha256(raw).hexdigest() != part["hash_raw"] or part["hash"] != part["hash_raw"]:
      raise ValueError(f"invalid {name} raw SHA-256")
    relative = f"cache/{filename}"
    with (output / relative).open("xb") as dst:
      dst.write(compressed)
    local.append(f"{digest}  {relative}\n")
    part.update(compressed_size=len(compressed), compressed_hash=digest)

  offline = (json.dumps(manifest, indent=2) + "\n").encode("utf-8")
  with (output / "agnos-offline.json").open("xb") as dst:
    dst.write(offline)
  local.append(f"{hashlib.sha256(offline).hexdigest()}  agnos-offline.json\n")


def prepare(source: Path, output: Path, firmware_dir: Path | None = None) -> None:
  if output.exists() or output.is_symlink():
    raise FileExistsError(f"output already exists: {output}")
  if not source.is_file():
    raise ValueError("expected a regular ZIP file")
  with source.open("rb") as stream:
    if hashlib.file_digest(stream, "sha256").hexdigest() != ZIP_SHA256:
      raise ValueError("ZIP SHA-256 mismatch for artifact 17295539522")
    stream.seek(0)
    with zipfile.ZipFile(stream) as archive:
      sums, cache = verify_contents(archive)
      # mkdir is exclusive, even if another preparation started during verification.
      output.mkdir(mode=0o700)
      try:
        (output / "cache").mkdir()
        local = []
        for name in archive.namelist():
          relative = name if name in METADATA else cache.get(name)
          with archive.open(name) as src:
            if relative is None:
              # Check the C3 files too, but never write them into a C3X/C4 package.
              digest = hashlib.file_digest(src, "sha256").hexdigest()
            else:
              target = output / relative
              with target.open("xb") as dst:
                shutil.copyfileobj(src, dst, length=1024 * 1024)
              with target.open("rb") as saved:
                digest = hashlib.file_digest(saved, "sha256").hexdigest()
              local.append(f"{digest}  {relative}\n")
          if name != "SHA256SUMS" and digest != sums[name]:
            raise ValueError(f"SHA256SUMS mismatch: {name}")
        if firmware_dir is not None:
          add_firmware(firmware_dir, output, local)
        # Keep the builder's SHA256SUMS intact. This list covers the renamed local files.
        (output / "SHA256SUMS.local").write_bytes("".join(local).encode("ascii"))
      except BaseException:
        shutil.rmtree(output)
        raise


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("zip", type=Path, help="carrot-agnos-20.8-bluetooth.zip from Actions artifact 17295539522")
  parser.add_argument("--output", type=Path, required=True, help="new directory under an existing parent")
  parser.add_argument("--firmware-dir", type=Path, help="folder containing five <name>-<compressed_sha256>.img.xz files")
  args = parser.parse_args()
  try:
    prepare(args.zip, args.output, args.firmware_dir)
  except (OSError, ValueError, TypeError, KeyError, lzma.LZMAError, zipfile.BadZipFile) as error:
    parser.error(str(error))
  print(f"Verified {VERSION} for C3X/C4: {args.output / MANIFEST}")
  if args.firmware_dir is None:
    print("Only boot and system are cached. The five other firmware images are not bundled.")
  else:
    print(f"All seven images cached: {args.output / 'agnos-offline.json'}")


if __name__ == "__main__":
  main()
