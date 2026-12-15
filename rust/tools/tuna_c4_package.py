"""Build or verify the release archive from PC-built AGNOS executables."""

import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import stat
import struct
import subprocess
import sys
import tarfile
import tempfile
import time


MANIFEST = "rust/tuna-c4-manifest.json"
ARCHIVE = "tuna-c4.tar.gz"
TARGET = "aarch64-unknown-linux-gnu"
DEVICE = "comma4-agnos"
SOURCE_REPOSITORY = "https://github.com/TUNAISGOD/openpilot.git"
BUILD_ARGS = "rust/ci/runtime/build-args.json"
INPUTS = "device-inputs/MANIFEST"
HELPER = "rust/tools/device_stage_update.sh"
SHA = re.compile(r"[0-9a-f]{40}")
SHA256 = re.compile(r"[0-9a-f]{64}")
BUFFER = 1024 * 1024


class PackageError(ValueError):
    pass


def git(root, *args, check=True, timeout=None):
    return subprocess.run(
        ["git", "--no-replace-objects", "-C", str(root), *args],
        stdout=subprocess.PIPE, check=check, timeout=timeout,
    )


def blob(root, commit, path):
    return git(root, "show", f"{commit}:{path}").stdout


def digest(data):
    return hashlib.sha256(data).hexdigest()


def copy_hash(src, dst=None, limit=None):
    hasher = hashlib.sha256()
    total = 0
    while chunk := src.read(BUFFER):
        total += len(chunk)
        if limit is not None and total > limit:
            raise PackageError("file exceeds its declared size")
        hasher.update(chunk)
        if dst is not None:
            dst.write(chunk)
    return {"size": total, "sha256": hasher.hexdigest()}


def describe(path):
    if not stat.S_ISREG(path.lstat().st_mode):
        raise PackageError(f"{path} must be a regular file")
    with path.open("rb") as file:
        return copy_hash(file)


def binary_names(args_data):
    args = json.loads(args_data)
    if args[args.index("--target") + 1] != TARGET or "--release" not in args:
        raise PackageError("the device build does not target ARM64 release")
    names = [args[i + 1] for i, arg in enumerate(args) if arg == "--bin"]
    names = [name for name in names if name != "openpilot-runtime-install"]
    if (
        len(names) != len(set(names))
        or "openpilot-launch" not in names
        or any(not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]*", name) for name in names)
    ):
        raise PackageError("invalid device binary list")
    return sorted(names)


def check_elf(path):
    with path.open("rb") as file:
        header = file.read(64)
        if len(header) != 64 or header[:7] != b"\x7fELF\x02\x01\x01":
            raise PackageError(f"{path.name}: expected little-endian ELF64")
        kind, machine, version, entry, phoff, _, _, ehsize, phsize, phnum, *_ = (
            struct.unpack_from("<HHIQQQIHHHHHH", header, 16)
        )
        size = path.stat().st_size
        if (
            kind not in (2, 3) or machine != 183 or version != 1 or entry == 0
            or ehsize != 64 or phsize != 56 or phnum == 0
            or phoff < ehsize or phoff + phsize * phnum > size
        ):
            raise PackageError(f"{path.name}: invalid ARM64 executable header")
        file.seek(phoff)
        entry_loaded = False
        for _ in range(phnum):
            segment, flags, offset, address, _, length, memory, _ = struct.unpack(
                "<IIQQQQQQ", file.read(phsize)
            )
            if segment == 1:
                if offset + length > size or length > memory:
                    raise PackageError(f"{path.name}: truncated ELF segment")
                entry_loaded |= bool(flags & 1 and address <= entry < address + memory)
            if segment == 3:
                position = file.tell()
                file.seek(offset)
                loader = b"/lib/ld-linux-aarch64.so.1\0"
                if length != len(loader) or file.read(length) != loader:
                    raise PackageError(f"{path.name}: unexpected AGNOS ELF interpreter")
                file.seek(position)
        if not entry_loaded:
            raise PackageError(f"{path.name}: no executable ELF entry segment")


def metadata(root, commit):
    args = blob(root, commit, BUILD_ARGS)
    return {
        "build_args_sha256": digest(args),
        "device_inputs_sha256": digest(blob(root, commit, INPUTS)),
    }, binary_names(args)


def check_manifest(root, commit, data, fetch_source=False):
    manifest = json.loads(data)
    source = manifest["source_commit"]
    if (
        manifest["schema"] != 1 or not SHA.fullmatch(source)
        or manifest["target"] != TARGET or manifest["device"] != DEVICE
        or manifest["url"] != release_url(source)
    ):
        raise PackageError("manifest does not describe an AGNOS comma 4 release")
    raw = git(root, "cat-file", "commit", commit).stdout
    headers = raw.split(b"\n\n", 1)[0].splitlines()
    if [line for line in headers if line.startswith(b"parent ")] != [f"parent {source}".encode()]:
        raise PackageError("release manifest must accompany its immediate build source")
    shallow = git(root, "rev-parse", "--is-shallow-repository").stdout.strip() == b"true"
    if shallow and fetch_source and git(root, "cat-file", "-e", f"{source}^{{commit}}", check=False).returncode:
        # A depth-one branch switch may have only the manifest commit. The
        # original upstream can still be named origin on a TUNA installation.
        end = time.monotonic() + 48
        while True:
            try:
                git(root, "fetch", "--no-tags", "--no-write-fetch-head", "--depth=1",
                    SOURCE_REPOSITORY, source, timeout=60)
                break
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
                if time.monotonic() >= end:
                    raise
                time.sleep(4)
    diff = git(root, "diff-tree", "--no-commit-id", "-r", "--name-only", "-z", source, commit).stdout
    if diff != MANIFEST.encode() + b"\0":
        raise PackageError("the release commit must change only the package manifest")
    source_metadata, names = metadata(root, source)
    if any(manifest[key] != value for key, value in source_metadata.items()):
        raise PackageError("the manifest build inputs differ from the source commit")
    if sorted(manifest["binaries"]) != names:
        raise PackageError("manifest must name every device binary exactly")
    for entry in [manifest["archive"], *manifest["binaries"].values()]:
        if type(entry["size"]) is not int or entry["size"] <= 0 or not SHA256.fullmatch(entry["sha256"]):
            raise PackageError("the manifest has an invalid file size or SHA-256")
    return manifest


def release_url(commit):
    return f"https://github.com/TUNAISGOD/openpilot/releases/download/tuna-c4-{commit}/{ARCHIVE}"


def unpack_package(archive, manifest, destination):
    if describe(archive) != manifest["archive"]:
        raise PackageError("release archive size or SHA-256 mismatch")
    remaining = manifest["binaries"].copy()
    with tarfile.open(archive, "r|gz") as tar:
        for member in tar:
            expected = remaining.pop(member.name, None)
            if member.type != tarfile.REGTYPE or expected is None or member.size != expected["size"]:
                raise PackageError(f"unexpected release archive member: {member.name!r}")
            path = destination / member.name
            with tar.extractfile(member) as src, path.open("xb") as dst:
                if copy_hash(src, dst, member.size) != expected:
                    raise PackageError(f"{member.name}: size or SHA-256 mismatch")
                dst.flush()
                os.fsync(dst.fileno())
            check_elf(path)
            path.chmod(0o755)
    if remaining:
        raise PackageError(f"missing release binaries: {', '.join(remaining)}")


def pack(root, source, bin_dir, output):
    if not SHA.fullmatch(source) or git(root, "rev-parse", f"{source}^{{commit}}").stdout.strip() != source.encode():
        raise PackageError("use the full SHA of the committed build source")
    inputs, names = metadata(root, source)
    binaries = {}
    for name in names:
        path = bin_dir / name
        binaries[name] = describe(path)
        check_elf(path)
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output) as work:
        archive = Path(work) / ARCHIVE
        with archive.open("wb") as raw, gzip.GzipFile(
            filename="", mode="wb", fileobj=raw, mtime=0, compresslevel=6
        ) as gz, tarfile.open(fileobj=gz, mode="w|", format=tarfile.USTAR_FORMAT) as tar:
            for name, descriptor in binaries.items():
                member = tarfile.TarInfo(name)
                member.size = descriptor["size"]
                member.mode = 0o755
                with (bin_dir / name).open("rb") as binary:
                    tar.addfile(member, binary)
        data = {
            "schema": 1, "source_commit": source, "target": TARGET, "device": DEVICE,
            "url": release_url(source), **inputs,
            "archive": describe(archive), "binaries": binaries,
        }
        # Re-read the archive so a changed build output cannot produce a bad manifest.
        with tempfile.TemporaryDirectory(dir=work) as verified:
            unpack_package(archive, data, Path(verified))
        manifest = Path(work) / Path(MANIFEST).name
        manifest.write_bytes((json.dumps(data, indent=2, sort_keys=True) + "\n").encode())
        archive.replace(output / ARCHIVE)
        manifest.replace(output / manifest.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    build = sub.add_parser("pack")
    build.add_argument("--root", type=Path, default=Path.cwd())
    build.add_argument("--source-commit", required=True)
    build.add_argument("--bin-dir", type=Path, required=True)
    build.add_argument("--output-dir", type=Path, required=True)
    verify = sub.add_parser("verify")
    verify.add_argument("--root", type=Path, default=Path.cwd())
    verify.add_argument("--commit", default="HEAD")
    verify.add_argument("--archive", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "pack":
        pack(args.root, args.source_commit, args.bin_dir, args.output_dir)
    else:
        commit = git(args.root, "rev-parse", "--verify", "--end-of-options", f"{args.commit}^{{commit}}").stdout.decode().strip()
        manifest = check_manifest(args.root, commit, blob(args.root, commit, MANIFEST))
        with tempfile.TemporaryDirectory() as directory:
            if shutil.disk_usage(directory).free < sum(entry["size"] for entry in manifest["binaries"].values()):
                raise PackageError("insufficient space to verify the executable files")
            unpack_package(args.archive, manifest, Path(directory))


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError, IndexError, tarfile.TarError, subprocess.CalledProcessError) as error:
        print(f"TUNA C4 package: {error}", file=sys.stderr)
        sys.exit(1)
