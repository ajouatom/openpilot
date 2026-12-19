"""Exercise the offline preparer with miniature builder ZIPs, without downloading firmware."""

import hashlib
import importlib.util
import json
import lzma
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

spec = importlib.util.spec_from_file_location("prepare_agnos208", Path(__file__).resolve().parents[1] / "prepare_agnos208.py")
prep = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prep)


def sha(data):
  return hashlib.sha256(data).hexdigest()


class TestPrepare(unittest.TestCase):
  def setUp(self):
    temp = tempfile.TemporaryDirectory()
    self.addCleanup(temp.cleanup)
    self.root = Path(temp.name)
    self.source = self.root / "artifact.zip"
    self.output = self.root / "ready"
    self.files = {
      "VERSION": b"20.8-carrot-bt1\n",
      "PROVENANCE": "".join(f"{k}={v}\n" for k, v in prep.PROVENANCE.items()).encode(),
      "BLUETOOTH.md": b"notes",
      "UPSTREAM": b"upstream_manifest=test\n",
      "agnos-c3-c3clone.json": b"[]",
    }
    self.parts = [{"name": name} for name in ("xbl", "xbl_config", "abl", "aop", "devcfg")]
    for prefix in ("boot-c3-c3clone", "boot-c3x-c4", "system"):
      raw = prefix.encode()
      compressed = lzma.compress(raw, preset=0)
      asset = f"{prefix}-{sha(raw)}.img.xz"
      self.files[asset] = compressed
      if prefix != "boot-c3-c3clone":
        self.parts.append({"name": prefix.split("-")[0], "url": f"{prep.BASE}/{asset}", "hash_raw": sha(raw),
                           "compressed_hash": sha(compressed), "compressed_size": len(compressed)})

  def build_zip(self, corrupt=None):
    files = {**self.files, prep.MANIFEST: json.dumps(self.parts).encode()}
    files["SHA256SUMS"] = "".join(f"{sha(v)}  {k}\n" for k, v in files.items()).encode()
    if corrupt:
      files[corrupt] += b" "
    with zipfile.ZipFile(self.source, "w") as archive:
      for name, data in files.items():
        archive.writestr(name, data)
    return patch.object(prep, "ZIP_SHA256", sha(self.source.read_bytes()))

  def test_only_c3x_c4_and_two_cache_entries(self):
    with self.build_zip():
      prep.prepare(self.source, self.output)
    checks = (self.output / "SHA256SUMS.local").read_text().splitlines()
    self.assertEqual(len(checks), len(prep.METADATA) + 2)
    for line in checks:
      digest, name = line.split("  ")
      self.assertEqual(sha((self.output / name).read_bytes()), digest)
    self.assertEqual({f.name for f in self.output.iterdir()}, {*prep.METADATA, "cache", "SHA256SUMS.local"})
    self.assertEqual(json.loads((self.output / prep.MANIFEST).read_bytes()), self.parts)
    self.assertEqual({f.name for f in (self.output / "cache").iterdir()}, {f"{p['name']}-{p['compressed_hash']}.img.xz" for p in self.parts[-2:]})

  def firmware(self, modify=lambda raw: raw):
    directory = self.root / "firmware"
    directory.mkdir()
    for part in self.parts[:5]:
      raw = part["name"].encode()
      part.update(hash=sha(raw), hash_raw=sha(raw), sparse=False, size=len(raw))
      compressed = lzma.compress(modify(raw), preset=0)
      (directory / f"{part['name']}-{sha(compressed)}.img.xz").write_bytes(compressed)
    return directory

  def test_offline_manifest_and_rust_cache(self):
    firmware = self.firmware()
    with self.build_zip():
      prep.prepare(self.source, self.output, firmware)
    self.assertEqual(json.loads((self.output / prep.MANIFEST).read_bytes()), self.parts)
    offline = json.loads((self.output / "agnos-offline.json").read_bytes())
    self.assertEqual(offline[-2:], self.parts[-2:])
    self.assertEqual(len(offline), 7)
    for part, original in zip(offline, self.parts):
      digest = part["compressed_hash"]
      image = (self.output / "cache" / f"{part['name']}-{digest}.img.xz").read_bytes()
      self.assertEqual(digest, sha(image))
      self.assertEqual(part, {**original, "compressed_hash": digest, "compressed_size": len(image)})
    checks = (self.output / "SHA256SUMS.local").read_text().splitlines()
    self.assertEqual(len(checks), len(prep.METADATA) + 8)
    for line in checks:
      digest, name = line.split("  ")
      self.assertEqual(sha((self.output / name).read_bytes()), digest)

  def test_firmware_wrong_raw_hash(self):
    firmware = self.firmware(lambda raw: raw.upper())
    with self.build_zip(), self.assertRaisesRegex(ValueError, "raw SHA-256"):
      prep.prepare(self.source, self.output, firmware)
    self.assertFalse(self.output.exists())

  def test_firmware_wrong_raw_size(self):
    firmware = self.firmware(lambda raw: raw + b"x")
    with self.build_zip(), self.assertRaisesRegex(ValueError, "raw size"):
      prep.prepare(self.source, self.output, firmware)
    self.assertFalse(self.output.exists())

  def test_firmware_missing_duplicate_and_wrong_filename(self):
    firmware = self.firmware()
    original = next(firmware.glob("devcfg-*.img.xz"))
    wrong = firmware / "devcfg-wrong.img.xz"
    wrong.write_bytes(original.read_bytes())
    with self.build_zip(), self.assertRaisesRegex(ValueError, "exactly one regular"):
      prep.prepare(self.source, self.output, firmware)
    original.unlink()
    with self.build_zip(), self.assertRaisesRegex(ValueError, "SHA-256 filename"):
      prep.prepare(self.source, self.output, firmware)
    wrong.unlink()
    with self.build_zip(), self.assertRaisesRegex(ValueError, "exactly one regular"):
      prep.prepare(self.source, self.output, firmware)
    self.assertFalse(self.output.exists())

  def test_wrong_zip_hash_rejected_before_parsing(self):
    self.source.write_bytes(b"invalid")
    with self.assertRaisesRegex(ValueError, "ZIP SHA-256 mismatch"):
      prep.prepare(self.source, self.output)
    self.assertFalse(self.output.exists())

  def test_traversal(self):
    for name in ("../outside", r"..\outside", "/outside", "cache/boot.img.xz"):
      with self.subTest(name=name), patch.dict(self.files, {name: b"bad"}), self.build_zip(), self.assertRaisesRegex(ValueError, "ZIP entry"):
        prep.prepare(self.source, self.output)
    self.assertEqual(list(self.root.iterdir()), [self.source])

  def test_wrong_build_and_device(self):
    for file in ("PROVENANCE", "VERSION"):
      with self.subTest(file=file), patch.dict(self.files, {file: b"other"}), self.build_zip(), self.assertRaises(ValueError):
        prep.prepare(self.source, self.output)
    self.parts[-2]["url"] = self.parts[-2]["url"].replace("c3x-c4", "c3-c3clone")
    with self.build_zip(), self.assertRaisesRegex(ValueError, "boot asset"):
      prep.prepare(self.source, self.output)
    self.assertFalse(self.output.exists())

  def test_bad_compressed_size_and_hash(self):
    for field, value in (("compressed_size", 1), ("compressed_hash", "../bad")):
      with self.subTest(field=field), patch.dict(self.parts[-1], {field: value}), self.build_zip(), self.assertRaises(ValueError):
        prep.prepare(self.source, self.output)
    self.assertFalse(self.output.exists())

  def test_partial_output_removed_on_late_mismatch(self):
    with self.build_zip(corrupt=prep.MANIFEST), self.assertRaisesRegex(ValueError, "SHA256SUMS mismatch"):
      prep.prepare(self.source, self.output)
    self.assertFalse(self.output.exists())

  def test_existing_directory_preserved(self):
    self.output.mkdir()
    marker = self.output / "preserve"
    marker.write_bytes(b"mine")
    with self.build_zip(), self.assertRaises(FileExistsError):
      prep.prepare(self.source, self.output)
    self.assertEqual(marker.read_bytes(), b"mine")


if __name__ == "__main__":
  unittest.main()
