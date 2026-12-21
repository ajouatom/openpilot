"""Offline fixtures for the binary-only device package."""
import hashlib
import json
import stat
import struct
import sys
import tempfile
import unittest  # noqa: TID251 - stdlib-only device packaging tests
from pathlib import Path
from zipfile import ZIP_DEFLATED, BadZipFile, ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import prebuilt_bundle as bundle

HEAD = 'a' * 40
AGNOS = '19.8-carrot-bt1'
NAMES = ['openpilot-launch', 'openpilot-manager', 'openpilot-carrot-recovery', 'openpilot-agnos', 'bridge']
HELPER = 'openpilot-runtime-install'
BRIDGE = 'libcarrot_egpu.so'
FILES = [*NAMES, BRIDGE]


def elf(kind=3, machine=183, entry=0x400078, flags=5):
  ident = b'\x7fELF\x02\x01\x01'
  header = struct.pack('<16sHHIQQQIHHHHHH', ident, kind, machine, 1, entry, 64, 0, 0, 64, 56, 1, 0, 0, 0)
  segment = struct.pack('<IIQQQQQQ', 1, flags, 0, 0x400000, 0x400000, 124, 124, 4096)
  return header + segment + b'\xc0\x03\x5f\xd6'


def cdylib(kind=3, machine=183, entry=0, flags=5, interpreter=False):
  ident = b'\x7fELF\x02\x01\x01'
  count = 3 if interpreter else 2
  header = struct.pack('<16sHHIQQQIHHHHHH', ident, kind, machine, 1, entry, 64, 0, 0, 64, 56, count, 0, 0, 0)
  offset = 64 + count * 56
  load = struct.pack('<IIQQQQQQ', 1, flags, 0, 0, 0, offset + 20, offset + 20, 4096)
  dynamic = struct.pack('<IIQQQQQQ', 2, 4, offset, offset, offset, 16, 16, 8)
  interp = struct.pack('<IIQQQQQQ', 3, 4, offset, offset, offset, 16, 16, 1) if interpreter else b''
  return header + load + dynamic + interp + bytes(16) + b'\xc0\x03\x5f\xd6'


class BundleTests(unittest.TestCase):
  def setUp(self):
    temp = tempfile.TemporaryDirectory()
    self.addCleanup(temp.cleanup)
    self.root = Path(temp.name)
    self.source, self.dest = self.root / 'release', self.root / 'stage'
    self.source.mkdir()
    self.dest.mkdir()
    self.args = self.root / 'rust/ci/runtime/build-args.json'
    self.args.parent.mkdir(parents=True)
    self.write_args([*NAMES, HELPER])
    for name in FILES:
      path = self.source / name
      path.write_bytes(cdylib() if name == BRIDGE else elf(kind=2 if name == 'bridge' else 3))
      path.chmod(0o755)
    self.archive = self.root / 'good.zip'
    bundle.pack(self.root, self.source, self.archive, HEAD, AGNOS)

  def write_args(self, names):
    self.args.write_text(json.dumps(['cargo', 'build', *(x for name in names for x in ('--bin', name))]))

  def test_round_trip_executables_and_frame_bridge(self):
    self.assertEqual(bundle.binaries(self.root), FILES)
    bundle.unpack(self.root, self.archive, self.dest, HEAD, AGNOS)
    self.assertEqual({f.name for f in self.dest.iterdir()}, set(FILES))
    for name in FILES:
      path = self.dest / name
      self.assertEqual(path.read_bytes(), (self.source / name).read_bytes())
      self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o755)

  def test_build_list(self):
    for names in [NAMES[1:], [*NAMES, BRIDGE], [*NAMES, 'bridge'], [*NAMES, '../bridge'], [*NAMES, 'manifest.json']]:
      with self.subTest(names=names), self.assertRaises(ValueError):
        self.write_args(names)
        bundle.binaries(self.root)

  def test_pack_rejects_missing_symlink_and_bad_elf(self):
    path = self.source / 'bridge'
    path.unlink()
    with self.assertRaises(FileNotFoundError):
      bundle.pack(self.root, self.source, self.root / 'missing.zip', HEAD, AGNOS)
    path.symlink_to(self.source / 'openpilot-launch')
    with self.assertRaises(ValueError):
      bundle.pack(self.root, self.source, self.root / 'link.zip', HEAD, AGNOS)
    path.unlink()
    path.write_bytes(elf(machine=62))
    path.chmod(0o755)
    with self.assertRaises(ValueError):
      bundle.pack(self.root, self.source, self.root / 'wrong.zip', HEAD, AGNOS)

  def rewrite(self, *, target='openpilot-launch', omit=None, extra=None, link=False, data=None, record=None, **changes):
    path = self.root / 'bad.zip'
    with ZipFile(self.archive) as src, ZipFile(path, 'w', ZIP_DEFLATED) as dst:
      manifest = json.loads(src.read('manifest.json'))
      manifest.update(changes)
      for name in FILES:
        if name == omit:
          continue
        item = src.getinfo(name)
        content = src.read(name)
        if name == target:
          if link:
            item.external_attr = (stat.S_IFLNK | 0o777) << 16
          if data is not None:
            content = data
            manifest['files'][name] = {'size': len(data), 'sha256': hashlib.sha256(data).hexdigest()}
          manifest['files'][name].update(record or {})
        dst.writestr(item, content)
      if extra:
        dst.writestr(extra, elf())
      dst.writestr('manifest.json', json.dumps(manifest))
    return path

  def test_bad_member_list_or_type(self):
    for change in [{'omit': BRIDGE}, {'omit': 'bridge'}, {'link': True}, {'omit': 'bridge', 'extra': '../escape'}, {'extra': HELPER}]:
      with self.subTest(change=change), self.assertRaises(ValueError):
        bundle.unpack(self.root, self.rewrite(**change), self.dest, HEAD, AGNOS)
    with self.assertWarns(UserWarning):
      duplicate = self.rewrite(extra='bridge')
    with self.assertRaises(ValueError):
      bundle.unpack(self.root, duplicate, self.dest, HEAD, AGNOS)
    self.assertFalse((self.root / 'escape').exists())
    self.assertEqual(list(self.dest.iterdir()), [])

  def test_identity_corruption_and_size_limit(self):
    for change in [{'source_commit': 'b' * 40}, {'agnos_version': 'other'}, {'architecture': 'x86_64'}, {'schema': True},
                   {'record': {'size': 125}}, {'record': {'sha256': '0' * 64}}]:
      with self.subTest(change=change), tempfile.TemporaryDirectory(dir=self.root) as dest, self.assertRaises(ValueError):
        bundle.unpack(self.root, self.rewrite(**change), Path(dest), HEAD, AGNOS)
    saved = bundle.MAX_BYTES
    self.addCleanup(setattr, bundle, 'MAX_BYTES', saved)
    bundle.MAX_BYTES = len(elf()) * len(NAMES) - 1
    with self.assertRaises(ValueError):
      bundle.unpack(self.root, self.archive, self.dest, HEAD, AGNOS)
    with self.assertRaises(ValueError):
      bundle.pack(self.root, self.source, self.root / 'large.zip', HEAD, AGNOS)
    self.archive.write_bytes(self.archive.read_bytes()[:-32])
    with self.assertRaises(BadZipFile):
      bundle.unpack(self.root, self.archive, self.dest, HEAD, AGNOS)

  def test_matching_digest_is_not_enough_for_invalid_elf(self):
    for data in [cdylib(), elf(machine=62), elf(kind=1), elf(entry=0), elf(flags=4), elf()[:32], elf()[:-1], elf().replace(b'ELF', b'BAD')]:
      with self.subTest(data=data), tempfile.TemporaryDirectory(dir=self.root) as dest, self.assertRaises(ValueError):
        bundle.unpack(self.root, self.rewrite(data=data), Path(dest), HEAD, AGNOS)

  def test_only_aarch64_shared_library_accepted_as_frame_bridge(self):
    for data in [elf(), elf(entry=0), cdylib(machine=62), cdylib(kind=2), cdylib(entry=4), cdylib(flags=4),
                 cdylib(interpreter=True), cdylib()[:-1]]:
      with self.subTest(data=data), tempfile.TemporaryDirectory(dir=self.root) as dest, self.assertRaises(ValueError):
        bundle.unpack(self.root, self.rewrite(target=BRIDGE, data=data), Path(dest), HEAD, AGNOS)


if __name__ == '__main__':
  unittest.main()
