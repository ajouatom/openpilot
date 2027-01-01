"""Exercise the real Linux directory exchange offline, without running device binaries."""
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest  # noqa: TID251 - stdlib-only device packaging tests
from pathlib import Path
from unittest import mock  # noqa: TID251

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import device_prebuilt as device
from test_prebuilt_bundle import BRIDGE, HELPER, NAMES, cdylib, elf


REAL_FETCH = device.fetch


class DevicePrebuiltTests(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.rust = self.root / 'rust'
    self.live = self.rust / 'bin'
    self.previous = self.rust / '.prebuilt-previous'
    self.pending = self.rust / '.prebuilt-pending'
    self.built = self.rust / '.device-built'
    args = self.rust / 'ci/runtime/build-args.json'
    args.parent.mkdir(parents=True)
    args.write_text(json.dumps(['cargo', 'build', *(x for name in [*NAMES, HELPER] for x in ('--bin', name))]))
    # Never inherit a caller's GIT_DIR, index, hooks or signing configuration.
    self.enterContext(mock.patch.dict(os.environ, {'PATH': os.environ['PATH'], 'GIT_CONFIG_NOSYSTEM': '1',
                                                   'GIT_CONFIG_GLOBAL': os.devnull}, clear=True))
    device.git(self.root, 'init', '-q', '--object-format=sha1')
    device.git(self.root, 'add', 'rust')
    self.commit()
    self.head = device.git(self.root, 'rev-parse', 'HEAD')

    source = self.root / 'release'
    source.mkdir()
    self.live.mkdir()
    for name in NAMES:
      for directory, kind in ((source, 3), (self.live, 2)):
        binary = directory / name
        binary.write_bytes(elf(kind=kind))
        binary.chmod(0o755)
    (source / BRIDGE).write_bytes(cdylib())
    (source / BRIDGE).chmod(0o755)
    (self.live / BRIDGE).write_bytes(b'previous')
    self.assets = {}
    for name in (HELPER, 'lib/libtest.so', 'signal-qcom/model', 'radarcan-dbc/data', 'usbgpu-assets/models/bridge'):
      path = self.live / name
      path.parent.mkdir(parents=True, exist_ok=True)
      path.write_text(name)
      path.chmod(0o755)
      self.assets[name] = path.stat().st_ino
    (self.live / 'lib/link').symlink_to('libtest.so')
    self.old_inode = self.live.stat().st_ino
    self.built.write_text('old\n')
    self.enterContext(mock.patch.object(device, 'ROOT', self.root))
    self.smoke = self.enterContext(mock.patch.object(device, 'smoke_test'))
    self.fetch = self.enterContext(mock.patch.object(device, 'fetch', side_effect=self.fake_fetch))
    self.space = self.enterContext(mock.patch.object(device.shutil, 'disk_usage')).return_value
    self.space.free = 8 << 30
    self.output = self.root / 'output'
    self.assertEqual(device.main(['pack', str(source), str(self.output)]), 0)
    self.archive = self.output / device.filename(self.head, device.AGNOS)
    self.asset = {'name': self.archive.name, 'size': self.archive.stat().st_size, 'state': 'uploaded',
                  'digest': 'sha256:' + hashlib.sha256(self.archive.read_bytes()).hexdigest()}
    self.tag = f'joongyu-bin-{self.head}'
    self.release = {'tag_name': self.tag, 'target_commitish': self.head, 'draft': False, 'assets': [self.asset]}

  def commit(self):
    device.git(self.root, '-c', 'user.name=fixture', '-c', 'user.email=test@example.invalid',
               'commit', '--allow-empty', '-qm', 'fixture')

  def fake_fetch(self, url, dest, maximum, timeout, waits=()):
    if dest.name == 'release.json':
      self.assertEqual(url, f'https://api.github.com/repos/{device.REPO}/releases/tags/{self.tag}')
      dest.write_text(json.dumps(self.release))
    else:
      self.assertEqual(url, f'https://github.com/{device.REPO}/releases/download/{self.tag}/{self.archive.name}')
      self.assertEqual(maximum, self.asset['size'])
      dest.write_bytes(self.archive.read_bytes())

  def activate(self):
    device.activate(self.root, self.archive, self.head, device.AGNOS)

  def assert_runtime(self, kind):
    for name in NAMES:
      self.assertEqual((self.live / name).read_bytes(), elf(kind=kind))
    self.assertEqual((self.live / BRIDGE).read_bytes(), cdylib() if kind == 3 else b'previous')
    for name, inode in self.assets.items():
      path = self.live / name
      self.assertEqual(path.read_text(), name)
      self.assertEqual(path.stat().st_ino, inode)
    self.assertEqual(os.readlink(self.live / 'lib/link'), 'libtest.so')
    self.assertFalse(self.previous.exists())
    self.assertFalse(self.pending.exists())

  def test_successful_boot_keeps_new_runtime_and_assets(self):
    archive = device.download(self.root, self.head, device.AGNOS)
    device.activate(self.root, archive, self.head, device.AGNOS)
    self.smoke.assert_called_once_with(self.previous)
    self.assertEqual(self.previous.stat().st_ino, self.old_inode)
    self.assertEqual(int(self.pending.read_text()), self.live.stat().st_ino)
    self.assertEqual((self.live / '.prebuilt-os').read_text().strip(), device.AGNOS)
    self.pending.unlink()  # Launch acknowledged before the next boot.
    device.recover(self.rust)
    self.assert_runtime(3)
    self.assertEqual(self.built.read_text().strip(), self.head)

  def test_failed_launch_recovers_once(self):
    self.activate()
    self.assertEqual((self.live / NAMES[0]).read_bytes(), elf())
    for _ in range(2):
      self.assertEqual(device.main(['recover']), 0)
      self.assert_runtime(2)
      self.assertEqual(self.live.stat().st_ino, self.old_inode)
      self.assertFalse(self.built.exists())

  def test_interrupted_before_exchange_does_not_promote_stage(self):
    with mock.patch.object(device, 'exchange', side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
      self.activate()
    self.assertTrue(self.pending.exists())
    device.recover(self.rust)
    self.assert_runtime(2)
    self.assertFalse(self.built.exists())

  def test_failure_writing_build_marker_rolls_back(self):
    write_state = device.write_state

    def fail_marker(path, text):
      if path == self.built:
        raise OSError('write failed')
      write_state(path, text)

    with mock.patch.object(device, 'write_state', side_effect=fail_marker), self.assertRaises(OSError):
      self.activate()
    self.assert_runtime(2)
    self.assertFalse(self.built.exists())

  def test_failed_smoke_or_changed_checkout_preserves_old_tree(self):
    self.smoke.side_effect = subprocess.CalledProcessError(1, 'openpilot-launch')
    with self.assertRaises(subprocess.CalledProcessError):
      self.activate()
    self.assert_runtime(2)
    self.smoke.side_effect = lambda _stage: self.commit()
    with self.assertRaises(ValueError):
      self.activate()
    self.assert_runtime(2)
    self.assertEqual(self.built.read_text(), 'old\n')

  def test_wrong_os_fails_before_smoke(self):
    with self.assertRaises(ValueError):
      device.activate(self.root, self.archive, self.head, '19.8-carrot-bt1')
    self.smoke.assert_not_called()
    self.assert_runtime(2)

  def test_bad_release_metadata_does_not_fetch_archive(self):
    for obj, changes in ((self.release, {'draft': True, 'target_commitish': 'main', 'tag_name': 'latest'}),
                         (self.asset, {'state': 'new', 'name': 'other.zip', 'digest': '', 'size': -1})):
      for key, value in changes.items():
        with self.subTest(key=key), mock.patch.dict(obj, {key: value}):
          self.fetch.reset_mock()
          with self.assertRaises(ValueError):
            device.download(self.root, self.head, device.AGNOS)
          self.assertEqual(self.fetch.call_count, 1)

  def test_digest_mismatch(self):
    self.asset['digest'] = 'sha256:' + '0' * 64
    with self.assertRaisesRegex(ValueError, 'digest'):
      device.download(self.root, self.head, device.AGNOS)
    self.assertEqual(self.fetch.call_count, 2)
    self.assert_runtime(2)

  def test_low_space_before_download_and_activation(self):
    self.space.free = device.RESERVE
    with self.assertRaisesRegex(device.NoSpace, 'space'):
      device.download(self.root, self.head, device.AGNOS)
    self.assertEqual(self.fetch.call_count, 1)
    with self.assertRaisesRegex(device.NoSpace, 'space'):
      self.activate()
    self.smoke.assert_not_called()
    self.assert_runtime(2)
    self.assertEqual(self.install_on_fixture(), device.NO_SPACE)
    self.assert_runtime(2)

  def install_on_fixture(self):
    (self.root / 'AGNOS').touch()
    (self.root / 'VERSION').write_text(device.AGNOS + '\n')

    def device_path(name):
      return self.root / name[1:] if name in ('/AGNOS', '/VERSION') else Path(name)

    with mock.patch.object(device.platform, 'machine', return_value='aarch64'), mock.patch.object(device, 'Path', device_path):
      result = device.main(['install', self.head])
    self.assertFalse((self.rust / '.prebuilt-download').exists())
    return result

  def test_private_trial_uses_only_pinned_local_bundle(self):
    with mock.patch.object(device, 'LOCAL_BUNDLES', self.output), mock.patch.dict(
      os.environ, {'OPENPILOT_PREBUILT': 'local', 'OPENPILOT_PREBUILT_SHA256': '0' * 64}
    ):
      self.assertEqual(self.install_on_fixture(), device.LOCAL_BUILD)
      self.assert_runtime(2)
      os.environ['OPENPILOT_PREBUILT_SHA256'] = self.asset['digest'].split(':')[1]
      self.assertEqual(self.install_on_fixture(), 0)
      self.assertTrue(self.pending.exists())
      self.fetch.assert_not_called()

  def test_install_retries_cleanly_after_download_error(self):
    self.fetch.side_effect = TimeoutError('offline')
    self.assertEqual(self.install_on_fixture(), device.LOCAL_BUILD)
    self.fetch.assert_called_once()
    self.assert_runtime(2)
    self.fetch.side_effect = self.fake_fetch
    self.assertEqual(self.install_on_fixture(), 0)
    self.assertEqual(self.built.read_text().strip(), self.head)
    self.assertTrue(self.pending.exists())
    device.recover(self.rust)
    self.assert_runtime(2)

  def test_a_missing_release_and_no_answer_are_told_apart(self):
    curl = self.root / 'curl'
    self.fetch.side_effect = REAL_FETCH
    for code, http, result in ((22, '404', device.LOCAL_BUILD), (63, '200', device.LOCAL_BUILD),
                               (6, '000', device.OFFLINE), (28, '200', device.OFFLINE), (22, '403', device.OFFLINE)):
      curl.write_text(f'#!/bin/sh\nprintf {http}\nexit {code}\n')
      curl.chmod(0o755)
      with self.subTest(code=code, http=http), mock.patch.dict(os.environ, {'PATH': f'{self.root}:{os.environ["PATH"]}'}):
        self.assertEqual(self.install_on_fixture(), result)
    self.assert_runtime(2)

  def test_a_cut_download_goes_on(self):
    curl, calls = self.root / 'curl', self.root / 'calls'
    curl.write_text(f'#!/bin/sh\necho x >> {calls}\ncase $(wc -l < {calls}) in 1) exit 28;; 2) printf 503; exit 22;; esac\necho data > {self.root}/out\n')
    curl.chmod(0o755)
    with mock.patch.dict(os.environ, {'PATH': f'{self.root}:{os.environ["PATH"]}'}):
      REAL_FETCH('https://example.invalid', self.root / 'out', 100, 600, (0, 0))
      self.assertEqual(calls.read_text().count('x'), 3)
      calls.unlink()
      with self.assertRaises(ValueError):  # not Offline: the caller compiles
        REAL_FETCH('https://example.invalid', self.root / 'out', 100, 600, (0,))

  def test_legacy_install_or_modified_inputs_skips_download(self):
    legacy = self.rust / 'runtime-manifest.json'
    legacy.write_text('{}')
    self.assertEqual(self.install_on_fixture(), device.LOCAL_BUILD)
    legacy.unlink()
    (self.rust / 'ci/runtime/build-args.json').write_text('[]')
    self.assertEqual(self.install_on_fixture(), device.LOCAL_BUILD)
    self.fetch.assert_not_called()
    self.assert_runtime(2)

  def test_fallback_only_when_no_pending_recovery(self):
    with mock.patch.object(device.platform, 'machine', return_value='x86_64'):
      self.assertEqual(device.main(['install', self.head]), device.LOCAL_BUILD)
      self.pending.write_text(str(self.old_inode))
      self.assertEqual(device.main(['install', self.head]), 1)
    self.fetch.assert_not_called()


if __name__ == '__main__':
  unittest.main()
