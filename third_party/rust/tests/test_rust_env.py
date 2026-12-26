"""Fast checks with a stand-in cargo. No network."""
import hashlib
import io
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
import tomllib
import unittest  # noqa: TID251 -- runs with plain python3 on the device

HERE = Path(__file__).resolve().parents[1]
REPO = HERE.parents[1]
VERSION = (HERE / 'VERSION').read_text().strip()

# Records its job count, then follows the plan: one word per call.
CARGO = """#!/usr/bin/env bash
jobs=${@: -1}
echo "$jobs" >> "$PLAN.calls"
step=$(head -n 1 "$PLAN"); sed -i 1d "$PLAN"
mkdir -p "$CARGO_TARGET_DIR/release"
case ${step:-ok} in
  ok) echo built > "$CARGO_TARGET_DIR/release/libsample.so" ;;
  oom) echo 'process did not exit successfully (signal: 9, SIGKILL: kill)'; exit 101 ;;
  error) echo 'error[E0308]: mismatched types'; exit 101 ;;
  slow) sleep 30 ;;
esac
"""


class RustEnv(unittest.TestCase):
  def setUp(self):
    temp = tempfile.TemporaryDirectory()
    self.addCleanup(temp.cleanup)
    self.root = Path(temp.name)
    self.store = self.root / 'store'
    self.bundle = self.root / 'rust'
    self.server = self.root / 'server'
    self.workspace = self.root / 'sample'
    self.plan = self.root / 'plan'
    self.bundle.mkdir()
    self.server.mkdir()
    self.workspace.mkdir()
    for name in ('build.sh', 'toolchain.py', 'VERSION'):
      shutil.copy(HERE / name, self.bundle)
    (self.workspace / 'rust-toolchain.toml').write_text(f'[toolchain]\nchannel = "{VERSION}"\n')
    archive = self.server / 'cargo.tar.xz'
    with tarfile.open(archive, 'w:xz') as tar:
      for name, text in (('x/cargo/bin/cargo', CARGO), ('x/cargo/share/doc/a', 'doc'), ('x/version', VERSION)):
        info = tarfile.TarInfo(name)
        info.size, info.mode = len(text), 0o755
        tar.addfile(info, io.BytesIO(text.encode()))
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    (self.bundle / 'SHA256SUMS').write_text(f'{digest}  cargo.tar.xz\n')

  def build(self, *plan, files=('libsample.so',), **env):
    self.plan.write_text(''.join(f'{step}\n' for step in plan))
    Path(f'{self.plan}.calls').write_text('')
    return subprocess.run(['bash', self.bundle / 'build.sh', self.workspace, *files], capture_output=True, text=True, timeout=30,
                          env=os.environ | {'CARROT_RUST_DIR': str(self.store), 'PLAN': str(self.plan),
                                            'CARROT_RUST_SOURCE': f'{self.server.as_uri()}/'} | env)

  def calls(self):
    return [int(line) for line in Path(f'{self.plan}.calls').read_text().split()]

  @property
  def output(self):
    return self.store / 'out/sample/libsample.so'

  def test_builds_and_unpacks_once(self):
    result = self.build()
    self.assertEqual(result.returncode, 0, result.stderr)
    self.assertEqual(self.output.read_text(), 'built\n')
    toolchain = self.store / 'toolchain' / VERSION
    self.assertEqual(sorted(p.name for p in toolchain.iterdir()), ['bin'])
    self.assertEqual(list(toolchain.parent.iterdir()), [toolchain])  # the archives are gone
    shutil.rmtree(self.server)
    (toolchain / 'kept').touch()
    self.assertEqual(self.build().returncode, 0)
    self.assertTrue((toolchain / 'kept').exists())

  def test_damaged_archive_is_refused(self):
    with (self.server / 'cargo.tar.xz').open('ab') as f:
      f.write(b'x')
    self.assertEqual(self.build().returncode, 2)
    self.assertFalse((self.store / 'toolchain' / VERSION).exists())

  def test_no_connection_can_be_tried_again(self):
    away = self.server.rename(self.root / 'away')
    self.assertEqual(self.build().returncode, 3)
    self.assertFalse((self.store / 'toolchain' / VERSION).exists())
    away.rename(self.server)
    self.assertEqual(self.build().returncode, 0)

  def test_the_number_of_compilers_can_be_chosen(self):
    self.assertEqual(self.build(CARROT_RUST_JOBS='3').returncode, 0)
    self.assertEqual(self.calls(), [3])

  def test_interrupted_unpack_and_old_version_are_replaced(self):
    for name in (f'.{VERSION}.partial', '1.0.0'):
      (self.store / 'toolchain' / name).mkdir(parents=True)
    self.assertEqual(self.build().returncode, 0)
    self.assertEqual([p.name for p in (self.store / 'toolchain').iterdir()], [VERSION])

  def test_wrong_version_is_refused(self):
    (self.workspace / 'rust-toolchain.toml').write_text('[toolchain]\nchannel = "1.0.0"\n')
    self.assertEqual(self.build().returncode, 2)

  def test_fewer_jobs_only_when_memory_ran_out(self):
    self.assertEqual(self.build('oom', 'ok', CARROT_RUST_JOBS='4').returncode, 0)
    self.assertEqual(self.calls(), [4, 2])
    self.assertEqual(self.build('error', 'ok').returncode, 1)
    self.assertEqual(len(self.calls()), 1)

  def test_failure_keeps_the_previous_output(self):
    self.build()
    self.assertEqual(self.build('error').returncode, 1)
    self.assertEqual(self.build(files=('missing.so',)).returncode, 1)
    self.assertEqual(self.output.read_text(), 'built\n')

  def test_time_limit_then_continue(self):
    self.assertEqual(self.build('slow', CARROT_RUST_TIME_LIMIT='2').returncode, 124)
    leftover = self.store / 'build/sample/leftover'
    leftover.touch()
    self.assertEqual(self.build().returncode, 0)
    self.assertTrue(leftover.exists())

  def test_damaged_leftovers_start_over_once(self):
    self.build('slow', CARROT_RUST_TIME_LIMIT='2')
    (self.store / 'build/sample/leftover').touch()
    self.assertEqual(self.build('error', 'ok').returncode, 0)
    self.assertFalse((self.store / 'build/sample/leftover').exists())
    self.assertEqual(self.build('error', 'ok').returncode, 1)

  def test_empty_outputs_are_dropped_with_their_fingerprint(self):
    release = self.store / 'build/sample/release'
    for name in ('deps/libbad-0123456789abcdef.rlib', 'deps/libgood-fedcba9876543210.rlib',
                 '.fingerprint/bad-0123456789abcdef/a', '.fingerprint/good-fedcba9876543210/a'):
      path = release / name
      path.parent.mkdir(parents=True, exist_ok=True)
      path.write_text('' if 'libbad' in name else 'x')
    self.assertEqual(self.build().returncode, 0)
    self.assertEqual([p.name for p in (release / 'deps').iterdir()], ['libgood-fedcba9876543210.rlib'])
    self.assertEqual([p.name for p in (release / '.fingerprint').iterdir()], ['good-fedcba9876543210'])


class Pins(unittest.TestCase):
  def test_archives_are_for_this_version(self):
    names = [line.split()[1] for line in (HERE / 'SHA256SUMS').read_text().splitlines()]
    self.assertEqual(sorted(names), [f'{part}-{VERSION}-aarch64-unknown-linux-gnu.tar.xz' for part in ('cargo', 'rust-std', 'rustc')])

  def test_the_onroad_ui_uses_this_version(self):
    file = REPO / 'openpilot/selfdrive/ui/onroad_native/rust-toolchain.toml'
    self.assertEqual(tomllib.loads(file.read_text())['toolchain']['channel'], VERSION)


if __name__ == '__main__':
  unittest.main()
