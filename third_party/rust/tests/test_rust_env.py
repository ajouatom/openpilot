"""Fast checks with a stand-in cargo and a local download server."""
import hashlib
import http.server
import io
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
import threading
import time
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


class Server(http.server.BaseHTTPRequestHandler):
  """Like the real one it continues where the client asks. `cut` drops the line after that many bytes."""
  files: dict[str, bytes] = {}
  asked: list[str | None] = []
  cut: list[int] = []

  def do_GET(self):
    data, asked = self.files[self.path[1:]], self.headers['Range']
    self.asked.append(asked)
    start = int(asked.removeprefix('bytes=').rstrip('-')) if asked else 0
    if asked and start >= len(data):
      return self.send_error(416)
    self.send_response(206 if asked else 200)
    self.send_header('Content-Length', str(len(data) - start))
    self.end_headers()
    end = start + self.cut.pop() if self.cut else len(data)
    self.wfile.write(data[start:end])

  def log_message(self, *args):
    pass


class RustEnv(unittest.TestCase):
  def setUp(self):
    temp = tempfile.TemporaryDirectory()
    self.addCleanup(temp.cleanup)
    self.root = Path(temp.name)
    self.store = self.root / 'store'
    self.bundle = self.root / 'rust'
    self.workspace = self.root / 'sample'
    self.plan = self.root / 'plan'
    self.bundle.mkdir()
    self.workspace.mkdir()
    for name in ('build.sh', 'toolchain.py', 'VERSION'):
      shutil.copy(HERE / name, self.bundle)
    (self.workspace / 'rust-toolchain.toml').write_text(f'[toolchain]\nchannel = "{VERSION}"\n')
    archive = io.BytesIO()
    with tarfile.open(fileobj=archive, mode='w:xz') as tar:
      for name, text in (('x/cargo/bin/cargo', CARGO), ('x/cargo/share/doc/a', 'doc'), ('x/version', VERSION)):
        info = tarfile.TarInfo(name)
        info.size, info.mode = len(text), 0o755
        tar.addfile(info, io.BytesIO(text.encode()))
    self.archive = archive.getvalue()
    (self.bundle / 'SHA256SUMS').write_text(f'{hashlib.sha256(self.archive).hexdigest()}  cargo.tar.xz\n')
    Server.files, Server.asked, Server.cut = {'cargo.tar.xz': self.archive}, [], []
    self.server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Server)
    threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': 0.02}).start()
    self.addCleanup(self.disconnect)

  def disconnect(self):
    self.server.shutdown()
    self.server.server_close()

  def build(self, *plan, files=('libsample.so',), **env):
    self.plan.write_text(''.join(f'{step}\n' for step in plan))
    Path(f'{self.plan}.calls').write_text('')
    return subprocess.run(['bash', self.bundle / 'build.sh', self.workspace, *files], capture_output=True, text=True, timeout=30,
                          env=os.environ | {'CARROT_RUST_DIR': str(self.store), 'PLAN': str(self.plan), 'CARROT_RUST_FETCH_LIMIT': '8',
                                            'CARROT_RUST_SOURCE': f'http://127.0.0.1:{self.server.server_port}/'} | env)

  def calls(self):
    return [int(line) for line in Path(f'{self.plan}.calls').read_text().split()]

  @property
  def output(self):
    return self.store / 'out/sample/libsample.so'

  def test_builds_and_downloads_once(self):
    result = self.build()
    self.assertEqual(result.returncode, 0, result.stderr)
    self.assertEqual(self.output.read_text(), 'built\n')
    toolchain = self.store / 'toolchain' / VERSION
    self.assertEqual(sorted(p.name for p in toolchain.iterdir()), ['bin'])
    (toolchain / 'kept').touch()
    self.assertEqual(self.build().returncode, 0)
    self.assertTrue((toolchain / 'kept').exists())
    shutil.rmtree(toolchain)  # what onroad_build.py does when it is not needed for a while
    self.assertEqual(self.build().returncode, 0)
    self.assertEqual(Server.asked, [None])

  def test_a_broken_connection_continues_where_it_stopped(self):
    Server.cut = [40]
    self.assertEqual(self.build().returncode, 0)
    self.assertEqual(Server.asked, [None, 'bytes=40-'])

  def test_a_download_continues_after_a_restart(self):
    partial = self.store / 'archives/cargo.tar.xz.partial'
    partial.parent.mkdir(parents=True)
    for have in (50, len(self.archive)):
      partial.write_bytes(self.archive[:have])
      self.assertEqual(self.build().returncode, 0)
      self.assertEqual(Server.asked.pop(), f'bytes={have}-')
      shutil.rmtree(self.store / 'toolchain')
      (self.store / 'archives/cargo.tar.xz').unlink()

  def test_no_connection_can_be_tried_again(self):
    source = self.server.server_address
    self.server.server_close()
    self.assertEqual(self.build(CARROT_RUST_FETCH_LIMIT='1').returncode, 3)
    started = time.monotonic()  # without any connection it does not use up a long limit
    self.assertEqual(self.build(CARROT_RUST_FETCH_LIMIT='600').returncode, 3)
    self.assertLess(time.monotonic() - started, 25)
    self.assertFalse((self.store / 'toolchain' / VERSION).exists())
    self.server.shutdown()
    self.server = http.server.ThreadingHTTPServer(source, Server)
    threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': 0.02}).start()
    self.assertEqual(self.build().returncode, 0)

  def test_damaged_archive_is_refused_and_not_kept(self):
    Server.files = {'cargo.tar.xz': self.archive + b'x'}
    self.assertEqual(self.build().returncode, 2)
    self.assertFalse((self.store / 'toolchain' / VERSION).exists())
    self.assertEqual(list((self.store / 'archives').iterdir()), [])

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
