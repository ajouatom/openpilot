import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

from openpilot.selfdrive.ui import onroad_build as ob
from openpilot.selfdrive.ui.onroad_native.tools import input_hash as ih

pytestmark = pytest.mark.skipif(os.name != 'posix', reason='runs on the device')


@pytest.fixture
def device(tmp_path, monkeypatch):
  root, store = tmp_path / 'repo', tmp_path / 'store'
  store.mkdir()
  code = {'inputs': 'new'}
  monkeypatch.setattr(ih, 'ROOT', root)
  monkeypatch.setattr(ih, 'input_hash', lambda: code['inputs'])
  monkeypatch.setattr(ih, 'write_manifest', lambda folder: (folder / 'manifest').write_text(code['inputs']))
  monkeypatch.setattr(ob, '_loads', lambda library, abi: library.read_text() == 'good')

  def check(folder, inputs):
    if not (folder / 'manifest').exists() or (folder / 'manifest').read_text() != inputs:
      raise ih.Mismatch('old')
  monkeypatch.setattr(ih, 'check', check)

  class Device:
    calls = 0
    results = []  # (종료 코드, 라이브러리 내용)

    def compile(self, root, workspace, store, library, show):
      self.calls += 1
      result, text = self.results.pop(0)
      if result == 0:
        out = store / 'out/onroad_native'
        out.mkdir(parents=True, exist_ok=True)
        (out / library).write_text(text)
      return result

  found = Device()
  found.store, found.code = store, code
  found.out = store / 'out/onroad_native'
  found.prebuilt = root / ih.WORKSPACE / 'prebuilt' / ob.platform.machine()
  found.prebuilt.mkdir(parents=True)
  (found.prebuilt / 'manifest').write_text('old')
  monkeypatch.setattr(ob, '_compile', found.compile)
  return found


def test_builds_once_when_the_code_came_first(device):
  device.results = [(0, 'good')]
  assert ob.build(device.store).startswith('built in')
  assert (device.out / 'manifest').read_text() == 'new'
  assert ob.build(device.store).startswith('nothing to build') and device.calls == 1


def test_a_current_prebuilt_needs_no_build_and_frees_the_space(device):
  for name in ('archives', 'toolchain/1.94.1', 'cargo-home', 'build/onroad_native', 'out/onroad_native'):
    (device.store / name).mkdir(parents=True)
  (device.store / 'onroad_native.failures.json').write_text('{}')
  (device.prebuilt / 'manifest').write_text('new')
  assert ob.build(device.store).startswith('nothing to build') and device.calls == 0
  assert sorted(p.name for p in device.store.iterdir()) == ['archives', 'build', 'onroad_native.failures.json', 'out']


@pytest.mark.parametrize('bad', [(1, ''), (0, 'broken')])
def test_gives_up_after_repeated_failures_until_the_code_changes(device, bad):
  device.results = [bad, bad]
  for _ in range(2):
    assert ob.build(device.store).startswith('failed')
    assert not (device.out / 'manifest').exists()
  assert ob.build(device.store).startswith('gave up') and device.calls == 2
  device.code['inputs'] = 'newer'
  device.results = [(0, 'good')]
  assert ob.build(device.store).startswith('built in')


@pytest.mark.parametrize('result, text', [(ob.CANNOT_BUILD, 'cannot build here'), (ob.NOT_FETCHED, 'Rust is not downloaded yet')])
def test_what_the_code_did_not_cause_is_not_counted_as_a_failure(device, result, text):
  device.results = [(result, '')]
  assert ob.build(device.store).startswith(text)
  assert not ob._state(device.store).exists()


def test_a_full_disk_is_left_alone(device, monkeypatch):
  monkeypatch.setattr(ob, 'NEEDED_BYTES', 1 << 60)
  assert ob.build(device.store).startswith('cannot build here') and device.calls == 0
  assert not ob._state(device.store).exists()


def test_a_pull_during_the_build_does_not_label_old_code_as_new(device, monkeypatch):
  compile_library = device.compile

  def pulled(*args):
    device.code['inputs'] = 'newer'
    return compile_library(*args)
  monkeypatch.setattr(ob, '_compile', pulled)
  device.results = [(0, 'good')]
  assert 'changed during the build' in ob.build(device.store)
  assert not device.out.exists()


def test_a_problem_never_stops_the_boot(device, monkeypatch, capsys):
  monkeypatch.setenv('CARROT_RUST_DIR', str(device.store))
  monkeypatch.setenv('CARROT_UI_RENDERER', 'legacy')
  ob.run(print)
  assert device.calls == 0
  monkeypatch.setenv('CARROT_UI_RENDERER', 'native')
  monkeypatch.setattr(ob, '_compile', lambda *args: 1 / 0)
  ob.run(print)
  assert 'stopped: ZeroDivisionError' in capsys.readouterr().out


def test_the_boot_screen_says_what_is_going_on(tmp_path):
  workspace, store = tmp_path / 'code', tmp_path / 'store'
  workspace.mkdir()
  store.mkdir()
  (workspace / 'Cargo.lock').write_text('[[package]]\n' * 3)
  assert ob._progress(workspace, store) == 'Preparing Modern UI build'
  (store / 'toolchain').mkdir()
  (store / 'archives').mkdir()
  (store / 'archives/rustc.partial').write_bytes(bytes(2_000_000))
  assert ob._progress(workspace, store) == 'Downloading Rust · 2 MB / 100 MB'
  (store / 'onroad_native.log').write_text('   Compiling a v1\nwarning: x\n   Compiling b v1\n')
  assert ob._progress(workspace, store) == 'Building Modern UI · 2/3'


def test_the_compiler_finds_what_the_cpp_build_uses(tmp_path, monkeypatch):
  (tmp_path / 'capnproto.py').write_text("BIN_DIR = '/packages/capnp/bin'\n")
  monkeypatch.syspath_prepend(str(tmp_path))
  monkeypatch.delitem(sys.modules, 'capnproto', raising=False)
  assert ob._path().endswith(':/packages/capnp/bin')


def test_stopping_the_boot_stops_the_compiler_too(tmp_path):
  script = tmp_path / 'third_party/rust/build.sh'
  script.parent.mkdir(parents=True)
  script.write_text(f'(sleep 60 & echo $! > {tmp_path}/pid.new; mv {tmp_path}/pid.new {tmp_path}/pid; wait)\n')
  code = 'import sys, pathlib; from openpilot.selfdrive.ui import onroad_build; onroad_build._compile(*[pathlib.Path(sys.argv[1])] * 3, "x", print)'
  builder = subprocess.Popen([sys.executable, '-c', code, str(tmp_path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
  pid = tmp_path / 'pid'
  deadline = time.monotonic() + 20
  while not pid.exists() and time.monotonic() < deadline:
    time.sleep(0.05)
  stat = Path('/proc') / pid.read_text().strip() / 'stat'
  assert stat.exists()
  builder.send_signal(signal.SIGINT)
  assert builder.wait(timeout=3) != 0
  time.sleep(0.3)
  assert not stat.exists() or stat.read_text().rsplit(')', 1)[1].split()[0] == 'Z'


def test_a_slow_build_does_not_hold_up_the_boot(tmp_path, monkeypatch):
  script = tmp_path / 'third_party/rust/build.sh'
  script.parent.mkdir(parents=True)
  script.write_text('sleep 30\n')
  monkeypatch.setattr(ob, 'TIME_LIMIT', 1)
  started = time.monotonic()
  assert ob._compile(tmp_path, tmp_path, tmp_path, 'x', print) == ob.OUT_OF_TIME
  assert time.monotonic() - started < 5


def test_failure_record_survives_garbage(tmp_path):
  ob._state(tmp_path).write_text('[]')
  assert ob._failures(tmp_path, 'new') == 0
  ob._state(tmp_path).write_text(json.dumps({'inputs': 'new', 'failures': 1}))
  assert (ob._failures(tmp_path, 'new'), ob._failures(tmp_path, 'newer')) == (1, 0)
