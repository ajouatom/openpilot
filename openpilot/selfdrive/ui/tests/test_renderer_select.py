import ast
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.ui import renderer_select as rs
from openpilot.selfdrive.ui.onroad_native.tools import input_hash

UI_DIR = Path(rs.__file__).parent
ROOT = UI_DIR.parents[2]


@pytest.fixture
def device(monkeypatch, tmp_path):
  """토글이 1 인 기기. params, 부팅 id, /dev/shm 과 /data 자리를 임시 폴더로 바꾼다."""
  toggle = tmp_path / 'toggle'
  toggle.write_text('1')
  boot = tmp_path / 'boot_id'
  boot.write_text('boot-1')
  state = NS(value=1, commit='a' * 40, toggle=toggle, boot=boot, logs=[], resets=0, stamp=0)

  def set_toggle():
    state.stamp += 1_000_000_000
    os.utime(toggle, ns=(state.stamp, state.stamp))
  state.set_toggle = set_toggle
  set_toggle()

  def reboot(name):
    boot.write_text(name)
    for path in (rs.BOOT_STATE, rs.RUNNING):
      path.unlink(missing_ok=True)
  state.reboot = reboot

  def reset():
    state.resets += 1
  log = NS(info=state.logs.append, warning=state.logs.append, error=state.logs.append)
  def get(key, return_default=False):
    if key == 'GitCommit':
      return state.commit
    return 1 if return_default and state.value is None else state.value

  monkeypatch.setitem(sys.modules, 'openpilot.common.params',
                      NS(Params=lambda: NS(get=get, get_param_path=lambda key: str(toggle))))
  monkeypatch.setitem(sys.modules, 'openpilot.common.swaglog', NS(cloudlog=log))
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.native_display', NS(reset_lost_display=reset))
  monkeypatch.delitem(sys.modules, 'openpilot.selfdrive.ui.ui_state', raising=False)
  for name in (rs.ENV, rs.CLEAN_EXEC):
    monkeypatch.delenv(name, raising=False)
  monkeypatch.setenv('CARROT_RUST_DIR', str(tmp_path / 'store'))
  monkeypatch.setattr(rs, 'BOOT_ID', boot)
  monkeypatch.setattr(rs, 'BOOT_STATE', tmp_path / 'boot.json')
  monkeypatch.setattr(rs, 'RUNNING', tmp_path / 'running')
  monkeypatch.setattr(rs, '_active', False)
  return state


@pytest.fixture
def host(monkeypatch):
  calls = []
  monkeypatch.setattr(rs, 'find_library', lambda: Path('lib.so'))
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.native_host',
                      NS(NativeHost=lambda library, failures: calls.append(failures) or 'host'))
  return calls


@pytest.mark.parametrize('env, param, expected', [
  (None, 0, False), (None, 1, True), (None, None, True), (None, 2, False), (None, -1, False),
  ('legacy', 1, False), ('native', 0, True), ('native', 1, True), ('NATIVE', 1, False), ('', 1, False), ('1', 1, False),
])
def test_environment_wins_over_the_param_and_unknown_means_legacy(device, monkeypatch, env, param, expected):
  device.value = param
  if env is not None:
    monkeypatch.setenv(rs.ENV, env)
  assert rs.native_requested() is expected


def test_params_without_the_new_key_mean_legacy(device, monkeypatch):
  def fail(key, return_default=False):
    raise KeyError(key)
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', NS(Params=lambda: NS(get=fail)))
  assert not rs.native_requested()


@pytest.mark.parametrize('env, param', [('legacy', 1), (None, 0)])
def test_off_reads_and_imports_nothing_new(env, param):
  code = f"""
import sys, types
sys.modules['openpilot.common.params'] = types.SimpleNamespace(Params=lambda: types.SimpleNamespace(get=lambda key, return_default=False: {param}))
from openpilot.selfdrive.ui import renderer_select as rs
opened = []
before = set(sys.modules)
sys.addaudithook(lambda event, args: opened.append(args[0]) if event == 'open' else None)
services = ['modelV2']
assert rs.load_native() is None and not rs.native_active() and rs.ui_services(services) is services
new = set(sys.modules) - before
assert not new and not opened, (new, opened)
assert not [m for m in sys.modules if 'ui.native_' in m or 'onroad_native' in m or m in ('ctypes', 'hashlib')]
"""
  environment = {k: v for k, v in os.environ.items() if k != rs.ENV} | {'PYTHONPATH': str(ROOT)} | ({rs.ENV: env} if env else {})
  result = subprocess.run([sys.executable, '-c', code], env=environment, capture_output=True, text=True)
  assert result.returncode == 0, result.stderr


def test_ui_py_creates_no_subscription_before_choosing():
  # manager 가 미리 import 하는 모듈이라 맨 위에서는 ui_state 로 이어지는 것을 읽으면 안 된다.
  tree = ast.parse((UI_DIR / 'ui.py').read_text(encoding='utf-8'))
  top = {n.module for n in tree.body if isinstance(n, ast.ImportFrom)}
  assert top == {'openpilot.system.hardware', 'openpilot.common.realtime', 'openpilot.common.display_scheduling',
                 'openpilot.selfdrive.ui.carrot_ui_sched', 'openpilot.selfdrive.ui.renderer_select'}
  main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
  lines = [ast.unparse(n) for n in main.body]
  assert lines.index('native = load_native()') < next(i for i, line in enumerate(lines) if 'run(native)' in line)
  assert not any('import_ui()' in line for line in lines)


@pytest.mark.parametrize('native', [None, NS(errors=[])])
def test_an_exception_in_the_ui_reaches_the_native_host(monkeypatch, native):
  if native:
    native.record_exception = native.errors.append
  tree = ast.parse((UI_DIR / 'ui.py').read_text(encoding='utf-8'))
  functions = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ('main', 'run')]
  error = KeyError('modelV2')

  def fail(*args, **kwargs):
    raise error
  scope = {'ui_state': None, 'TICI': False, 'DisplayScheduler': fail}
  monkeypatch.setattr(rs, 'load_native', lambda: native)
  exec(compile(ast.Module(functions, []), 'ui.py', 'exec'), scope)
  with pytest.raises(KeyError):
    scope['main']()
  assert native is None or native.errors == [error]


@pytest.mark.parametrize('big, expected', [
  (True, {'deviceState', 'pandaStates', 'wideRoadCameraState', 'selfdriveState', 'carControl', 'carrotMan'}),
  (False, {'deviceState', 'pandaStates', 'wideRoadCameraState', 'selfdriveState', 'carControl', 'carrotMan',
           'carState', 'driverMonitoringState', 'driverStateV2', 'liveCalibration'}),
])
def test_native_subscriptions(device, monkeypatch, big, expected):
  tree = ast.parse((UI_DIR / 'ui_state.py').read_text(encoding='utf-8'))
  call = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'ui_services')
  legacy = ast.literal_eval(call.args[0])
  assert len(legacy) == 31 and expected <= set(legacy)

  monkeypatch.setitem(sys.modules, 'openpilot.system.ui.lib.application', NS(gui_app=NS(big_ui=lambda: big)))
  assert rs.ui_services(legacy) is legacy
  monkeypatch.setattr(rs, '_active', True)
  services = rs.ui_services(legacy)
  assert set(services) == expected and len(services) == len(expected)


def test_success_marks_the_run_and_a_clean_exit_clears_it(device, host):
  assert rs.load_native() == 'host' and rs.native_active()
  assert rs.RUNNING.read_text() == str(os.getpid())
  host[0].finish()
  assert not rs.RUNNING.exists()
  assert rs.load_native() == 'host'


def test_load_failure_falls_back_without_counting(device, host, monkeypatch):
  def fail():
    raise rs.Unavailable('inputs differ')
  monkeypatch.setattr(rs, 'find_library', fail)
  assert rs.load_native() is None and not rs.native_active()
  assert 'inputs differ' in device.logs[-1]
  assert not rs.RUNNING.exists() and not rs.BOOT_STATE.exists()


def test_failure_keeps_legacy_until_reboot(device, host):
  rs.load_native()
  host[0].record('start failed (-3)')
  assert rs.load_native() is None
  assert 'start failed (-3)' in device.logs[-1] and device.resets == 0
  device.reboot('boot-2')
  assert rs.load_native() == 'host'


def test_crash_is_detected_and_the_display_is_reset_once(device, host):
  rs.load_native()
  rs.RUNNING.write_text('0')  # 표시를 남기고 죽은 프로세스
  assert rs.load_native() is None and rs.load_native() is None
  assert device.resets == 1 and not rs.RUNNING.exists()


@pytest.mark.skipif(sys.platform != 'linux', reason='/proc')
def test_another_running_ui_is_left_alone(device, host):
  rs.RUNNING.write_text(str(os.getppid()))
  assert rs.load_native() is None
  assert rs.RUNNING.read_text() == str(os.getppid()) and not rs.BOOT_STATE.exists() and device.resets == 0


def fail_in(device, host, *boots):
  for name in boots:
    device.reboot(name)
    assert rs.load_native() == 'host', name
    host[-1].record('crash')


def test_three_failed_boots_in_a_row_wait_for_the_toggle(device, host, monkeypatch):
  fail_in(device, host, 'a', 'b', 'c')
  for name in ('d', 'e'):
    device.reboot(name)
    assert rs.load_native() is None
    assert '3 boots in a row' in device.logs[-1]
  monkeypatch.setenv(rs.ENV, 'native')
  assert rs.load_native() == 'host'
  host[-1].finish()
  monkeypatch.delenv(rs.ENV)
  device.reboot('f')
  device.set_toggle()
  assert rs.load_native() == 'host'


def test_a_good_boot_ends_the_streak(device, host):
  fail_in(device, host, 'a', 'b')
  device.reboot('good')
  assert rs.load_native() == 'host'
  host[-1].finish()
  fail_in(device, host, 'c', 'd', 'e')
  device.reboot('f')
  assert rs.load_native() is None


def die_in(device, host, name):
  device.reboot(name)
  assert rs.load_native() == 'host', name
  host[-1].drawing(True)


def test_interrupted_draw_protects_one_boot_without_permanent_lockout(device, host):
  for i in range(4):
    die_in(device, host, f'drive-{i}')
    device.reboot(f'recovery-{i}')
    assert rs.load_native() is None and rs.load_native() is None
    assert 'drawing' in device.logs[-1]
  device.reboot('retry')
  assert rs.load_native() == 'host'


@pytest.mark.parametrize('previous', [
  {'drawing': 'old-boot'}, {'deaths': 2, 'boots': 2}, {'boots': 3, 'tried': 'old-boot', 'failed': 'old-boot'},
])
def test_first_upgrade_retries_unversioned_history_once(device, host, previous):
  path = rs.store() / 'onroad_native.failures.json'
  path.parent.mkdir()
  path.write_text(json.dumps({'toggle': device.toggle.stat().st_mtime_ns, **previous}))
  fail_in(device, host, 'a', 'b', 'c')
  device.reboot('d')
  assert rs.load_native() is None and '3 boots in a row' in device.logs[-1]


@pytest.mark.parametrize('failure', ['interrupted', 'crashes'])
def test_update_retries_without_rewriting_settings(device, host, failure):
  stamp = device.toggle.stat().st_mtime_ns
  if failure == 'interrupted':
    die_in(device, host, 'old')
  else:
    fail_in(device, host, 'a', 'b', 'c')
  device.commit = 'b' * 40
  device.reboot('updated')
  assert rs.load_native() == 'host'
  assert device.toggle.stat().st_mtime_ns == stamp
  host[-1].record('renderer failed (-5)')
  assert rs.load_native() is None


def test_manual_legacy_survives_an_update(device, host):
  fail_in(device, host, 'a', 'b', 'c')
  device.value = 0
  device.set_toggle()
  device.commit = 'b' * 40
  device.reboot('updated')
  assert rs.load_native() is None and len(host) == 3


def test_missing_commit_does_not_unlock_a_failed_renderer(device, host):
  fail_in(device, host, 'a', 'b', 'c')
  device.commit = None
  device.reboot('unknown')
  assert rs.load_native() is None and '3 boots in a row' in device.logs[-1]


def test_interrupted_draw_does_not_count_as_a_renderer_crash(device, host):
  die_in(device, host, 'cut')
  device.reboot('recovery')
  assert rs.load_native() is None
  fail_in(device, host, 'a', 'b', 'c')
  device.reboot('d')
  assert rs.load_native() is None and '3 boots in a row' in device.logs[-1]


@pytest.mark.parametrize('end', ['gave the display back', 'closed', 'drew long enough'])
def test_power_loss_after_a_good_end_is_not_a_death(device, host, monkeypatch, end):
  die_in(device, host, 'a')
  if end == 'gave the display back':
    host[-1].drawing(False)
  elif end == 'closed':
    host[-1].finish()
  else:
    host[-1].tick()
    monkeypatch.setattr(rs, 'SURVIVED', 0.0)
    host[-1].tick()
    host[-1].drawing(True)  # 그 뒤로는 표시하지 않는다
  device.reboot('b')
  assert rs.load_native() == 'host'


def test_a_long_drive_clears_the_drawing_marker(device, host, monkeypatch):
  die_in(device, host, 'a')
  device.reboot('b')
  assert rs.load_native() is None
  die_in(device, host, 'c')
  monkeypatch.setattr(rs, 'SURVIVED', 0.0)
  host[-1].tick()
  assert 'drawing' not in json.loads((rs.store() / 'onroad_native.failures.json').read_text())


def test_a_ui_crash_while_drawing_is_not_a_device_death(device, host):
  die_in(device, host, 'a')
  rs.RUNNING.write_text('0')
  assert rs.load_native() is None
  device.reboot('b')
  assert rs.load_native() == 'host'


def test_setting_the_toggle_again_retries_in_the_same_boot(device, host):
  rs.load_native()
  host[0].record('crash')
  assert rs.load_native() is None
  device.set_toggle()
  assert rs.load_native() == 'host'


def test_preimported_legacy_ui_is_replaced_by_a_clean_process(device, host, monkeypatch):
  calls = []
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.ui_state', NS())
  monkeypatch.setattr(os, 'execve', lambda *args: calls.append(args) or (_ for _ in ()).throw(OSError('stub')))
  assert rs.load_native() is None
  executable, args, environment = calls[0]
  assert args == [executable, '-m', 'openpilot.selfdrive.ui.ui'] and environment[rs.CLEAN_EXEC] == '1'
  monkeypatch.setenv(rs.CLEAN_EXEC, '1')
  assert rs.load_native() is None and len(calls) == 1


MESSAGES = {'log.capnp/struct CarState': ['vEgo @0:Float32']}


def write_library(folder, inputs, shared='now'):
  import platform
  folder.mkdir(parents=True)
  library = folder / input_hash.LIBRARY
  library.write_bytes(b'library')
  (folder / input_hash.MANIFEST).write_text(json.dumps({
    'schema': input_hash.SCHEMA, 'abi': input_hash.ABI, 'arch': platform.machine(), 'rust': '1.94.1', 'inputs': inputs,
    'shared': shared, 'host': 'now', 'assets': ['images/carrot.png'], 'files': {input_hash.LIBRARY: input_hash.file_hash(library)}, 'messages': MESSAGES}))
  return library


@pytest.mark.parametrize('prebuilt, built, expected', [
  ('now', 'now', 'prebuilt'), ('old', 'now', 'built'), (None, 'now', 'built'), ('old', 'old', 'prebuilt'), ('old', None, 'prebuilt'),
  ('unusable', 'old', 'built'), ('unusable', 'unusable', None), (None, None, None),
])
def test_an_older_library_is_used_only_without_a_current_one(device, monkeypatch, tmp_path, prebuilt, built, expected):
  import platform
  monkeypatch.setattr(input_hash, 'ROOT', tmp_path / 'repo')
  monkeypatch.setattr(input_hash, 'input_hash', lambda: 'now')
  monkeypatch.setattr(input_hash, 'messages', lambda root: MESSAGES)
  monkeypatch.setattr(input_hash, 'rust_version', lambda root: '1.94.1')
  monkeypatch.setattr(input_hash, 'shared_hash', lambda root: 'now')
  monkeypatch.setattr(input_hash, 'host_hash', lambda root: 'now')
  monkeypatch.setattr(input_hash, 'assets', lambda root: ['images/carrot.png', 'images/new.png'])
  folders = {'prebuilt': tmp_path / 'repo' / input_hash.WORKSPACE / 'prebuilt' / platform.machine(),
             'built': tmp_path / 'store/out/onroad_native'}
  libraries = {name: write_library(folders[name], inputs, 'old' if inputs == 'unusable' else 'now')
               for name, inputs in (('prebuilt', prebuilt), ('built', built)) if inputs}
  if expected:
    assert rs.find_library() == libraries[expected]
    assert ('older than the code' in ''.join(device.logs)) == ('now' not in (prebuilt, built))
  else:
    with pytest.raises(rs.Unavailable):
      rs.find_library()


def test_missing_inputs_mean_legacy(device, monkeypatch):
  def fail():
    raise input_hash.InputError('missing input: Cargo.lock')
  monkeypatch.setattr(input_hash, 'input_hash', fail)
  assert rs.load_native() is None
  assert 'Cargo.lock' in device.logs[-1]
