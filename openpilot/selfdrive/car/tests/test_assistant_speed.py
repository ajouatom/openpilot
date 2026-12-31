"""Voice requests through the full production cruise helper, with no vehicle IO."""
import threading
import time

import pytest

from openpilot.selfdrive.car.tests.test_toyota_pcm_mode0 import full_helper, make_cs, SubMaster, step as cruise_step  # noqa: F401
from openpilot.selfdrive.car.tests.control_transport import SpeedHarness
from openpilot.selfdrive.carrot.bluetooth.model import atomic_json, read_json


@pytest.fixture
def voice(full_helper, tmp_path):  # noqa: F811 - imported pytest fixture
  tmp_path = tmp_path / 'speed'
  full_helper.assistant_speed = SpeedHarness(tmp_path)
  full_helper._cruise_speed_min = 30
  full_helper._cruise_speed_max = 160
  return full_helper, tmp_path


def step(helper, cs, sm):
  speed = helper.assistant_speed
  speed.service(helper.params)
  result = cruise_step(helper, cs, sm)
  speed.service(helper.params)
  if speed.gap_watch is not None:
    result = cruise_step(helper, cs, sm)
    speed.service(helper.params)
  return result


def request(root, action, value=None):
  atomic_json(root / 'request.json', {'id': 'a' * 43, 'time': time.monotonic(), 'action': action, 'value': value})


def state(cs):
  sm = SubMaster(cs)
  sm.alive['carControl'] = sm.valid['carControl'] = True
  sm.recv_time['carControl'] = time.monotonic()
  return sm


@pytest.mark.parametrize(('action', 'value', 'expected'), [('speed_set', 100, 100), ('speed_down', 10, 73)])
def test_absolute_and_decrease_apply_once_without_engagement(voice, action, value, expected):
  helper, root = voice
  helper._lat_enabled = False
  cs = make_cs()
  request(root, action, value)
  sm = state(cs)
  assert step(helper, cs, sm) == expected
  assert not helper._lat_enabled
  assert read_json(root / 'result.json')['status'] == 'applied'
  assert step(helper, cs, sm) == expected  # The same file is never another press.


@pytest.mark.parametrize('action,value,limit,target', [
  ('gap_set', 1, 3, 1), ('gap_set', 2, 3, 2), ('gap_set', 3, 3, 3),
  ('gap_set', 4, 4, 4), ('gap_max', None, 4, 4), ('gap_min', None, 4, 1),
])
def test_gap_command_through_cruise_helper_preserves_speed_and_lateral(voice, action, value, limit, target):
  helper, root = voice
  helper.params.values.update(LongitudinalPersonality=1, LongitudinalPersonalityMax=limit, CruiseGapLevels=0)
  helper._lat_enabled = False
  cs = make_cs()
  request(root, action, value)
  assert step(helper, cs, state(cs)) == 83
  assert helper.params.get_int('LongitudinalPersonality') == target - 1
  result = read_json(root / 'result.json')
  assert result['status'] in ('applied', 'unchanged')
  assert result['current'] == target and result['unit'] == 'gap_level'
  assert not helper._lat_enabled
  assert step(helper, cs, state(cs)) == 83


def test_gap_max_uses_reduced_button_cycle_and_out_of_range_is_rejected(voice):
  helper, root = voice
  helper.params.values.update(LongitudinalPersonality=0, LongitudinalPersonalityMax=4, CruiseGapLevels=2)
  cs = make_cs()
  request(root, 'gap_max')
  assert step(helper, cs, state(cs)) == 83
  assert helper.params.get_int('LongitudinalPersonality') == 1
  atomic_json(root / 'request.json', {'id': 'b' * 43, 'time': time.monotonic(), 'action': 'gap_set', 'value': 3})
  assert step(helper, cs, state(cs)) == 83
  assert read_json(root / 'result.json')['reason'] == 'gap_out_of_range'
  assert helper.params.get_int('LongitudinalPersonality') == 1


def test_speed_up_uses_remote_res_behavior_without_lateral_enable(voice):
  helper, root = voice
  cs = make_cs()
  helper._lat_enabled = False
  request(root, 'speed_up')
  actual = step(helper, cs, state(cs))
  assert not helper._lat_enabled
  result = read_json(root / 'result.json')
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 83
  helper.bluetooth_commands.action = 'accelCruise'
  remote = step(helper, cs, state(cs))
  assert actual == remote and actual > 83
  assert result['current'] == actual and result['status'] == 'applied'


@pytest.mark.parametrize('condition', ['stale', 'disabled', 'long_inactive', 'brake', 'gas', 'park', 'can_invalid', 'stock_long', 'pcm_follow'])
@pytest.mark.parametrize('action,value', [('speed_set', 100), ('gap_set', 1), ('gap_max', None)])
def test_unsafe_or_unavailable_state_rejects_and_never_runs_later(voice, condition, action, value):
  helper, root = voice
  cs = make_cs()
  sm = state(cs)
  if condition == 'stale':
    sm.recv_time['carControl'] -= 1
  elif condition == 'disabled':
    sm['carControl'].enabled = False
  elif condition == 'long_inactive':
    sm['carControl'].longActive = False
  elif condition == 'brake':
    cs.brakePressed = True
  elif condition == 'gas':
    cs.gasPressed = True
  elif condition == 'park':
    cs.gearShifter = 'park'
  elif condition == 'can_invalid':
    cs.canValid = False
  elif condition == 'stock_long':
    helper.CP.openpilotLongitudinalControl = False
  elif condition == 'pcm_follow':
    helper.params.values['SpeedFromPCM'] = 1
  gap_before = helper.params.get_int('LongitudinalPersonality')
  request(root, action, value)
  step(helper, cs, sm)
  assert read_json(root / 'result.json')['status'] == 'rejected'
  cs = make_cs()
  helper.CP.openpilotLongitudinalControl = True
  helper.speed_from_pcm = 0
  helper.params.values['SpeedFromPCM'] = 0
  step(helper, cs, state(cs))
  assert helper.v_cruise_kph != 100
  assert helper.params.get_int('LongitudinalPersonality') == gap_before


@pytest.mark.parametrize('operation', ['request', 'cancel', 'gap', 'result'])
def test_stalled_assistant_io_never_blocks_cruise_or_replays_late_command(voice, monkeypatch, operation):
  helper, root = voice
  now = [time.monotonic()]
  speed = helper.assistant_speed = SpeedHarness(root, lambda: now[0])
  cs = make_cs()
  sm = state(cs)
  helper.params.values.update(LongitudinalPersonality=1, LongitudinalPersonalityMax=3, CruiseGapLevels=0)
  atomic_json(root / 'request.json', {'id': 'a' * 43, 'time': now[0],
                                      'action': 'gap_min' if operation == 'gap' else 'speed_set', 'value': 100})
  if operation == 'result':
    speed.service(helper.params)
    assert cruise_step(helper, cs, sm) == 100

  entered, release = threading.Event(), threading.Event()
  control = threading.get_ident()

  def stall():
    assert threading.get_ident() != control
    entered.set()
    assert release.wait(5)

  from openpilot.selfdrive.carrot import assistant_publisher
  original_read = assistant_publisher.read

  def read(path):
    if path.parent == root and path.stem == operation:
      stall()
    return original_read(path)

  def write(path, result):
    stall()
    atomic_json(path, result)

  class WorkerParams:
    def get_int(self, key):
      if key == 'LongitudinalPersonality' and operation == 'gap':
        stall()
      return helper.params.get_int(key)

  monkeypatch.setattr(assistant_publisher, 'read', read)
  if operation == 'result':
    monkeypatch.setattr('openpilot.selfdrive.carrot.assistant_speed.atomic_json', write)
  worker = threading.Thread(target=speed.service, args=(WorkerParams(),))
  worker.start()
  try:
    assert entered.wait(5)
    expected = 100 if operation == 'result' else 83
    for _ in range(15):
      now[0] += .01
      assert cruise_step(helper, cs, sm) == expected
    assert worker.is_alive()
  finally:
    release.set()
    worker.join(5)
  assert not worker.is_alive()
  monkeypatch.setattr(assistant_publisher, 'read', original_read)
  speed.service(helper.params)
  assert cruise_step(helper, cs, sm) == expected
  speed.service(helper.params)
  assert read_json(root / 'result.json')['status'] == ('applied' if operation == 'result' else 'expired')
  assert helper.params.get_int('LongitudinalPersonality') == 1
  assert cruise_step(helper, cs, sm) == expected


def test_revocation_while_waiting_for_cruise(voice):
  helper, root = voice
  request(root, 'speed_set', 100)
  helper.assistant_speed.service(helper.params)
  atomic_json(root / 'cancel.json', {'id': 'a' * 43})
  cs = make_cs()
  assert step(helper, cs, state(cs)) == 83
  assert read_json(root / 'result.json')['status'] == 'cancelled'


def test_gap_feedback_cannot_override_next_driver_input(voice, monkeypatch):
  helper, root = voice
  helper.params.values.update(LongitudinalPersonality=1, LongitudinalPersonalityMax=3, CruiseGapLevels=0)
  cs = make_cs()
  helper._lat_enabled = False
  request(root, 'gap_min')
  helper.assistant_speed.service(helper.params)
  assert cruise_step(helper, cs, state(cs)) == 83
  assert helper.assistant_speed.gap_watch is not None
  original = helper._update_cruise_buttons

  def driver_input(*args):
    result = original(*args)
    helper._lat_enabled = True
    return result

  monkeypatch.setattr(helper, '_update_cruise_buttons', driver_input)
  cruise_step(helper, cs, state(cs))
  assert helper._lat_enabled


@pytest.mark.parametrize('stamp,read_at,delay', [(99.99, 100., 0.), (100., 101.01, 0.), (100., 100., .031)])
def test_restart_expiry_and_stale_handoff_are_consumed_once(voice, stamp, read_at, delay):
  helper, root = voice
  now = [100.]
  speed = helper.assistant_speed = SpeedHarness(root, lambda: now[0])
  atomic_json(root / 'request.json', {'id': 'a' * 43, 'time': stamp, 'action': 'speed_set', 'value': 100})
  now[0] = read_at
  speed.service(helper.params)
  now[0] += delay
  cs = make_cs()
  assert cruise_step(helper, cs, state(cs)) == 83
  speed.service(helper.params)
  assert read_json(root / 'result.json')['status'] == 'expired'
  assert not speed.pending
