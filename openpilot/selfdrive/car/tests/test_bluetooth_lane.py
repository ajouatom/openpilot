"""Explicit remote taps may enter ordinary lane admission; autonomous lamps may not."""
# ruff: noqa: F811 -- imported pytest fixtures are injected by their names below.
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car.tests.test_hyundai_kick import output, source_output, submitted  # noqa: F401
from openpilot.selfdrive.car import hyundai_kick as kick
from test_blinker_tbt import scene

# joongyu01/carrot-wip-dev: carrot-wip's KickOutput lease is inert here (HyundaiSafetyFlags.CANFD_BLINKER_KICK = 0,
# see values.py), so a Bluetooth tap never reaches it; same skip as test_hyundai_kick.py.
kick_inert = pytest.mark.skip(reason='KickOutput is inert on joongyu01/carrot-wip-dev (CANFD_BLINKER_KICK = 0)')


@kick_inert
@pytest.mark.parametrize('speed', [1., 20.])
def test_validated_button_keeps_identity_through_common_policy(source_output, monkeypatch, tmp_path, speed):
  from blink_source import Events
  from blink_policy import Policy
  gate, _, record, _, cs = source_output
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  gate.owner.held = True
  journal = {'events':[{'id': 'press', 'time': 10., 'action': 'blinkerLeft', 'address': 'remote'}]}
  settings = {'devices':{'remote':{'enabled': True, 'mapping': {'left':'blinkerLeft'}}}}
  commands = Events(9.).read(journal, settings, {'time': 10., 'grabbed': ['remote']}, {}, {}, 10.)
  taps, hold = Policy().update(10., 2, True, commands, speed, 0., 'drive', True)
  record.update(stamp=10., ok=True, events=taps, hold=hold, devices=['remote'])
  assert gate.request(cs, 10., True, True) == 3
  gate.isolate(submitted(3), NS(meta=NS(indicatorIsolationMask=0)), 10.01)
  permission = kick.read_json(tmp_path/'boundary-indicator.json', {}).get('bluetooth_lane_request')
  assert permission == ('press' if speed == 20. else None)


@kick_inert
@pytest.mark.parametrize('direction', [1, 2])
@pytest.mark.parametrize('fault', [None, 'disconnected', 'observation', 'hold', 'stale', 'rejected'])
def test_explicit_tap_permission_is_bound_to_accepted_output(source_output, monkeypatch, tmp_path, direction, fault):
  gate, _, record, _, cs = source_output
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  gate.owner.held = True
  event = {'id': 'button-1', 'time': 10., 'direction': 'left' if direction == 1 else 'right', 'device': 'remote'}
  record.update(stamp=10., ok=True, events=[event], hold=None, devices=['remote'])
  if fault == 'disconnected':
    record['devices'] = []
  if fault == 'observation':
    event.pop('device')
  if fault == 'hold':
    record['hold'] = dict(event, source='bluetooth')
  if fault == 'stale':
    record['stamp'] = 9.
  gate.request(cs, 10., True, fault != 'rejected')
  model = NS(meta=NS(indicatorIsolationMask=3))  # previous lamps must stay isolated
  gate.isolate(submitted(direction + 2), model, 10.01)
  journal = kick.read_json(tmp_path/'boundary-indicator.json', {})
  assert journal.get('bluetooth_lane_request') == ('button-1' if fault is None else None)
  if fault:
    return
  # The input event expires before the bounded one-touch transmission finishes.
  record.update(stamp=10.15, events=[])
  gate.request(cs, 10.15, True, True)
  gate.isolate(submitted(direction + 2), model, 10.15)
  assert kick.read_json(tmp_path/'boundary-indicator.json', {})['bluetooth_lane_request'] == 'button-1'
  record.update(stamp=10.2, devices=[])
  gate.request(cs, 10.2, True, True)
  journal = kick.read_json(tmp_path/'boundary-indicator.json', {})
  assert 'bluetooth_lane_request' not in journal
  assert journal['mask'] & direction


@kick_inert
@pytest.mark.parametrize('fault', ['expired', 'source_lost', 'driver_override', 'other_hold', 'opposite', 'off'])
def test_permission_cannot_resume_after_interruption(source_output, monkeypatch, tmp_path, fault):
  gate, values, record, _, cs = source_output
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  gate.owner.held = True
  event = {'id': 'button-1', 'time': 10., 'direction': 'left', 'device': 'remote'}
  record.update(stamp=10., ok=True, events=[event], hold=None, devices=['remote'])
  gate.request(cs, 10., True, True)
  model = NS(meta=NS(indicatorIsolationMask=1))
  gate.isolate(submitted(3), model, 10.01)
  record.update(stamp=10.2, events=[])
  now = 11.7 if fault == 'expired' else 10.2
  if fault == 'expired':
    record['stamp'] = now
  if fault == 'source_lost':
    record['stamp'] = 9.
  if fault == 'driver_override':
    cs.blinkerLever = 1
  if fault == 'other_hold':
    record['hold'] = {'id': 'automatic', 'direction': 'left', 'source': 'lane', 'time': now}
  if fault == 'opposite':
    cs.rightBlinker = True
  if fault == 'off':
    values['CanfdBlinkerKick'] = False
  gate.request(cs, now, True, True)
  journal = kick.read_json(tmp_path/'boundary-indicator.json', {})
  assert 'bluetooth_lane_request' not in journal
  assert journal['mask'] == 1
  # Fresh status is not a new button press.
  cs.blinkerLever, cs.rightBlinker = 0, False
  record.update(stamp=now+.05, hold=None)
  values['CanfdBlinkerKick'] = True
  gate.request(cs, now+.05, True, True)
  assert not gate.bluetooth_lane_live(now+.05)


@pytest.mark.parametrize('fault', ['stale', 'future', 'nan', 'wrong_mask', 'wrong_side', 'missing', 'empty', 'too_long'])
def test_bluetooth_journal_permission_fails_closed(fault):
  from openpilot.common.tbt_signal import bluetooth_lane_direction
  journal = {'time': 10., 'direction': 1, 'mask': 3, 'bluetooth_lane_request': 'button-1'}
  if fault == 'stale':
    journal['time'] = 9.79
  if fault == 'future':
    journal['time'] = 10.1
  if fault == 'nan':
    journal['time'] = float('nan')
  if fault == 'wrong_mask':
    journal['mask'] = 2
  if fault == 'wrong_side':
    journal['direction'] = 3
  if fault == 'missing':
    journal.pop('bluetooth_lane_request')
  if fault == 'empty':
    journal['bluetooth_lane_request'] = ''
  if fault == 'too_long':
    journal['bluetooth_lane_request'] = 'x'*101
  assert bluetooth_lane_direction(journal, 10.) == 0


@pytest.mark.parametrize('direction', [1, 2])
@pytest.mark.parametrize('fault', [None, 'bsd', 'geometry', 'torque_required', 'torque_confirmed', 'opposite_torque', 'inactive', 'slow', 'stale',
                                  'no_permission', 'wrong_direction', 'driver_invalid', 'hazard', 'no_lamp'])
def test_remote_lamp_uses_normal_lane_change_gates(monkeypatch, direction, fault):
  import sys
  monkeypatch.setitem(sys.modules, 'openpilot.system.hardware', NS(PC=True, TICI=False))
  from openpilot.selfdrive.controls.lib import desire_helper as module
  from openpilot.cereal import log
  values = {'CanfdBlinkerKick': 1, 'AutoBlinkerControl': 2}
  monkeypatch.setattr(module, 'Params', lambda: NS(get_int=lambda k: values.get(k, 0), get_bool=lambda k: bool(values.get(k, 0))))
  journal = {'time': 10., 'direction': direction, 'mask': 3, 'bluetooth_lane_request': 'button-1'}
  monkeypatch.setattr(module, 'read_json', lambda *args: journal)
  monkeypatch.setattr(module.time, 'monotonic', lambda: 10.05)
  h = module.DesireHelper(kick_supported=True)
  h._check_desire_state = lambda *args: None
  h._process_sides = lambda *args: None
  h.bluetooth_commands = NS(read=lambda **kw: None)
  side = h.left if direction == 1 else h.right
  side.lane_available = side.lane_change_available = side.lane_change_available_geom = True
  side.lane_exist_count.counter = 20
  side.dist_to_edge_far = 3.5
  s = scene()
  cs = s['cs']
  cs.turnSignalDriverValid, cs.turnSignalDriverDirection, cs.blinkerLever = True, 0, 0
  if fault == 'bsd':
    h.laneChangeBsd = 1
    side.bsd_hold_counter = 40
    side.lane_change_available = False
  if fault == 'geometry':
    side.lane_change_available = side.lane_change_available_geom = False
  if fault in ('torque_required', 'torque_confirmed'):
    h.laneChangeNeedTorque = 1
  if fault in ('torque_confirmed', 'opposite_torque'):
    cs.steeringPressed = True
    cs.steeringTorque = (1 if direction == 1 else -1) * (100 if fault == 'torque_confirmed' else -100)
  if fault == 'slow':
    cs.vEgo = 20 / 3.6
  if fault == 'stale':
    journal['time'] = 9.
  if fault == 'no_permission':
    journal.pop('bluetooth_lane_request')
  if fault == 'wrong_direction':
    journal['direction'] = 3 - direction
  if fault == 'driver_invalid':
    cs.turnSignalDriverValid = False
  for i in range(4):
    cs.leftBlinker = i > 0 and fault != 'no_lamp' and (direction == 1 or fault == 'hazard')
    cs.rightBlinker = i > 0 and fault != 'no_lamp' and (direction == 2 or fault == 'hazard')
    h.update(cs, s['model'], fault != 'inactive', .1, s['nav'], NS(), indicator_valid=True)
  expected = log.Desire.laneChangeLeft if direction == 1 else log.Desire.laneChangeRight
  assert (h.desire == expected) == (fault in (None, 'torque_confirmed'))
  assert h.boundary_indicator.blocked == 3
  journal.pop('bluetooth_lane_request', None)
  h._update_params_periodic()
  assert not h._update_driver_blinker(cs)[2]  # residual flashes cannot start another move
