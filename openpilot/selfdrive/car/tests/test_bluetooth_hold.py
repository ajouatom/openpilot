"""A remote tap completes three real flashes and follows only its own lane change."""
# ruff: noqa: F811 -- imported pytest fixtures use the same injected names.
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car.tests.test_hyundai_kick import output, source_output, submitted  # noqa: F401

# joongyu01/carrot-wip-dev: carrot-wip's KickOutput lease is inert here (HyundaiSafetyFlags.CANFD_BLINKER_KICK = 0,
# see values.py), so a Bluetooth tap never reaches it; same skip as test_hyundai_kick.py.
pytestmark = pytest.mark.skip(reason='KickOutput is inert on joongyu01/carrot-wip-dev (CANFD_BLINKER_KICK = 0)')


def start(gate, record, cs, side=1, now=10., model=None):
  cs.blinkerLamp = 0
  record.update(stamp=now, ok=True, hold=None, devices=['remote'], events=[
    {'id':'tap', 'time':now, 'direction':'left' if side == 1 else 'right', 'device':'remote'}])
  assert gate.request(cs, now, True, True, model=model, lateral_active=True) == side + 2
  gate.feedback(cs, now, submitted(side + 2))
  record['events'] = []


@pytest.mark.parametrize('side', [1, 2])
def test_remote_tap_waits_for_three_complete_lamp_pulses(source_output, side):
  gate, _, record, _, cs = source_output
  start(gate, record, cs, side)
  for offset, lamp in ((.1,side),(.5,0),(.9,side),(1.3,0),(1.7,side),(2.1,0)):
    cs.blinkerLamp = lamp
    record['stamp'] = 10.+offset
    actual = gate.request(cs, 10.+offset, True, True)
    assert actual == (0 if offset == 2.1 else side + 2)
    if offset >= 1.3:
      assert not gate.bluetooth_lane_live(10.+offset)


def lane(phase='off', direction='none'):
  return NS(meta=NS(laneChangeState=phase, laneChangeDirection=direction, indicatorIsolationMask=3))


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('dark_start', [False, True])
def test_owned_lane_keeps_lamp_through_starting_and_finishing(source_output, side, dark_start):
  gate, _, record, _, cs = source_output
  model = lane()
  start(gate, record, cs, side, model=model)
  cs.leftBlinker, cs.rightBlinker = side == 1, side == 2
  for step in range(1, 130):
    now = 10.+step*.05
    cs.blinkerLamp = side if step % 16 < 8 else 0
    if step >= (11 if dark_start else 4):
      model = lane('laneChangeStarting' if step < 100 else 'laneChangeFinishing', 'left' if side == 1 else 'right')
    record['stamp'] = now
    assert gate.request(cs, now, True, True, model=model, lateral_active=True) == side + 2
  assert gate.bluetooth_tap.flashes >= 3
  assert gate.bluetooth_lane_live(now)
  record['stamp'] = now+.05
  assert gate.request(cs, now+.05, True, True, model=lane(), lateral_active=True) == 0
  assert not gate.bluetooth_lane_live(now+.05)
  # Re-observing another maneuver never revives this consumed button request.
  record['stamp'] = now+.1
  assert gate.request(cs, now+.1, True, True, model=model, lateral_active=True) == 0


def test_early_completion_keeps_three_flashes_but_revokes_lane_permission(source_output):
  gate, _, record, _, cs = source_output
  model = lane()
  start(gate, record, cs, model=model)
  cs.leftBlinker = True
  for offset, phase, lamp in ((.1,'laneChangeStarting',1),(.5,'laneChangeFinishing',0),(.9,'off',1),
                              (1.3,'off',0),(1.7,'off',1),(2.1,'off',0)):
    record['stamp'] = 10.+offset
    cs.blinkerLamp = lamp
    actual = gate.request(cs, 10.+offset, True, True, model=lane(phase,'left'), lateral_active=True)
    assert actual == (0 if offset == 2.1 else 3)
    if offset >= .9:
      assert not gate.bluetooth_lane_live(10.+offset)


@pytest.mark.parametrize('fault', ['disconnect', 'stale', 'invalid', 'lever', 'hazard', 'opposite_lamp',
                                  'inactive', 'opposite_torque', 'cancel', 'other_direction', 'missing_model', 'off'])
def test_active_lane_can_be_interrupted_before_third_flash(source_output, fault):
  gate, values, record, _, cs = source_output
  start(gate, record, cs, model=lane())
  cs.leftBlinker, cs.blinkerLamp = True, 1
  record['stamp'] = 10.1
  model = lane('laneChangeStarting', 'left')
  assert gate.request(cs, 10.1, True, True, model=model, lateral_active=True) == 3
  record['stamp'] = 10.2
  if fault == 'disconnect':
    record['devices'] = []
  if fault == 'stale':
    record['stamp'] = 9.
  if fault == 'invalid':
    cs.canValid = False
  if fault == 'lever':
    cs.blinkerLever = 1
  if fault == 'hazard':
    cs.rightBlinker = True
  if fault == 'opposite_lamp':
    cs.leftBlinker, cs.rightBlinker, cs.blinkerLamp = False, True, 2
  if fault == 'opposite_torque':
    cs.steeringPressed, cs.steeringTorque = True, -100.
  if fault == 'cancel':
    cs.cruiseCancelState = True
  if fault == 'other_direction':
    model = lane('laneChangeStarting', 'right')
  if fault == 'missing_model':
    model = None
  if fault == 'off':
    values['CanfdBlinkerKick'] = False
  assert gate.request(cs, 10.2, True, True, model=model, lateral_active=fault != 'inactive') == 0


@pytest.mark.parametrize('scenario', ['already_changing', 'late_change', 'never_lit', 'stuck_lamp', 'stuck_model', 'ack_recovery'])
def test_hold_and_admission_have_independent_finite_deadlines(source_output, scenario):
  gate, _, record, _, cs = source_output
  model = lane('laneChangeStarting', 'left') if scenario == 'already_changing' else lane()
  start(gate, record, cs, model=model)
  ended = None
  for step in range(1, 321):
    offset, now = step*.05, 10.+step*.05
    cs.blinkerLamp = 0 if scenario == 'never_lit' else 1 if scenario == 'stuck_lamp' else int(step % 16 < 8)
    cs.leftBlinker = scenario != 'never_lit'
    if scenario == 'stuck_model' or scenario == 'late_change' and offset >= 1.2:
      model = lane('laneChangeStarting', 'left')
    record['stamp'] = now
    active = gate.request(cs, now, True, True, model=model, lateral_active=True)
    if not active:
      ended = offset
      break
    if scenario == 'ack_recovery':
      gate.feedback(cs, now, submitted(3) if step % 10 == 0 else [])
    if scenario == 'late_change' and offset >= 1.2:
      assert not gate.bluetooth_lane_live(now)
  assert ended is not None
  if scenario == 'stuck_model':
    assert ended == 15.
  elif scenario in ('never_lit','stuck_lamp'):
    assert ended == 4.
  else:
    assert 1.6 < ended < 3.
