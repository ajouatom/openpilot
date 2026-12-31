from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

LCS = log.LaneChangeState


@pytest.fixture
def drive(monkeypatch):
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.Params', lambda: NS())
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.CommandReader', lambda *a, **kw: NS(read=lambda **kw: None))
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.read_json', lambda *a: {})
  helper = DesireHelper()
  helper._update_params_periodic = lambda indicator_settings=None: None
  helper._check_desire_state = lambda *args: None
  cs = car.CarState.new_message(
    canValid=True, gearShifter='drive', vEgo=20.0, tbtRearInputsAvailable=True, tbtRightRearBlocked=False, leftLaneLine=11, rightLaneLine=21
  )
  md = log.ModelDataV2.new_message()
  md.laneLines = [{'x': list(range(33)), 'y': [y] * 33} for y in (-5.4, -1.8, 1.8, 5.4)]
  md.roadEdges = [{'x': list(range(33)), 'y': [y] * 33} for y in (-8.0, 8.0)]
  md.laneLineProbs = [1.0] * 4
  md.meta.desireState = [0.0] * 8
  radar = log.RadarState.new_message()
  nav = NS(atcType='', carrotCmdIndex=0, carrotCmd='', carrotArg='')
  state = NS(h=helper, cs=cs, md=md, radar=radar, nav=nav, now=10.0, valid=True, lateral=True, stale_line=False)

  def step(n=1, probability=0.5):
    for _ in range(n):
      state.now += 0.05
      cs.laneLineInfoMonoTime = int((state.now - (1.0 if state.stale_line else 0.01)) * 1e9)
      helper.update(cs, md, state.lateral, probability, nav, radar, atc_valid=state.valid, indicator_valid=state.valid)
    return helper.lane_change_state

  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: state.now)
  state.step = step
  step(30)  # Existing adjacent lane: do not arm the last-lane geometry shortcut.
  nav.atcType = 'fork right'
  step(3)
  assert helper.lane_change_state == LCS.preLaneChange
  assert not helper.auto_lane_change_enable
  yield state


@pytest.mark.parametrize('line', [10, 15, 30, 35])
def test_yellow_dashed_to_permitted_dashed_starts_without_torque(drive, line):
  drive.cs.rightLaneLine = 25
  assert drive.step(10) == LCS.preLaneChange
  drive.cs.rightLaneLine = line
  assert drive.step(2) == LCS.preLaneChange
  assert drive.step(8) == LCS.laneChangeStarting
  assert not drive.cs.steeringPressed


@pytest.mark.parametrize('previous_line', [21, 25])
@pytest.mark.parametrize('line', [10, 15])
@pytest.mark.parametrize('block', ['object', 'bsd', 'rear', 'narrow', 'stale_line', 'inputs', 'radar_fault'])
def test_dashed_waits_for_safety_then_rechecks_without_another_line_edge(drive, block, previous_line, line):
  drive.cs.rightLaneLine = previous_line
  drive.step(2)
  if block == 'object':
    drive.radar.leadsRight = [{'status': True, 'dRel': 3.0, 'vRel': -1.0, 'vLead': 19.0, 'dPath': 2.0, 'radarTrackId': 1}]
  elif block == 'bsd':
    drive.cs.rightBlindspot = True
  elif block == 'rear':
    drive.cs.tbtRightRearBlocked = True
  elif block == 'narrow':
    drive.md.laneLines[3].y = [2.8] * 33
    drive.md.roadEdges[1].y = [2.8] * 33
  elif block == 'stale_line':
    drive.stale_line = True
  elif block == 'inputs':
    drive.valid = False
  else:
    drive.radar.radarErrors.radarFault = True
  drive.step(40)
  drive.cs.rightLaneLine = line
  assert drive.step(40) == LCS.preLaneChange
  drive.radar.leadsRight = []
  drive.radar.radarErrors.radarFault = False
  drive.cs.rightBlindspot = drive.cs.tbtRightRearBlocked = False
  drive.md.laneLines[3].y = [5.4] * 33
  drive.md.roadEdges[1].y = [8.0] * 33
  drive.stale_line, drive.valid = False, True
  drive.step(60)
  assert drive.h.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize('raw', [0, 5, 11, 14, 20, 21, 25, 31, 45, -1])
def test_retry_does_not_treat_solid_yellow_or_unknown_as_permitted_dashed(drive, raw):
  drive.cs.rightLaneLine = 25
  drive.step(3)
  drive.cs.rightLaneLine = raw
  assert drive.step(20) == LCS.preLaneChange


@pytest.mark.parametrize('crossed', [True, False])
@pytest.mark.parametrize('next_line', [10, 15, 30, 35])
def test_second_atc_lane_rechecks_conditions_without_torque(drive, crossed, next_line):
  drive.cs.rightLaneLine = 15
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -500.0
  assert drive.step(3) == LCS.laneChangeStarting
  drive.cs.steeringPressed, drive.cs.steeringTorque = False, 0.0
  drive.cs.rightLaneLine = next_line
  if crossed:
    drive.md.laneLines[2].y[0] = 0.3
    drive.step()
    drive.md.laneLines[2].y[0] = 2.1
    drive.step()
    assert drive.h.crossing.since >= 0.
    drive.md.laneLines[2].y[0] = 1.8
  for _ in range(50):
    if drive.step(probability=0.0) == LCS.preLaneChange:
      break
  assert drive.h.next_lane_change
  assert drive.h.atc_dashed_count == 0
  assert drive.step(2) == LCS.preLaneChange
  assert drive.step(8) == (LCS.laneChangeStarting if crossed else LCS.preLaneChange)


def _finish_right_atc(drive, crossed=True):
  assert drive.h.lane_change_state == LCS.laneChangeStarting
  if crossed:
    drive.md.laneLines[2].y[0] = 0.3
    drive.step()
    drive.md.laneLines[2].y[0] = 2.1
    drive.step()
    drive.md.laneLines[2].y[0] = 1.8
  for _ in range(50):
    if drive.step(probability=0.) == LCS.preLaneChange:
      break
  assert drive.h.lane_change_state == LCS.preLaneChange
  assert drive.h.next_lane_change and drive.h.atc_repeat_crossed == crossed
  assert not drive.h.atc_lane_change


def test_three_atc_lanes_each_require_crossing_finish_and_new_admission(drive):
  drive.cs.rightLaneLine = 15
  assert drive.step(25) == LCS.laneChangeStarting
  assert drive.h.atc_lane_change
  for _ in range(2):
    drive.cs.rightLaneLine = 10
    _finish_right_atc(drive)
    drive.cs.tbtRightRearBlocked = True
    assert drive.step(10) == LCS.preLaneChange
    drive.cs.tbtRightRearBlocked = False
    assert drive.step(2) == LCS.preLaneChange
    assert drive.step(8) == LCS.laneChangeStarting
    assert not drive.cs.steeringPressed
    assert drive.h.atc_lane_change


@pytest.mark.parametrize(
  'block',
  [
    'torque_setting',
    'disabled_setting',
    'left',
    'prepare',
    'cancel',
    'can',
    'rear_missing',
    'fault',
    'trailer',
    'speed',
    'gear',
    'inactive',
    'opposite_torque',
  ],
)
@pytest.mark.parametrize('line', [10, 15])
def test_retry_keeps_configuration_driver_and_vehicle_guards(drive, block, line):
  drive.cs.rightLaneLine = 25
  drive.step(3)
  if block == 'torque_setting':
    drive.h.laneChangeNeedTorque = 1
  elif block == 'disabled_setting':
    drive.h.laneChangeNeedTorque = -1
  elif block == 'left':
    drive.nav.atcType = 'fork left'
  elif block == 'prepare':
    drive.nav.atcType = 'fork right prepare'
  elif block == 'cancel':
    drive.cs.cruiseCancelState = True
  elif block == 'can':
    drive.cs.canValid = False
  elif block == 'rear_missing':
    drive.cs.tbtRearInputsAvailable = False
  elif block == 'fault':
    drive.cs.steerFaultTemporary = True
  elif block == 'trailer':
    drive.cs.trailerConnected = True
  elif block == 'speed':
    drive.cs.vEgo = 5.0
  elif block == 'gear':
    drive.cs.gearShifter = 'park'
  elif block == 'inactive':
    drive.lateral = False
  else:
    drive.cs.steeringPressed, drive.cs.steeringTorque = True, 500.0
  drive.cs.rightLaneLine = line
  for _ in range(20):
    assert drive.step() != LCS.laneChangeStarting


def test_confirmation_resets_on_jitter_and_honors_start_delay(drive):
  drive.cs.rightLaneLine = 25
  drive.step(3)
  drive.cs.rightLaneLine = 15
  drive.step(2)
  drive.valid = False
  drive.step()
  drive.valid = True
  assert drive.step(2) == LCS.preLaneChange
  drive.h.lane_change_delay = 0.5
  assert drive.step(5) == LCS.preLaneChange
  assert drive.step(10) == LCS.laneChangeStarting


def test_confirmation_restarts_after_model_gap(drive):
  drive.cs.rightLaneLine = 15
  assert drive.step(3) == LCS.preLaneChange
  drive.now += 1.0
  assert drive.step(3) == LCS.preLaneChange
  assert drive.step(5) == LCS.laneChangeStarting


# Recorded Manjong junction geometry, expressed relative to the route turn.
MANJONG = [(2, 0, -681, 154.0), (1, 2, -395, 0.0), (2, 0, -245, 129.0), (1, 2, -4, 0.0)]


def _exit_points(cs, layout, xd, drop=()):
  cs.vehicleNaviExitPoints = [{"source": s, "side": side, "distance": xd + rel, "length": length}
                              for i, (s, side, rel, length) in enumerate(layout) if i not in drop]


def _fork(drive, xd, lane, count, right_line):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  cs.vehicleNaviControlledAccessRoad = True
  nav.atcType, nav.xDistToTurn = 'fork right prepare', xd
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount, cs.rightLaneLine = lane, count, right_line
  return h, cs, nav


@pytest.mark.parametrize("xd,expected", [
  (660, True), (528, True), (450, True),   # inside the earlier exit lane zone (ATC started at 528 m on 12/5)
  (340, False), (232, False),              # past its branch: the route exit lane is open from its taper start
])
def test_ev4_earlier_exit_uses_stub_branch_position(drive, xd, expected):
  h, cs, nav = _fork(drive, xd, 2, 3, 25)
  _exit_points(cs, MANJONG, xd)
  # The stock junction pointer had already moved on to the route exit (280 m) at 528 m, releasing the old guard.
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance = 1, 2, 280.0
  assert h._earlier_exit(cs, nav) == expected


def test_ev4_earlier_exit_only_blocks_moves_into_the_exit_lane(drive):
  h, cs, nav = _fork(drive, 528, 1, 3, 10)   # lane 1 -> 2 is a through-lane move
  _exit_points(cs, MANJONG, 528)
  assert not h._earlier_exit(cs, nav)
  cs.vehicleNaviCurrentLane = cs.vehicleNaviLaneCount = 0   # unknown lanes stay conservative
  assert h._earlier_exit(cs, nav)


def test_ev4_earlier_exit_survives_missing_route_stub_and_falls_back_to_tapers(drive):
  h, cs, nav = _fork(drive, 528, 2, 3, 25)
  _exit_points(cs, MANJONG, 528, drop=(3,))      # route stub missing: taper cross-check
  assert h._earlier_exit(cs, nav)
  _exit_points(cs, MANJONG, 600, drop=(1, 3))    # no stubs at all: taper order
  nav.xDistToTurn = 600
  assert h._earlier_exit(cs, nav)
  _exit_points(cs, MANJONG, 232, drop=(1, 3))
  nav.xDistToTurn = 232
  assert not h._earlier_exit(cs, nav)


@pytest.mark.parametrize("offset", [-100, 0, 100])
def test_ev4_single_exit_long_decel_lane_is_never_blocked(drive, offset):
  # The legacy pointer heuristic blocked a route exit whose taper starts >100 m before TBT until ~100 m.
  layout = [(2, 0, -700, 600.0), (1, 2, -10, 0.0)]
  for xd in (690, 500, 300, 150):
    h, cs, nav = _fork(drive, xd + offset, 2, 3, 15)
    _exit_points(cs, layout, xd)
    cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance = 1, 2, 0.0
    assert not h._earlier_exit(cs, nav)


def test_ev4_opposite_side_earlier_exit_does_not_block(drive):
  layout = [(2, 0, -650, 150.0), (1, 1, -400, 0.0), (2, 0, -230, 120.0), (1, 2, 0, 0.0)]
  h, cs, nav = _fork(drive, 500, 2, 3, 25)
  _exit_points(cs, layout, 500)
  assert not h._earlier_exit(cs, nav)


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_atc_confirms_dashes_without_an_extra_solid_hold(drive, mode):
  drive.h.laneLineCheck = mode
  drive.cs.rightLaneLine = 11
  drive.stale_line = True
  assert drive.step(40) == LCS.preLaneChange
  drive.stale_line = False
  for _ in range(5):  # one-frame dashed flicker inside a solid line
    drive.cs.rightLaneLine = 10
    drive.step()
    drive.cs.rightLaneLine = 11
    assert drive.step(4) == LCS.preLaneChange
  drive.cs.rightLaneLine = 10
  assert drive.step(4) == LCS.preLaneChange
  assert drive.step() == LCS.laneChangeStarting
  assert not drive.cs.steeringPressed


def _open_right_lane(drive, mode, line):
  drive.h.laneLineCheck = mode
  drive.cs.rightLaneLine = 11
  drive.md.laneLineProbs[3] = 0.0
  drive.md.laneLines[3].y = drive.md.roadEdges[1].y = [2.8] * 33
  assert drive.step(30) == LCS.preLaneChange
  assert drive.h.auto_lane_change_enable
  drive.cs.rightLaneLine = line
  drive.md.laneLineProbs[3] = 1.0
  drive.md.laneLines[3].y = [5.4] * 33
  drive.md.roadEdges[1].y = [8.0] * 33


@pytest.mark.parametrize('repeat', [False, True])
@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('line', [11, 14, 2, 21])
def test_atc_new_lane_obeys_lane_line_check(drive, mode, line, repeat):
  if repeat:
    drive.cs.rightLaneLine = 10
    assert drive.step(10) == LCS.laneChangeStarting
    _finish_right_atc(drive)
  _open_right_lane(drive, mode, line)
  allowed = mode == 0 and line != 21
  assert drive.step(10) == (LCS.laneChangeStarting if allowed else LCS.preLaneChange)
  assert drive.h.right.lane_available_trigger
  assert not drive.cs.steeringPressed
  assert drive.h.atc_lane_change == allowed


def test_new_lane_repeat_needs_crossing(drive):
  _open_right_lane(drive, 0, 11)
  assert drive.step(10) == LCS.laneChangeStarting
  _finish_right_atc(drive, crossed=False)
  _open_right_lane(drive, 0, 11)
  assert drive.step(15) == LCS.preLaneChange
  assert drive.h.right.lane_available_trigger


def test_repeat_cannot_reuse_previous_opening(drive):
  _open_right_lane(drive, 0, 11)
  drive.md.roadEdges[1].y = [5.6] * 33
  assert drive.step(10) == LCS.laneChangeStarting
  _finish_right_atc(drive)
  assert drive.h.right.lane_appeared
  assert drive.step(20) == LCS.preLaneChange
  _open_right_lane(drive, 0, 11)
  assert drive.step(10) == LCS.laneChangeStarting


def test_repeat_opening_keeps_dashed_confirmation(drive):
  _open_right_lane(drive, 0, 11)
  assert drive.step(10) == LCS.laneChangeStarting
  _finish_right_atc(drive)
  _open_right_lane(drive, 1, 10)
  assert drive.step(6) == LCS.preLaneChange
  assert drive.step(6) == LCS.laneChangeStarting


@pytest.mark.parametrize('repeat', [False, True])
@pytest.mark.parametrize('block', ['stale_line', 'rear', 'bsd', 'radar', 'inputs', 'front_gap', 'earlier_exit', 'torque_setting'])
def test_atc_new_lane_still_requires_clear_inputs(drive, block, repeat):
  if repeat:
    drive.cs.rightLaneLine = 10
    assert drive.step(10) == LCS.laneChangeStarting
    _finish_right_atc(drive)
  _open_right_lane(drive, 0, 11)
  drive.stale_line = block == 'stale_line'
  drive.cs.tbtRightRearBlocked = block == 'rear'
  drive.cs.rightBlindspotOem = block == 'bsd'
  drive.radar.radarErrors.radarFault = block == 'radar'
  drive.valid = block != 'inputs'
  if block == 'front_gap':
    drive.radar.leadsRight = [{'status': True, 'dRel': 32.0, 'vRel': -10.0, 'vLead': 10.0}]
  elif block == 'earlier_exit':
    _, cs, nav = _fork(drive, 528, 2, 3, 11)
    nav.atcType = 'fork right'
    _exit_points(cs, MANJONG, 528)
  elif block == 'torque_setting':
    drive.h.laneChangeNeedTorque = 1
  assert drive.step(15) == LCS.preLaneChange


@pytest.mark.parametrize('mode', [1, 2])
def test_atc_solid_line_torque_override_requires_mode_two(drive, mode):
  _open_right_lane(drive, mode, 11)
  assert drive.step(10) == LCS.preLaneChange
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -1.0
  assert drive.step(2) == (LCS.laneChangeStarting if mode == 2 else LCS.preLaneChange)


def test_unverified_lamp_opposite_to_atc_needs_driver_torque(drive):
  # 3d1 2026-12-06 00:10:20: a left lamp nobody confirmed with the lever cancelled right ATC and changed left.
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 10
  assert drive.step(3) == LCS.preLaneChange  # Opposite lamp arrives during dashed confirmation.
  drive.cs.leftBlinker = True
  assert drive.step(40) == LCS.preLaneChange
  assert drive.h.atc_unverified_lamp != 0
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, 1.0
  assert drive.step(8) == LCS.laneChangeStarting


def test_oem_blindspot_vetoes_automatic_atc(drive):
  drive.cs.rightLaneLine = 15
  drive.cs.rightBlindspotOem = True
  assert drive.step(30) == LCS.preLaneChange
  drive.cs.rightBlindspotOem = False
  assert drive.step(10) == LCS.laneChangeStarting


@pytest.mark.parametrize('cancel_first', [False, True])
def test_driver_blinker_with_same_atc_route_keeps_manual_origin(drive, cancel_first):
  drive.cs.rightLaneLine = 10
  if cancel_first:
    assert drive.step(25) == LCS.laneChangeStarting
    assert drive.h.atc_lane_change
    drive.lateral = False
    drive.step()
    assert drive.h.lane_change_state == LCS.off
    assert not drive.h.atc_lane_change
    drive.lateral = True
  drive.cs.rightBlinker = True
  drive.cs.turnSignalDriverValid = True
  drive.cs.turnSignalDriverDirection = 2
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -500.0
  assert drive.step(10) == LCS.laneChangeStarting
  assert not drive.h.atc_lane_change
  drive.cs.rightBlinker = False
  drive.cs.turnSignalDriverDirection = 0
  drive.cs.steeringPressed, drive.cs.steeringTorque = False, 0.0
  drive.step(10)
  assert drive.h.lane_change_state == LCS.laneChangeStarting
  assert not drive.h.atc_lane_change


@pytest.mark.parametrize('block', ['none', 'bsd', 'front', 'rear', 'oem', 'stale'])
def test_pending_atc_turn_does_not_lock_into_lane_change(drive, block):
  drive.nav.atcType = 'turn right'
  drive.nav.xDistToTurn = 31
  drive.cs.vEgo = 16.8
  drive.md.roadEdges[1].y = [4.7] * 33
  drive.cs.rightLaneLine = 10
  assert drive.step(6) == LCS.preLaneChange
  assert drive.h.desire == log.Desire.none

  drive.md.roadEdges[1].y = [6.2] * 33
  drive.nav.xDistToTurn = 18
  if block == 'bsd':
    drive.cs.rightBlindspot = True
  elif block == 'front':
    drive.radar.leadsRight = [{'status': True, 'dRel': 3., 'vRel': -1.}]
  elif block == 'rear':
    drive.cs.tbtRightRearBlocked = True
  elif block == 'oem':
    drive.cs.rightBlindspotOem = True
  elif block == 'stale':
    drive.valid = False
  if block == 'none':
    assert drive.step() == LCS.off
    assert drive.h.desire == log.Desire.turnRight
  else:
    assert drive.step(4) == LCS.preLaneChange
    assert drive.h.desire == log.Desire.none


def test_atc_turn_does_not_redirect_executing_fork(drive):
  drive.cs.rightLaneLine = 10
  assert drive.step(8) == LCS.laneChangeStarting
  drive.nav.atcType = 'turn right'
  drive.nav.xDistToTurn = 20
  assert drive.step() == LCS.laneChangeStarting
  assert drive.h.desire == log.Desire.laneChangeRight



@pytest.mark.parametrize('manual', [False, True])
def test_atc_wait_distinguishes_neutral_kick_lamp_from_driver_tap(drive, manual):
  drive.h.kick_supported = True
  drive.cs.turnSignalDriverValid = True
  drive.cs.rightBlinker = True
  drive.cs.turnSignalDriverDirection = 2 if manual else 0
  drive.nav.atcType = 'turn right'
  drive.nav.xDistToTurn = 33
  drive.md.roadEdges[1].y = [4.7] * 33
  assert drive.step() == LCS.preLaneChange
  drive.cs.turnSignalDriverDirection = 0
  drive.cs.rightLaneLine = 10
  assert drive.step(5) == (LCS.laneChangeStarting if manual else LCS.preLaneChange)
