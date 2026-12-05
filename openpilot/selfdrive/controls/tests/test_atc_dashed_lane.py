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
  helper._update_params_periodic = lambda: None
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
      helper.update(cs, md, state.lateral, probability, nav, radar, atc_valid=state.valid)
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


def test_right_pre_lane_move_waits_for_fresh_admission_and_confirmed_crossing(drive):
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviControlledAccessRoad = True
  drive.cs.rightLaneLine = 15
  drive.nav.atcType = 'fork right prepare'
  drive.nav.xDistToTurn = 1500
  drive.valid = False
  assert drive.step(20) == LCS.preLaneChange
  drive.valid = True
  assert drive.step(2) == LCS.preLaneChange
  assert drive.step(8) == LCS.laneChangeStarting

  for _ in range(50):
    if drive.step(probability=0.0) == LCS.preLaneChange:
      break
  assert drive.h.next_lane_change
  assert not drive.h.atc_repeat_crossed
  assert drive.step(20) == LCS.preLaneChange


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


def test_three_atc_lanes_each_require_crossing_finish_and_new_admission(drive):
  drive.cs.rightLaneLine = 15
  assert drive.step(10) == LCS.laneChangeStarting
  for _ in range(2):
    drive.md.laneLines[2].y[0] = 0.3
    drive.step()
    drive.md.laneLines[2].y[0] = 2.1
    drive.step()
    drive.md.laneLines[2].y[0] = 1.8
    drive.cs.rightLaneLine = 10
    for _ in range(50):
      if drive.step(probability=0.) == LCS.preLaneChange:
        break
    assert drive.h.lane_change_state == LCS.preLaneChange
    assert drive.h.next_lane_change and drive.h.atc_repeat_crossed
    drive.cs.tbtRightRearBlocked = True
    assert drive.step(10) == LCS.preLaneChange
    drive.cs.tbtRightRearBlocked = False
    assert drive.step(2) == LCS.preLaneChange
    assert drive.step(8) == LCS.laneChangeStarting
    assert not drive.cs.steeringPressed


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
