from types import SimpleNamespace

import pytest

from opendbc.car import Bus, structs
from opendbc.can import CANPacker
from opendbc.car.hyundai.carstate import CANFD_NAVI_TBT_DBC, CANFD_NAVI_TBT_MSG
from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.carrot.tests.test_vehicle_navi_curve_junction import _make_hyundai_state, _segment_values, _step
from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _serv


@pytest.fixture(params=[CAR.HYUNDAI_IONIQ_5_PE, CAR.HYUNDAI_IONIQ_5_N, CAR.KIA_EV6_PE, CAR.KIA_EV4, CAR.KIA_PV5])
def navi(monkeypatch, request):
  cs, parsers, packer = _make_hyundai_state(monkeypatch, request.param)
  wrapped = request.param in (CAR.KIA_EV4, CAR.KIA_PV5)
  names = ('CANFD_NAVI_SEGMENT_099', 'CANFD_NAVI_STUB_09A', 'CANFD_NAVI_POSITION_363', 'CANFD_HDA_INFO_364') if wrapped else (
    'NEW_MSG_4B9', 'NEW_MSG_4BF', 'NEW_MSG_4B4', 'HDA_INFO_4A3')
  def frame(kind, **values):
    return Bus.pt, packer.make_can_msg(names[kind], parsers[Bus.pt].bus, values)
  def tick(t, *frames):
    return _step(cs, parsers, t, frames, v_ego=0)
  def stub(offset=54, angle=-84.375, **extra):
    values = {'STUB_OFFSET': offset, 'STUB_PATH_INDEX': 8, 'STUB_BRANCH_TYPE': 0xA9,
                  'STUB_SUB_PATH_FLAGS': 0, 'STUB_ROAD_ATTR': 0xAD, 'STUB_TURN_ANGLE': angle}
    values.update(extra)
    return frame(1, **values)
  def heartbeat(link=0):
    return frame(2, POS_OFFSET=0, POS_RANGE_AVG_SPEED=0), frame(3, LinkClass=link)
  def route(value=1, path=8):
    return frame(0, **_segment_values(value, path))
  def settled(t, *frames, link=0):
    tick(t, *frames)
    return tick(t + 1.01, *heartbeat(link))
  tick(1., route(), *heartbeat())
  return SimpleNamespace(cs=cs, parsers=parsers, frame=frame, tick=tick, settled=settled, stub=stub, heartbeat=heartbeat, route=route)


def test_selected_route_reaches_atc_contract_and_counts_down(navi):
  n = navi
  ret = n.settled(1.01, n.stub())  # Recorded owner payload: 54m, -84.375deg, rattr=0xAD.
  assert (ret.vehicleNaviTurnSource, ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance) == (2, 1, 54)
  n.cs.totalDistance = 20
  # Repeated receipt of the same horizon offset cannot move the target.
  ret = n.tick(2.03)
  assert ret.vehicleNaviTurnDistance == 34
  ret = n.tick(2.04, n.stub(offset=34))
  assert ret.vehicleNaviTurnDistance == 34
  assert len(n.cs.navi_turn.points) == 1
  serialized = structs.CarState(vehicleNaviTurnSource=ret.vehicleNaviTurnSource,
                                vehicleNaviTurnInfo=ret.vehicleNaviTurnInfo, vehicleNaviTurnDistance=ret.vehicleNaviTurnDistance)
  with structs.CarState.from_bytes(serialized.to_bytes()) as reader:
    assert reader.vehicleNaviTurnSource == 2 and reader.vehicleNaviTurnInfo == 1


@pytest.mark.parametrize('extra', [{'STUB_ROAD_ATTR': 0xA6}, {'STUB_PATH_INDEX': 9},
                                 {'STUB_PATH_INDEX': 0}, {'STUB_SUB_PATH_FLAGS': 1}, {'STUB_BRANCH_TYPE': 0x49},
                                 {'STUB_OFFSET': 8191}, {'STUB_TURN_ANGLE': 28.125}, {'STUB_TURN_ANGLE': -180}])
def test_unselected_or_ambiguous_geometry_cannot_request_turn(navi, extra):
  assert navi.settled(1.01, navi.stub(**extra)).vehicleNaviTurnInfo == -1


@pytest.mark.parametrize('state,path', [(0, 8), (2, 0), (3, 63), (1, 9), (1, 0), (1, 63)])
def test_cancel_recalculate_invalid_and_path_change_drop_old_turn(navi, state, path):
  n = navi
  assert n.settled(1.01, n.stub()).vehicleNaviTurnInfo == 1
  assert n.tick(2.03, n.route(state, path)).vehicleNaviTurnInfo == -1
  # New route announcement does not resurrect old cached geometry.
  assert n.tick(2.04, n.route()).vehicleNaviTurnInfo == -1
  assert n.settled(2.05, n.stub(angle=87.1875)).vehicleNaviTurnInfo == 2


def test_recalculation_in_same_batch_cannot_be_hidden_by_last_segment(navi):
  n = navi
  n.tick(1.01, n.stub())
  ret = n.tick(1.02, n.route(2, 0), n.route(), n.stub())
  assert ret.vehicleNaviTurnInfo == -1
  assert n.settled(1.03, n.stub(angle=87.1875)).vehicleNaviTurnInfo == 2


def test_padding_does_not_renew_route_and_horizon_is_not_a_heartbeat(navi):
  n = navi
  padding = n.frame(0, **{f'BYTE_{i + 1}': 255 for i in range(8)})
  n.tick(1.01, n.stub())
  assert n.tick(2.02, padding, *n.heartbeat()).vehicleNaviTurnInfo == 1
  assert n.tick(602., padding, *n.heartbeat()).vehicleNaviTurnInfo == -1


@pytest.mark.parametrize('loss', ['position', 'hda', 'position_invalid', 'rollback', 'clock'])
def test_lost_liveness_or_odometry_clears_candidates(navi, loss):
  n = navi
  n.tick(1.01, n.stub())
  if loss == 'position':
    ret = n.tick(2.1, n.heartbeat()[1])
  elif loss == 'hda':
    ret = n.tick(3.1, n.heartbeat()[0])
  elif loss == 'position_invalid':
    ret = n.tick(1.02, n.frame(2, POS_OFFSET=8191))
  elif loss == 'rollback':
    n.cs.totalDistance = -1
    ret = n.tick(1.02)
  else:
    ret = n.tick(0.5)
  assert ret.vehicleNaviTurnInfo == -1
  assert n.tick(4., *n.heartbeat()).vehicleNaviTurnInfo == -1


@pytest.mark.parametrize('link', [1, 2, 3, 4, 6, 7])
def test_non_city_road_does_not_turn(navi, link):
  assert navi.settled(1.01, navi.stub(), *navi.heartbeat(link), link=link).vehicleNaviTurnInfo == -1


def test_bounded_passage_hold_and_close_conflicting_points(navi):
  n = navi
  n.tick(1.01, n.stub())
  n.cs.totalDistance = 64
  n.tick(1.02)
  assert n.tick(2.02, *n.heartbeat()).vehicleNaviTurnDistance == -10
  assert n.tick(9.03, *n.heartbeat()).vehicleNaviTurnInfo == -1
  n.tick(9.04, n.stub(100), n.stub(105, angle=90))
  assert n.tick(10.06, *n.heartbeat()).vehicleNaviTurnInfo == -1


def test_approach_can_wait_at_red_light_without_renewing_passage_hold(navi):
  n = navi
  n.tick(1.01, n.stub(10))
  assert n.tick(30., *n.heartbeat()).vehicleNaviTurnInfo == 1
  n.cs.totalDistance = 46
  assert n.tick(30.01).vehicleNaviTurnInfo == -1


@pytest.mark.parametrize('kind', [0, 1, 2, 3])
def test_wrong_length_does_not_enter_navigation_batch(navi, kind):
  n = navi
  frame = [n.route(), n.stub(), *n.heartbeat()][kind]
  address, data, bus = frame[1]
  n.tick(1.01, (Bus.pt, (address, data + b'\0', bus)))
  assert not any(n.parsers[Bus.pt].vl_all[address].values())


def test_compound_turns_are_not_guessed_as_independent_instructions(navi):
  n = navi
  assert n.tick(1.01, n.stub(129, -84.375)).vehicleNaviTurnInfo == -1
  n.tick(1.51, n.stub(169, -102.65625))
  ret = n.tick(2.03, *n.heartbeat())
  assert ret.vehicleNaviTurnInfo == -1


def test_small_negative_filtered_speed_at_stop_is_not_a_route_reset(navi):
  n = navi
  n.settled(1.01, n.stub())
  n.cs.totalDistance = -0.01
  ret = n.tick(2.03)
  assert ret.vehicleNaviTurnInfo == 1 and ret.vehicleNaviTurnDistance == 54


def test_overflow_cannot_hide_route_reset_and_retain_an_old_turn(navi):
  n = navi
  n.settled(1.01, n.stub())
  ret = n.tick(2.03, n.route(2, 0), *([n.route()] * 500))
  assert ret.vehicleNaviTurnInfo == -1
  assert n.settled(2.04, n.stub()).vehicleNaviTurnInfo == -1


def test_geometry_is_not_an_explicit_tbt_for_section_decisions(navi, monkeypatch):
  n = navi
  seen = []
  original = n.cs._vehicle_navi_section_route_exits_early
  def observe(ret):
    seen.append(ret.vehicleNaviTurnInfo)
    return original(ret)
  monkeypatch.setattr(n.cs, '_vehicle_navi_section_route_exits_early', observe)
  assert n.settled(1.01, n.stub()).vehicleNaviTurnInfo == 1
  assert seen and set(seen) == {-1}


def test_explicit_tbt_including_cancel_prevents_horizon_fallback(navi):
  n = navi
  cp = n.parsers[Bus.pt]
  n.tick(1.01, n.stub())
  assert n.cs.navi_turn.update(cp, 0., hda_fresh=True, link_class=0, tbt_present=True) is None
  assert n.tick(1.02, n.stub()).vehicleNaviTurnInfo == -1
  assert n.tick(10., n.route(), *n.heartbeat()).vehicleNaviTurnInfo == -1
  assert n.tick(10.01, n.stub()).vehicleNaviTurnInfo == -1


@pytest.mark.parametrize('icon,turn', [(0x46, 1), (0x08, -1), (0xFF, -1)])
def test_real_explicit_tbt_parser_owns_overlapping_geometry(navi, icon, turn):
  n = navi
  n.settled(1.01, n.stub(angle=90))
  bus = Bus.navi if Bus.navi in n.parsers else Bus.pt
  packet = CANPacker(CANFD_NAVI_TBT_DBC).make_can_msg(CANFD_NAVI_TBT_MSG, n.parsers[bus].bus,
    {'TBT_DISPLAY_TYPE': icon, 'TBT_DISTANCE_TURN_POINT': 100})
  ret = n.tick(2.03, (bus, packet))
  assert ret.vehicleNaviTurnSource == 1 and ret.vehicleNaviTurnInfo == turn
  assert n.tick(6., n.route(), *n.heartbeat()).vehicleNaviTurnInfo == -1
  assert n.settled(6.01, n.stub(angle=90)).vehicleNaviTurnInfo == -1


@pytest.mark.parametrize('owner', ['off', 'carrot7713', 'carrot7714', 'waze', 'mapbox', 'destination', 'none'])
def test_external_navigation_and_setting_own_atc(owner):
  serv = _serv(1)
  serv.lang, serv.szTBTMainText, serv.xTurnInfo, serv.nGoPosDist = 'ko', '', -1, 0
  serv.vehicleNaviRouteDrive = owner != 'off'
  serv.external_navigation_active = owner in ('carrot7713', 'carrot7714', 'waze')
  serv.xTurnInfo = 4 if owner == 'mapbox' else -1
  serv.nGoPosDist = 1000 if owner == 'destination' else 0
  cs = SimpleNamespace(vehicleNaviTurnInfo=1, vehicleNaviTurnDistance=-10., vehicleNaviTurnSource=2)
  serv._apply_vehicle_navi_tbt(cs)
  assert bool(getattr(serv, 'vehicle_navi_tbt_active', False)) == (owner == 'none')
  assert getattr(serv, 'vehicle_navi_tbt_hold', None) is None
  if owner == 'none':
    assert (serv.xTurnInfo, serv.xDistToTurn) == (1, -10)
    serv.xTurnInfo = -1  # Per-cycle reset by update_nav_instruction.
    cs.vehicleNaviTurnInfo = -1
    serv._apply_vehicle_navi_tbt(cs)
    assert not serv.vehicle_navi_tbt_active
