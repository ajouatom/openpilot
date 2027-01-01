import pytest

from opendbc.car import Bus, structs
from opendbc.car.hyundai.navi_carnival import ADDRESSES_5W
from opendbc.car.hyundai.tests.test_speed_camera import _make_real_canfd_navi
from opendbc.car.hyundai.values import CAR

LIVE = (0x4DF, "0000080000000000")
BUMP = (0x4B2, "0600000065000010")
CAM = (0x4B2, "71000000852e0110")
SHORT = (0x4AF, "ac130017a0080001")


@pytest.fixture
def ka4(monkeypatch):
  state, ps = _make_real_canfd_navi(monkeypatch, CAR.KIA_CARNIVAL_4TH_GEN)
  state.controls_ready_count = 122
  state.monitor_fingerprint(ps, True)
  pt = ps[Bus.pt]

  def receive(ms, *frames, bus=None):
    rx = [(a, bytes.fromhex(data), pt.bus if bus is None else bus) for a, data in frames]
    for parser in ps.values():
      parser.update([ms * 1_000_000, rx])
    ret = structs.CarState()
    state._update_vehicle_navi_events(pt, ret, False, ps[Bus.alt])
    return ret
  return state, pt, receive


@pytest.mark.parametrize("car", [CAR.KIA_EV4, CAR.KIA_PV5, CAR.HYUNDAI_IONIQ_5, CAR.GENESIS_GV80_PE])
def test_carnival_only(monkeypatch, car):
  state, ps = _make_real_canfd_navi(monkeypatch, car)
  assert state.carnival_navi is None
  assert not set(ADDRESSES_5W).intersection(ps[Bus.pt].addresses)


def test_optional_short_profile_without_event(ka4):
  state, pt, receive = ka4
  for a in ADDRESSES_5W:
    assert pt.message_states[a].ignore_alive and pt.message_states[a].enforce_size
  assert not receive(1000, LIVE, SHORT).vehicleNaviAvailable
  ret = receive(1040, SHORT)
  assert pt.vl[0x4AF]["OFFSET"] == 629 and pt.vl[0x4AF]["SPAN"] == 10
  assert ret.vehicleNaviAvailable and not state.vehicle_navi_preview
  assert not ret.vehicleNaviCurveSpeed and not ret.vehicleNaviCurveRouteActive and ret.vehicleNaviTurnInfo == -1
  assert not receive(2100).vehicleNaviAvailable
  assert not receive(2200, LIVE).vehicleNaviAvailable


@pytest.mark.parametrize("bad", [(0x4B2, "0600000065000010ff"), (0x4B2, "06000000650000"),
                                 (0x4B2, "0600000064000010"), (0x4B2, "0600000065000410"),
                                 (0x4B2, "0600000065000001"), (0x4B2, "06000000fdff0010"),
                                 (0x4B2, "0700000065000010"), (0x4AF, "ac130417a0080001"),
                                 (0x4AF, "ac130017a0080101"), (0x4AF, "ac130017a0080007")])
def test_status_alone_or_wrong_layout(ka4, bad):
  _, pt, receive = ka4
  assert not receive(1000, LIVE).vehicleNaviAvailable
  for ms in (1040, 1080):
    assert not receive(ms, bad).vehicleNaviAvailable
    assert not receive(ms + 10, BUMP, bus=pt.bus + 1).vehicleNaviAvailable


def test_duplicate_timing_and_stalled_sequence(ka4):
  state, _, receive = ka4
  assert not receive(1000, LIVE, BUMP, BUMP).vehicleNaviAvailable
  assert not receive(1040).vehicleNaviAvailable
  assert not receive(1300, BUMP).vehicleNaviAvailable
  assert receive(1340, BUMP).vehicleNaviAvailable
  state.totalDistance = 5
  receive(1380, BUMP)
  receive(2000, LIVE, BUMP)
  receive(2040, BUMP)
  assert state.vehicle_navi_preview == "5W BUMP? ~7m"
  assert len(state.carnival_navi.events) == 1
  assert not receive(62000, LIVE).vehicleNaviAvailable
  assert not state.vehicle_navi_preview


@pytest.mark.parametrize(("mode", "preview"), [(0, ""), (1, "5W BUMP? ~12m / CAM 30? ~1488m"), (2, "5W CAM 30? ~1488m"), (3, "")])
def test_advisory_only_and_route_gates(ka4, mode, preview):
  state, _, receive = ka4
  state.vehicleNaviCanControl = mode
  receive(1000, BUMP)
  receive(1020, LIVE)
  receive(1040, BUMP)
  receive(1080, BUMP)
  receive(1200, CAM, SHORT)
  ret = receive(1240, CAM, SHORT)
  assert ret.vehicleNaviAvailable and state.vehicle_navi_preview == preview
  assert not state.vehicleNaviEvents and not state.vehicleNaviAvailable
  assert not ret.vehicleNaviActive and not ret.vehicleNaviSpeed and not ret.vehicleNaviCurveSpeed
  assert not ret.speedBumpDistance and not ret.speedLimitDistance and not ret.speedLimit
  state.totalDistance = 13
  receive(1300)
  assert "BUMP" not in state.vehicle_navi_preview
  reset = (0x4B2, "0600000005000210")
  receive(1340, reset)
  receive(1380, reset)
  assert not state.vehicle_navi_preview


def test_status_drop_and_standard_takeover(ka4):
  state, _, receive = ka4
  receive(1000, LIVE, BUMP)
  assert receive(1040, BUMP).vehicleNaviAvailable
  assert not receive(1100, (0x4DF, "ff030c3f00000000")).vehicleNaviAvailable
  assert not state.vehicle_navi_preview
  receive(1200, LIVE, CAM)
  assert receive(1240, CAM).vehicleNaviAvailable
  ret = receive(1300, (0x4B8, "060000003d410804"), BUMP)
  assert ret.vehicleNaviActive and ret.speedBumpDistance == 317
  assert state.carnival_navi is None and not state.vehicle_navi_preview
  assert receive(1340, BUMP).speedBumpDistance == 317
