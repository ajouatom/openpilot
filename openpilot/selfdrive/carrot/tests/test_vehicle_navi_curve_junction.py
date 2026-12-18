from pathlib import Path
import re
import sys
import time
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[4]
CLUSTER_DIR = REPO_ROOT / "openpilot" / "selfdrive" / "carrot" / "cluster"
if str(CLUSTER_DIR) not in sys.path:
  sys.path.insert(0, str(CLUSTER_DIR))

from opendbc.car import Bus, structs
from opendbc.can.packer import CANPacker
from opendbc.car.hyundai import carstate as hyundai_carstate
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from openpilot.selfdrive.carrot.carrot_functions import CarrotPlanner
from openpilot.selfdrive.carrot.deceleration_source import (
  deceleration_source_presentation,
  format_vehicle_navi_junction,
)
from openpilot.selfdrive.carrot.realtime.compact_state import SERVICE_SCHEMAS
from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _car_state as _serv_cs
from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _serv as _make_serv
from openpilot.selfdrive.carrot.tests.test_cluster_scene import LIGHT_CLUSTER_THEME, _cluster_state
import cluster_renderer


class _FakeNaviParams:
  def __init__(self, can_control=1, school_zone=False, ramp_control=True, curve_factor=100, ctrl_end=3):
    self.can_control = can_control
    self.school_zone = school_zone
    self.ramp_control = ramp_control
    self.curve_factor = curve_factor
    self.ctrl_end = ctrl_end

  def get_int(self, key):
    return {
      "HyundaiCameraSCC": 0,
      "AutoEngage": 0,
      "VehicleSpeedCameraDistanceTime": 60,
      "VehicleNaviCanControl": int(self.can_control),
      "AutoNaviSpeedCtrlMode": 2,
      "AutoNaviSpeedSafetyFactor": 100,
      "AutoNaviSpeedBumpSpeed": 35,
      "AutoNaviSpeedBumpTime": 1,
      "AutoNaviSpeedBumpEndDistance": 200,
      "AutoNaviSpeedDecelRate": 120,
      "CruiseButtonLongDelay": 40,
      "VehicleNaviCurveSpeedFactor": self.curve_factor,
      "AutoCurveSpeedLowerLimit": 30,
      "VehicleNaviCurveCtrlEnd": self.ctrl_end,
    }.get(key, 0)

  def get_bool(self, key):
    if key == "VehicleNaviRampCurveControl":
      return self.ramp_control
    if key == "VehicleNaviSchoolZoneControl":
      return self.school_zone
    return key in ("ControlsReady", "RoundaboutLaneChangeHold", "TunnelLaneChangeHold")

  def put_bool(self, key, value):
    pass

  def get(self, key):
    return repr({k: [] for k in range(-4, 8)}) if key == "FingerPrints" else ""


def _make_hyundai_state(monkeypatch, fingerprint, *, ramp_control=True, can_control=1):
  fake_params = _FakeNaviParams(can_control=can_control, ramp_control=ramp_control)
  monkeypatch.setattr(hyundai_carstate, "Params", lambda: fake_params)
  CP = structs.CarParams()
  CP.carFingerprint = fingerprint
  CP.flags = int(HyundaiFlags.CANFD)
  CP.safetyConfigs = [structs.CarParams.SafetyConfig()]
  CS = CarState(CP)
  CS.controls_ready_count = 122
  parsers = CS.get_can_parsers_canfd(CP)
  CS.cp = parsers[Bus.pt]
  CS.cp_cam = parsers[Bus.cam]
  CS.cp_alt = parsers.get(Bus.alt)
  return CS, parsers, CANPacker("hyundai_canfd_generated")


def _segment_values(calc_route, path_idx=8, road_class=1):
  raw = (800 & 0x1FFF) | ((path_idx & 0x3F) << 13) | ((calc_route & 0x3) << 22) | ((road_class & 0x7) << 24)
  return {f"BYTE_{i + 1}": (raw >> (i * 8)) & 0xFF for i in range(8)}


def _step(CS, parsers, t_s, frames=(), *, v_ego=25.0, left_blinker=False, right_blinker=False):
  ts_ns = int(round(t_s * 1e9))
  bus_msgs = {bus: [] for bus in parsers}
  for bus, dat in frames:
    bus_msgs[bus].append(dat)
  for bus, parser in parsers.items():
    parser.update([(ts_ns, bus_msgs[bus])])
  CS.monitor_fingerprint(parsers, True)
  CS.totalDistance += v_ego * 0.01
  ret = SimpleNamespace(
    vEgo=v_ego,
    speedLimit=100.0,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
  )
  CS._update_vehicle_navi_events(parsers[Bus.pt], ret, False, parsers.get(Bus.alt))
  return ret


@pytest.mark.parametrize('fingerprint', [CAR.HYUNDAI_IONIQ_5_PE, CAR.HYUNDAI_IONIQ_5_N, CAR.GENESIS_GV80, CAR.KIA_EV4, CAR.KIA_PV5])
def test_segment_padding_keeps_route_but_not_receipt_age(monkeypatch, fingerprint):
  CS, parsers, packer = _make_hyundai_state(monkeypatch, fingerprint)
  bus = parsers[Bus.pt].bus
  wrapped = fingerprint in (CAR.KIA_EV4, CAR.KIA_PV5)
  name = 'CANFD_NAVI_SEGMENT_099' if wrapped else 'NEW_MSG_4B9'

  def frame(hex_data):
    # Recorded PE guidance ON, recalculation, guidance OFF, and empty padding.
    return (Bus.pt, packer.make_can_msg(name, bus, {f'BYTE_{i + 1}': v for i, v in enumerate(bytes.fromhex(hex_data))}))

  active = frame('000079062110fcff')
  padding = frame('ffffffffffffffff')
  ret = _step(CS, parsers, 1.0, [active])
  assert ret.vehicleNaviCurveRouteActive
  receipt = CS.vehicleNaviCurveSegmentTimestamp
  ret = _step(CS, parsers, 1.2, [padding])
  assert ret.vehicleNaviCurveRouteActive and ret.vehicleNaviCurveRouteState == 1
  assert CS.vehicleNaviCurveSegmentTimestamp == receipt

  # Empty frames are not a heartbeat for the cached route.
  ret = _step(CS, parsers, 602., [padding])
  assert not ret.vehicleNaviCurveRouteActive and ret.vehicleNaviCurveRouteState == 3
  ret = _step(CS, parsers, 603., [active])
  assert ret.vehicleNaviCurveRouteActive
  ret = _step(CS, parsers, 604., [frame('0000b8062170fcff')])
  assert not ret.vehicleNaviCurveRouteActive and ret.vehicleNaviCurveRouteState == 2
  ret = _step(CS, parsers, 605., [active])
  assert ret.vehicleNaviCurveRouteActive
  ret = _step(CS, parsers, 606., [frame('000039061170fcff')])
  assert not ret.vehicleNaviCurveRouteActive and ret.vehicleNaviCurveRouteState == 0
  ret = _step(CS, parsers, 607., [active])
  assert ret.vehicleNaviCurveRouteActive
  # A real invalid state must still clear the route, even when offset/path are sentinels.
  ret = _step(CS, parsers, 608., [frame('ffffff001170fcff')])
  assert not ret.vehicleNaviCurveRouteActive and ret.vehicleNaviCurveRouteState == 3


def test_compact_state_carrot_man_schema_synced_across_python_cpp_js():
  cpp_text = (REPO_ROOT / "openpilot" / "selfdrive" / "carrot" / "realtime" / "compact_state_native.cc").read_text()
  js_text = (REPO_ROOT / "openpilot" / "selfdrive" / "carrot" / "web" / "js" / "realtime" / "vision_compact.js").read_text()

  cpp_match = re.search(r"void encode_carrot_man\([^\)]*\)\s*\{(.*?)\n\}", cpp_text, re.DOTALL)
  assert cpp_match is not None
  cpp_fields = re.findall(r'append_(\w+)\(out,\s*value,\s*"([^"]+)"\)', cpp_match.group(1))
  cpp_norm = [(name, typ) for typ, name in cpp_fields]

  js_match = re.search(r'\[\s*5\s*,\s*\["carrotMan"\s*,\s*\[(.*?)\]\s*\]\s*\]', js_text, re.DOTALL)
  assert js_match is not None
  js_fields = re.findall(r'\["([^"]+)"\s*,\s*"([^"]+)"\]', js_match.group(1))

  py_fields = list(SERVICE_SCHEMAS["carrotMan"][1])
  assert py_fields == cpp_norm == js_fields
  assert ("vehicleNaviCurveCurrentSpeed", "f32") in py_fields
  assert ("vehicleNaviCurveIsRamp", "bool") in py_fields
  assert ("vehicleNaviJunctionType", "u8") in py_fields
  assert ("vehicleNaviJunctionSide", "u8") in py_fields
  assert ("vehicleNaviJunctionDistance", "i32") in py_fields


@pytest.mark.parametrize(
  ("raw_v0", "expected_sign", "expected_radius"),
  (
    (611, 1.0, 380.0),
    (411, -1.0, 380.0),
    (521, 1.0, 38.0),
    (501, -1.0, 38.0),
  ),
)
def test_decode_hyundai_navi_curvature_scale_3_8_m_per_count(raw_v0, expected_sign, expected_radius):
  curv = CarState._decode_hyundai_navi_curvature(raw_v0)
  assert curv == pytest.approx(expected_sign / expected_radius)


@pytest.mark.parametrize("sentinel", (-1, 511, 1023, 1024))
def test_decode_hyundai_navi_curvature_rejects_sentinels(sentinel):
  assert CarState._decode_hyundai_navi_curvature(sentinel) is None


def test_ev4_curve_linkclass_gate_and_recalculation_reset(monkeypatch):
  CS, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  seg_frame = (Bus.pt, packer.make_can_msg("CANFD_NAVI_SEGMENT_099", bus, _segment_values(calc_route=0, path_idx=8)))
  hda_hwy = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1, "Frwinfo": 0}))
  curve_frame = (Bus.pt, packer.make_can_msg("CANFD_NAVI_PROSHORT_094", bus, {
    "PROSHORT_OFFSET": 200, "PROSHORT_PATH_INDEX": 8, "PROSHORT_DISTANCE": 20,
    "PROSHORT_VALUE_0": 521, "PROSHORT_VALUE_1": 0, "PROSHORT_PROFILE_TYPE": 1,
  }))
  ret = _step(CS, parsers, 1.0, [seg_frame, hda_hwy, curve_frame])
  assert ret.vehicleNaviCurveRoadAllowed is True
  assert ret.vehicleNaviCurveRouteState == 0
  assert ret.vehicleNaviCurveIsRamp is False
  assert ret.vehicleNaviCurveCurvature == pytest.approx(1.0 / 38.0)
  assert ret.vehicleNaviCurveSpeed == pytest.approx(CarState._vehicle_navi_curve_reference_speed(1.0 / 38.0))

  # Switching to local road (LinkClass=0) must block curve control immediately.
  hda_local = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 0, "Frwinfo": 0}))
  ret_local = _step(CS, parsers, 1.1, [hda_local])
  assert ret_local.vehicleNaviCurveRoadAllowed is False
  assert ret_local.vehicleNaviCurveSpeed == 0.0

  # JC loop connector (LinkClass=3) must stay allowed while cached curve is valid.
  hda_jc = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 3, "Frwinfo": 0}))
  ret_jc = _step(CS, parsers, 1.15, [hda_jc])
  assert ret_jc.vehicleNaviCurveRoadAllowed is True
  assert ret_jc.vehicleNaviCurveSpeed > 0.0

  # Inside the curve span (start < totalDistance <= start + span), hold distance=0 and curve speed until exit.
  CS.totalDistance = CS.vehicleNaviCurves[0]["target"] + 20.0
  ret_mid = _step(CS, parsers, 1.17, [hda_jc], v_ego=0.0)
  assert ret_mid.vehicleNaviCurveDistance == 0.0
  assert ret_mid.vehicleNaviCurveSpeed > 0.0
  CS.totalDistance = CS.vehicleNaviCurves[0]["target"] - 50.0

  # Back on highway -> cached curve still valid until CalculatedRoute == 2 resets it.
  ret_back = _step(CS, parsers, 1.2, [hda_hwy])
  assert ret_back.vehicleNaviCurveSpeed > 0.0

  seg_recalc = (Bus.pt, packer.make_can_msg("CANFD_NAVI_SEGMENT_099", bus, _segment_values(calc_route=2, path_idx=8)))
  ret_reset = _step(CS, parsers, 1.3, [seg_recalc, hda_hwy])
  assert ret_reset.vehicleNaviCurveRouteState == 2
  assert ret_reset.vehicleNaviCurveSpeed == 0.0
  assert CS.vehicleNaviCurves == []


def test_ev4_094_simultaneous_section_taper_curve_and_conditional_098_ramp(monkeypatch):
  CS, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4, can_control=1)
  bus = parsers[Bus.pt].bus
  seg_frame = (Bus.pt, packer.make_can_msg("CANFD_NAVI_SEGMENT_099", bus, _segment_values(calc_route=0, path_idx=8)))
  hda_fork = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1, "Frwinfo": 2}))
  ramp_curve = (Bus.pt, packer.make_can_msg("CANFD_NAVI_RAMP_098", bus, {
    "PROSHORT_OFFSET": 250, "PROSHORT_PATH_INDEX": 9, "PROSHORT_DISTANCE": 5,
    "PROSHORT_VALUE_0": 521, "PROSHORT_VALUE_1": 0, "PROSHORT_PROFILE_TYPE": 1,
  }))
  stub_right = (Bus.pt, packer.make_can_msg("CANFD_NAVI_STUB_09A", bus, {
    "STUB_OFFSET": 240, "STUB_PATH_INDEX": 8, "STUB_BRANCH_TYPE": 0x49, "STUB_TURN_ANGLE": 16.875,
  }))
  taper_diverge = (Bus.pt, packer.make_can_msg("CANFD_NAVI_PROSHORT_094", bus, {
    "PROSHORT_OFFSET": 150, "PROSHORT_PATH_INDEX": 8, "PROSHORT_DISTANCE": 293,
    "PROSHORT_VALUE_0": 1, "PROSHORT_VALUE_1": (6 << 1), "PROSHORT_PROFILE_TYPE": 16,
  }))

  # 1. Driving straight past exit with no blinker -> 0x098 MUST NOT arm.
  ret_straight = _step(CS, parsers, 1.0, [seg_frame, hda_fork, ramp_curve, stub_right, taper_diverge])
  assert ret_straight.vehicleNaviCurveSpeed == 0.0
  assert ret_straight.vehicleNaviCurveIsRamp is False
  assert ret_straight.vehicleNaviJunctionType == 1
  assert ret_straight.vehicleNaviJunctionSide == 2
  assert ret_straight.vehicleNaviJunctionLane == 6

  # 2. Hazard flashers (both blinkers) or left overtake blinker -> 0x098 MUST NOT arm.
  assert _step(CS, parsers, 1.1, left_blinker=True, right_blinker=True).vehicleNaviCurveSpeed == 0.0
  assert _step(CS, parsers, 1.2, left_blinker=True, right_blinker=False).vehicleNaviCurveSpeed == 0.0

  # A right indicator at this fork can also be a mainline lane change.
  ret_right = _step(CS, parsers, 1.3, left_blinker=False, right_blinker=True)
  assert ret_right.vehicleNaviCurveIsRamp is False
  hda_ramp = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 2, "Frwinfo": 2}))
  ret_right = _step(CS, parsers, 1.35, [hda_ramp], right_blinker=True)
  assert ret_right.vehicleNaviCurveIsRamp is True
  assert ret_right.vehicleNaviCurveSpeed > 0.0

  # 4. Left-side exit (negative turn angle) -> left blinker arms, right does not.
  stub_left = (Bus.pt, packer.make_can_msg("CANFD_NAVI_STUB_09A", bus, {
    "STUB_OFFSET": 220, "STUB_PATH_INDEX": 8, "STUB_BRANCH_TYPE": 0x49, "STUB_TURN_ANGLE": -19.6875,
  }))
  assert _step(CS, parsers, 1.4, [stub_left], left_blinker=False, right_blinker=True).vehicleNaviCurveIsRamp is False
  assert _step(CS, parsers, 1.5, left_blinker=True, right_blinker=False).vehicleNaviCurveIsRamp is True

  # 5. EV4 section (ptype=16 v0=0) still latches cleanly right alongside curve/junction traffic.
  section_msg = (Bus.pt, packer.make_can_msg("CANFD_NAVI_PROSHORT_094", bus, {
    "PROSHORT_OFFSET": 100, "PROSHORT_PATH_INDEX": 8, "PROSHORT_DISTANCE": 50,
    "PROSHORT_VALUE_0": 0, "PROSHORT_VALUE_1": (19 << 5), "PROSHORT_PROFILE_TYPE": 16,
  }))
  _step(CS, parsers, 1.6, [section_msg])
  assert CS.ev4Section is not None and CS.ev4Section["speed"] == 90


def test_pv5_curve_keeps_camera_route_exclusion_and_legacy_4ba_4bf_works(monkeypatch):
  pv5_cs, pv5_parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_PV5)
  bus = pv5_parsers[Bus.pt].bus
  seg_frame = (Bus.pt, packer.make_can_msg("CANFD_NAVI_SEGMENT_099", bus, _segment_values(calc_route=1, path_idx=8)))
  hda_hwy = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1, "Frwinfo": 0}))
  curve_frame = (Bus.pt, packer.make_can_msg("CANFD_NAVI_PROSHORT_094", bus, {
    "PROSHORT_OFFSET": 200, "PROSHORT_PATH_INDEX": 8, "PROSHORT_DISTANCE": 20,
    "PROSHORT_VALUE_0": 521, "PROSHORT_VALUE_1": 0, "PROSHORT_PROFILE_TYPE": 1,
  }))
  ret_pv5 = _step(pv5_cs, pv5_parsers, 1.0, [seg_frame, hda_hwy, curve_frame])
  assert pv5_cs.navi_segment_4b9 is None
  assert ret_pv5.speedBumpDistance == 0.0
  assert ret_pv5.vehicleNaviCurveSpeed > 0.0

  # Legacy CAN-FD (Ioniq 5): 0x4BA + 0x4B9 + 0x4BF + 0x4A3
  leg_cs, leg_parsers, _ = _make_hyundai_state(monkeypatch, CAR.HYUNDAI_IONIQ_5)
  leg_bus = leg_parsers[Bus.pt].bus
  if "HDA_INFO_4A3" not in leg_parsers[Bus.pt].vl:
    leg_parsers[Bus.pt]._add_message("HDA_INFO_4A3", float("nan"))
  leg_cs.hda_info_4a3 = leg_parsers[Bus.pt].vl["HDA_INFO_4A3"]
  ret_leg = _step(leg_cs, leg_parsers, 1.0, [
    (Bus.pt, packer.make_can_msg("NEW_MSG_4B9", leg_bus, _segment_values(calc_route=1, path_idx=8))),
    (Bus.pt, packer.make_can_msg("HDA_INFO_4A3", leg_bus, {"LinkClass": 1, "Frwinfo": 2})),
    (Bus.pt, packer.make_can_msg("NEW_MSG_4BA", leg_bus, {
      "PROSHORT_OFFSET": 220, "PROSHORT_PATH_INDEX": 8, "PROSHORT_DISTANCE": 20,
      "PROSHORT_VALUE_0": 526, "PROSHORT_VALUE_1": 0, "PROSHORT_PROFILE_TYPE": 1,
    })),
    (Bus.pt, packer.make_can_msg("NEW_MSG_4BF", leg_bus, {
      "STUB_OFFSET": 300, "STUB_PATH_INDEX": 8, "STUB_BRANCH_TYPE": 0x01, "STUB_TURN_ANGLE": -158.9,
    })),
  ])
  assert ret_leg.vehicleNaviCurveSpeed > 0.0
  assert ret_leg.vehicleNaviJunctionType == 2
  assert ret_leg.vehicleNaviJunctionSide == 1


def test_carrot_serv_curve_gates_scaling_and_external_nav_priority():
  serv = _make_serv(1)
  serv.vehicleNaviCurveControl = False
  serv.vehicleNaviCurveMppControl = True
  serv.vehicleNaviRampCurveControl = True
  serv.vehicleNaviCurveSpeedFactor = 1.0
  serv.vehicleNaviCurveControlEnd = 3.0
  serv.autoCurveSpeedLowerLimit = 30
  serv.external_navigation_active = False

  CS = _serv_cs()
  CS.vehicleNaviCurveRoadAllowed = True
  CS.vehicleNaviCurveRouteState = 0
  CS.vehicleNaviCurveRouteActive = False
  CS.vehicleNaviCurveDistance = 120.0
  CS.vehicleNaviCurveSpeed = 55.0
  CS.vehicleNaviCurveCurvature = 1.0 / 60.0
  CS.vehicleNaviCurveIsRamp = True
  CS.vehicleNaviJunctionType = 1
  CS.vehicleNaviJunctionSide = 2
  CS.vehicleNaviJunctionDistance = 180.0

  # Regular curve opt-in off, ramp opt-in on: regular curve stays off (250), ramp curve still activates independently
  expected = serv.calculate_current_speed(120.0, 55.0, 3.0, serv.autoNaviSpeedDecelRate)
  CS.vehicleNaviCurveIsRamp = False
  assert serv._vehicle_navi_curve_speed(CS) == 250.0
  assert 55.0 <= serv._vehicle_navi_curve_display_speed(CS) < 250.0
  CS.vehicleNaviCurveIsRamp = True
  assert serv._vehicle_navi_curve_speed(CS) == pytest.approx(expected)

  # Both opt-ins off: ramp curve also inactive (250)
  serv.vehicleNaviRampCurveControl = False
  assert serv._vehicle_navi_curve_speed(CS) == 250.0
  serv.vehicleNaviRampCurveControl = True

  # Far-away curve preview (> vEgo + 20 kph) is suppressed on HUD to avoid high-speed noise
  CS.vehicleNaviCurveDistance = 1200.0
  assert serv._vehicle_navi_curve_display_speed(CS) == 0.0
  CS.vehicleNaviCurveDistance = 120.0

  # Opt-in on + scaling + ramp source label
  serv.vehicleNaviCurveControl = True
  assert serv._vehicle_navi_curve_speed(CS) == pytest.approx(expected)
  assert deceleration_source_presentation("hda_ramp") == ("ramp", 3)
  assert deceleration_source_presentation("hda_curve") == ("curve", 3)
  assert deceleration_source_presentation("hda_atc") == ("atc", 3)
  assert deceleration_source_presentation("gas") == ("gas", 2)
  assert deceleration_source_presentation("gas", vehicle_navi_active=True) == ("gas", 3)

  # Ramp gate off with regular curve gate on -> ignores ramp curve, keeps regular curve active
  serv.vehicleNaviRampCurveControl = False
  assert serv._vehicle_navi_curve_speed(CS) == 250.0
  CS.vehicleNaviCurveIsRamp = False
  assert serv._vehicle_navi_curve_speed(CS) == pytest.approx(expected)
  CS.vehicleNaviCurveIsRamp = True
  serv.vehicleNaviRampCurveControl = True

  # Local road gate (RoadAllowed=False) -> blocked
  CS.vehicleNaviCurveRoadAllowed = False
  assert serv._vehicle_navi_curve_speed(CS) == 250.0
  assert serv._vehicle_navi_curve_display_speed(CS) == 0.0
  CS.vehicleNaviCurveRoadAllowed = True

  # App connection suppresses curves. Only route guidance suppresses the junction display.
  serv.external_navigation_active = True
  assert serv._vehicle_navi_curve_speed(CS) == 250.0
  assert serv._vehicle_navi_curve_display_speed(CS) == 0.0
  assert serv._vehicle_navi_junction_display(CS) == (1, 2, 180)
  serv.active_count, serv.active_sdi_count, serv.nGoPosDist = 80, 200, 3000
  assert serv._vehicle_navi_junction_display(CS) == (0, 0, 0)


def test_carrot_planner_junction_accel_smoothing():
  planner = object.__new__(CarrotPlanner)
  planner.cruiseMaxVals0 = 1.6
  planner.cruiseMaxVals1 = 1.4
  planner.cruiseMaxVals2 = 1.2
  planner.cruiseMaxVals3 = 1.1
  planner.cruiseMaxVals4 = 1.0
  planner.cruiseMaxVals5 = 0.9
  planner.cruiseMaxVals6 = 0.8
  planner.myDrivingMode = 3
  planner.myHighModeFactor = 1.0
  planner.mySafeFactor = 1.0

  planner.vehicle_navi_junction_assist = False
  planner.vehicle_navi_junction_accel_limited = False
  assert planner.get_carrot_accel(25.0) > 0.8

  planner.vehicle_navi_junction_accel_limited = True
  assert planner.get_carrot_accel(25.0) == pytest.approx(0.8)


def test_hud_and_cluster_render_ramp_and_junction_badges(monkeypatch):
  assert format_vehicle_navi_junction(1, 2, 220) == "FORK -> 220m"
  assert format_vehicle_navi_junction(2, 1, 0) == "<- MERGE NOW"
  assert format_vehicle_navi_junction(0, 2, 100) == ""

  renderer = object.__new__(cluster_renderer.ClusterUiRenderer)
  renderer._current_theme = lambda: LIGHT_CLUSTER_THEME
  renderer._speed_bg_texture = None
  renderer.is_metric = True
  draws = []
  renderer._draw_text_with_stroke = lambda *args, **kwargs: draws.append(args)

  renderer._draw_speed_block(_cluster_state(
    vehicle_navi_curve_speed_kph=72.0,
    vehicle_navi_curve_is_ramp=True,
    vehicle_navi_junction_badge="FORK -> 220m",
  ))
  texts = [d[0] for d in draws]
  assert "ramp" in texts
  assert "72" in texts
  assert "FORK -> 220m" in texts


def test_gv80_4b7_curve_4b5_stub_and_4b4_reset(monkeypatch):
  CS, parsers, packer = _make_hyundai_state(monkeypatch, CAR.GENESIS_GV80)
  bus = parsers[Bus.pt].bus
  # Real GV80 0x4B5 exit stub (b3=0x49, right turn, guidance active bit 0x08 in byte 4, frc=1)
  stub_4b5_dat = bytes.fromhex("29073949c9fc1500")
  frames = [
    (Bus.pt, packer.make_can_msg("HDA_INFO_4A3", bus, {"LinkClass": 1, "Frwinfo": 2, "SPEED_LIMIT": 100})),
    (Bus.pt, (0x4B5, stub_4b5_dat, bus)),
    (Bus.pt, packer.make_can_msg("NEW_MSG_4B7", bus, {
      "PROSHORT_OFFSET": 220, "PROSHORT_PATH_INDEX": 8, "PROSHORT_DISTANCE": 15,
      "PROSHORT_VALUE_0": 511 + 60, "PROSHORT_VALUE_1": 1023, "PROSHORT_PROFILE_TYPE": 1,
    })),
  ]
  ret = _step(CS, parsers, 1.0, frames, v_ego=28.0)
  assert ret.vehicleNaviCurveRoadAllowed is True
  assert ret.vehicleNaviCurveRouteState in (0, 1)
  assert ret.vehicleNaviCurveDistance == pytest.approx(220.0)
  assert 60.0 < ret.vehicleNaviCurveTargetSpeed < 110.0
  assert ret.vehicleNaviCurveIsRamp is False
  assert ret.vehicleNaviJunctionType == 1

  # Real GV80 0x4B4 path_index=0 reset clears active curves
  ret_reset = _step(CS, parsers, 1.5, [
    (Bus.pt, packer.make_can_msg("HDA_INFO_4A3", bus, {"LinkClass": 1, "Frwinfo": 0, "SPEED_LIMIT": 100})),
    (Bus.pt, (0x4B4, bytes.fromhex("0000000100000000"), bus)),
  ], v_ego=28.0)
  assert ret_reset.vehicleNaviCurveTargetSpeed == 0.0


def test_gv80_4b0_conditional_ramp_with_frwinfo_and_blinker(monkeypatch):
  CS, parsers, packer = _make_hyundai_state(monkeypatch, CAR.GENESIS_GV80, ramp_control=True)
  bus = parsers[Bus.pt].bus
  # Activate path=8 via 0x4B5, send 0x4B0 sharp right ramp curve (path=9, v0=511-20=491 -> R~=88m)
  frames = [
    (Bus.pt, packer.make_can_msg("HDA_INFO_4A3", bus, {"LinkClass": 1, "Frwinfo": 2, "SPEED_LIMIT": 100})),
    # Explicit nearby right exit; the original 0x0729 offset is 1833m away,
    # so it cannot establish the direction of this immediate exit.
    (Bus.pt, (0x4B5, bytes.fromhex("f0003949c9101500"), bus)),
    (Bus.pt, packer.make_can_msg("NEW_MSG_4B0", bus, {
      "PROSHORT_OFFSET": 200, "PROSHORT_PATH_INDEX": 9, "PROSHORT_DISTANCE": 5,
      "PROSHORT_VALUE_0": 511 - 20, "PROSHORT_VALUE_1": 1023, "PROSHORT_PROFILE_TYPE": 1,
    })),
  ]
  # Without blinker -> ramp curve must stay suppressed on mainline
  ret_straight = _step(CS, parsers, 1.0, frames, v_ego=28.0, right_blinker=False)
  assert ret_straight.vehicleNaviCurveIsRamp is False
  assert ret_straight.vehicleNaviCurveTargetSpeed == 0.0

  # With matching right blinker + Frwinfo=2 -> ramp curve activates
  ret_exit = _step(CS, parsers, 1.2, [
    (Bus.pt, packer.make_can_msg("HDA_INFO_4A3", bus, {"LinkClass": 1, "Frwinfo": 2, "SPEED_LIMIT": 100})),
  ], v_ego=28.0, right_blinker=True)
  assert ret_exit.vehicleNaviCurveIsRamp is True
  assert 35.0 < ret_exit.vehicleNaviCurveTargetSpeed < 70.0


@pytest.mark.parametrize('fault', ['no_side', 'zero_angle', 'far_exit', 'wrong_path'])
def test_ramp_requires_known_nearby_exit_and_observed_branch_path(monkeypatch, fault):
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  frames = [
    (Bus.pt, packer.make_can_msg('CANFD_NAVI_SEGMENT_099', bus, _segment_values(0))),
    (Bus.pt, packer.make_can_msg('CANFD_HDA_INFO_364', bus, {'LinkClass': 1, 'Frwinfo': 2})),
    (Bus.pt, packer.make_can_msg('CANFD_NAVI_RAMP_098', bus, {
      'PROSHORT_OFFSET': 200, 'PROSHORT_PATH_INDEX': 10 if fault == 'wrong_path' else 9,
      'PROSHORT_DISTANCE': 5, 'PROSHORT_VALUE_0': 521, 'PROSHORT_PROFILE_TYPE': 1})),
  ]
  if fault != 'no_side':
    frames.append((Bus.pt, packer.make_can_msg('CANFD_NAVI_STUB_09A', bus, {
      'STUB_OFFSET': 1800 if fault == 'far_exit' else 220, 'STUB_PATH_INDEX': 8,
      'STUB_BRANCH_TYPE': 0x49, 'STUB_TURN_ANGLE': 0 if fault == 'zero_angle' else 16.875})))
  ret = _step(cs, parsers, 1.0, frames, right_blinker=True)
  assert ret.vehicleNaviCurveIsRamp is False
  assert ret.vehicleNaviCurveTargetSpeed == 0


@pytest.mark.parametrize('fault', ['expired_route', 'invalid_route', 'expired_hda'])
def test_curve_and_junction_do_not_survive_lost_authority(monkeypatch, fault):
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  hda = (Bus.pt, packer.make_can_msg('CANFD_HDA_INFO_364', bus, {'LinkClass': 1}))
  frames = [hda,
    (Bus.pt, packer.make_can_msg('CANFD_NAVI_SEGMENT_099', bus, _segment_values(1))),
    (Bus.pt, packer.make_can_msg('CANFD_NAVI_PROSHORT_094', bus, {
      'PROSHORT_OFFSET': 250, 'PROSHORT_PATH_INDEX': 8, 'PROSHORT_DISTANCE': 20,
      'PROSHORT_VALUE_0': 521, 'PROSHORT_PROFILE_TYPE': 1})),
  ]
  assert _step(cs, parsers, 1.0, frames).vehicleNaviCurveSpeed > 0
  if fault == 'invalid_route':
    next_frames = [hda, (Bus.pt, packer.make_can_msg('CANFD_NAVI_SEGMENT_099', bus, _segment_values(3)))]
    ret = _step(cs, parsers, 1.1, next_frames)
    assert cs.vehicleNaviCurves == []
  elif fault == 'expired_route':
    # Event-driven 0x099 survives normal multi-second gaps while 0x364 stays fresh,
    # and expires only after the 600s stream backstop.
    assert _step(cs, parsers, 45.0, [hda]).vehicleNaviCurveSpeed > 0
    ret = _step(cs, parsers, 602.0, [hda])
  else:
    ret = _step(cs, parsers, 4.0, [])
  assert ret.vehicleNaviCurveSpeed == 0
  assert ret.vehicleNaviJunctionType == 0


def test_junction_lane_sentinel_fits_published_uint8():
  j = CarState._decode_vehicle_navi_junction_zone({'PROSHORT_PROFILE_TYPE': 16, 'PROSHORT_VALUE_0': 1,
        'PROSHORT_OFFSET': 100, 'PROSHORT_DISTANCE': 30, 'PROSHORT_VALUE_1': 1023})
  assert j['lane'] == 0


@pytest.mark.parametrize('bad_name,size', [('CANFD_NAVI_PROSHORT_094', 24), ('CANFD_HDA_INFO_364', 32),
                                         ('CANFD_NAVI_SEGMENT_099', 16)])
def test_same_address_wrong_length_cannot_authorize_curve(monkeypatch, bad_name, size):
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  values = {
    'CANFD_NAVI_SEGMENT_099': _segment_values(1),
    'CANFD_HDA_INFO_364': {'LinkClass': 1},
    'CANFD_NAVI_PROSHORT_094': {'PROSHORT_OFFSET': 200, 'PROSHORT_PATH_INDEX': 8,
      'PROSHORT_DISTANCE': 20, 'PROSHORT_VALUE_0': 521, 'PROSHORT_PROFILE_TYPE': 1},
  }
  frames = []
  for name, fields in values.items():
    addr, data, src = packer.make_can_msg(name, bus, fields)
    if name == bad_name:
      data = (data + bytes(size))[:size]
    frames.append((Bus.pt, (addr, data, src)))
  assert _step(cs, parsers, 1.0, frames).vehicleNaviCurveSpeed == 0


@pytest.mark.parametrize('fault', ['external', 'idle_app', 'dead', 'invalid', 'gas', 'disabled', 'old', 'unseen', 'none'])
def test_junction_accel_uses_navigation_priority_and_live_service(fault):
  class SM(dict):
    valid = {'carrotMan': fault != 'invalid'}
    alive = {'carrotMan': fault != 'dead'}
    seen = {'carrotMan': fault != 'unseen'}
    recv_time = {'carrotMan': time.monotonic() - (2 if fault == 'old' else 0)}
  planner = CarrotPlanner.__new__(CarrotPlanner)
  planner.vehicle_navi_junction_assist = fault != 'disabled'
  cs = SimpleNamespace(vEgo=25, gasPressed=fault == 'gas', vehicleNaviJunctionType=1, vehicleNaviJunctionDistance=100)
  sm = SM(carrotMan=SimpleNamespace(desiredSpeed=100, vehicleNaviJunctionType=0 if fault == 'external' else 1,
                                    vehicleNaviJunctionDistance=100, externalNavigationConnected=fault == 'idle_app'))
  planner._update_vehicle_navi_junction_assist(sm, cs)
  assert planner.vehicle_navi_junction_accel_limited == (fault == 'none')


@pytest.mark.parametrize(("display_type", "direction", "bar_level", "link_class", "expected"), (
  (0x46, 0, 0, 5, 1),   # city turn left
  (0x47, 0, 0, 5, 1),   # city slight left
  (0x47, 0, 0, 1, 3),   # highway slight left -> fork left
  (0x43, 0, 0, 5, 2),   # city turn right
  (0x41, 0, 0, 1, 3),   # highway fork left
  (0x42, 0, 0, 1, 4),   # JC fork right
  (0xA1, 0, 0, 2, 4),   # highway entry right
  (0xA4, 0, 0, 1, 4),   # IC exit right
  (0x11, 0, 0, 1, 4),   # IC exit right close
  (0x0D, 0x00, 0, 1, 3),  # close branch left (after 0x41)
  (0x0D, 0x00, 3, 1, 3),  # close branch left with progress bar_level=3 must stay left
  (0x0D, 0x2D, 3, 1, 3),  # close branch slight left (-22.5 deg, 000003a6 seg43) with bar_level=3 must NOT flip right
  (0x0D, 0x2D, 0, 2, 3),  # ramp merge/fork left (-22.5 deg)
  (0x0D, 0x2A, 0, 0, 1),  # surface slight left (-45 deg, after 0x47)
  (0x0D, 0x03, 1, 1, 4),  # close branch right
  (0x0D, 0x03, 3, 1, 4),  # close branch right (JC)
  (0x0D, 0x01, 0, 1, 9),  # ambiguous/straight close graphic -> straight NOO-only (ATC off)
  (0x0D, 0x01, 3, 1, 9),  # bar_level=3 alone never forces right fork
  (0xB2, 0, 0, 1, 6),   # tollgate
  (0x30, 0, 0, 1, 6),   # tollgate close
  (0x48, 0, 0, 5, 7),   # U-turn -> Carrot xTurnInfo=7 (straight + stop speed)
  (0x48, 0, 0, 2, 9),   # 0x48 on an IC/JC ramp is a loop connector (0000039c): NOO only, no stop-speed U-turn
  (0x48, 0, 0, 1, 9),
  (0x70, 0, 0, 5, 8),   # destination approach (variant) -> Carrot xTurnInfo=8 (arrive)
  (0x72, 0, 0, 5, 8),   # destination approach -> Carrot xTurnInfo=8 (arrive)
  (0x2C, 0, 0, 5, 9),   # underpass straight -> straight NOO-only (ATC off)
  (0x2E, 0, 0, 5, 9),   # overpass straight -> straight NOO-only (ATC off)
  (0x4C, 0, 0, 5, 9),   # stock-navi straight continuation -> straight NOO-only (ATC off)
  (0x54, 0, 0, 5, 9),   # underpass/highway straight -> straight NOO-only (ATC off)
  (0x58, 0, 0, 1, 9),   # tunnel/JC straight -> straight NOO-only (ATC off)
  (0x5B, 0, 0, 5, 9),   # straight continuation -> straight NOO-only (ATC off)
  (0x73, 0, 0, 5, 9),   # waypoint -> straight NOO-only (ATC off)
  (0x77, 0, 0, 5, 9),   # waypoint -> straight NOO-only (ATC off)
  (0xB7, 0, 0, 1, 9),   # highway straight continuation (00000373--25..26) -> straight NOO-only (ATC off)
  (0x08, 0, 0, 5, None),  # compass / no route
  (0x09, 0, 0, 5, None),  # recalculating
  (0x03, 0, 0, 5, None),  # arrived
  (0x02, 0, 0, 5, None),  # off-route / unmapped
  (0x99, 0, 0, 5, None),  # unknown code -> fail-closed
))
def test_ev4_2a3_tbt_decode_mapping(display_type, direction, bar_level, link_class, expected):
  decoded = CarState._decode_vehicle_navi_tbt({
    "TBT_DISPLAY_TYPE": display_type,
    "TBT_DIRECTION": direction,
    "TBT_BAR_GRAPH_LEVEL": bar_level,
    "TBT_DISTANCE_TURN_POINT": 180,
    "TBT_SCALE": 0,
    "TBT_DIST_DECIMAL": 0,
    "TBT_NEXT_DISTANCE": 2,
    "TBT_NEXT_SCALE": 1,
    "TBT_NEXT_DIST_DECIMAL": 4,
  }, link_class=link_class)
  if expected is None:
    assert decoded is None
  else:
    assert decoded["turn_info"] == expected
    assert decoded["dist_m"] == pytest.approx(180.0)
    assert decoded["next_dist_m"] == pytest.approx(2400.0)


def test_ev4_2a3_stock_rounding_bias_vs_carplay(monkeypatch):
  # Measured on EV4 stock-navi routes: when the 100 m-step value drops to X the car is ~X+42 m (city speed)
  # from the maneuver. CarPlay TMap counts down in 1 m steps and must stay anchored at the displayed value.
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  hda = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1}))

  def tbt(counter, dist, side=0):
    return (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
      "ALIVE_COUNTER": counter, "TBT_DISPLAY_TYPE": 0x42, "TBT_SIDE_STREET": side,
      "TBT_DISTANCE_TURN_POINT": dist, "TBT_SCALE": 0,
    }))

  # First frame of a maneuver has no boundary information -> displayed value.
  assert _step(cs, parsers, 1.0, [hda, tbt(1, 600)], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(600.0)
  # Step-down 600 -> 500 at standstill: boundary 550 m (minus nothing for latency).
  assert _step(cs, parsers, 1.2, [hda, tbt(2, 500)], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(550.0, abs=0.5)
  # 500 -> 400 at 50 km/h: 50 - 0.6 * 13.9 = ~41.7 m above the displayed value.
  assert _step(cs, parsers, 1.4, [hda, tbt(3, 400)], v_ego=50 / 3.6).vehicleNaviTurnDistance == pytest.approx(441.7, abs=0.5)
  # Highway speed latency is capped at a 30 m minimum offset.
  assert _step(cs, parsers, 1.6, [hda, tbt(4, 300)], v_ego=200 / 3.6).vehicleNaviTurnDistance == pytest.approx(330.0, abs=0.5)

  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  hda = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1}))
  assert _step(cs, parsers, 1.0, [hda, tbt(1, 612, side=0xFFFF)], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(612.0)
  assert _step(cs, parsers, 1.2, [hda, tbt(2, 598, side=0xFFFF)], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(598.0)

  # Switching providers starts at its displayed distance even when both show the same fork.
  assert _step(cs, parsers, 1.4, [hda, tbt(3, 500)], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(500.0)
  assert _step(cs, parsers, 1.6, [hda, tbt(4, 400)], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(450.0)
  assert _step(cs, parsers, 1.8, [hda, tbt(5, 400, side=0xFFFF)], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(400.0)


def test_ev4_2a3_carplay_frozen_distance_keeps_dead_reckoning(monkeypatch):
  # 000003a2 seg 30-31: CarPlay TMap held 0x93 (right exit) at 416 m for 28 s / 787 m while the car took the exit.
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  hda = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1}))
  frozen = (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 1, "TBT_DISPLAY_TYPE": 0x93, "TBT_SIDE_STREET": 0xFFFF,
    "TBT_DISTANCE_TURN_POINT": 416, "TBT_SCALE": 0,
  }))
  ret = _step(cs, parsers, 1.0, [hda, frozen], v_ego=0.0)
  assert ret.vehicleNaviTurnInfo == 4 and ret.vehicleNaviTurnDistance == pytest.approx(416.0)
  # Normal CarPlay jitter: a few metres without a refresh stays bounded at raw - 5 m.
  cs.totalDistance += 40.0
  assert _step(cs, parsers, 1.2, [hda, frozen], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(411.0)
  # Frozen for 300 m: keep counting down instead of sticking at 411 m.
  cs.totalDistance += 260.0
  assert _step(cs, parsers, 1.4, [hda, frozen], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(116.0)
  cs.totalDistance += 500.0
  assert _step(cs, parsers, 1.6, [hda, frozen], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(0.0)

  # Stock navi (not CarPlay) keeps its raw - step bound.
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  hda = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1}))
  stock = (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 1, "TBT_DISPLAY_TYPE": 0x42, "TBT_DISTANCE_TURN_POINT": 200, "TBT_SCALE": 0}))
  _step(cs, parsers, 1.0, [hda, stock], v_ego=0.0)
  cs.totalDistance += 300.0
  assert _step(cs, parsers, 1.2, [hda, stock], v_ego=0.0).vehicleNaviTurnDistance == pytest.approx(190.0)


@pytest.mark.parametrize("previous_icon", [0x41, 0x45])
def test_ev4_carplay_new_turn_waits_for_its_distance(monkeypatch, previous_icon):
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  hda = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1}))

  def tbt(icon, distance, *, scale=0, side=0xFFFF):
    return (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
      "TBT_DISPLAY_TYPE": icon, "TBT_SIDE_STREET": side,
      "TBT_DISTANCE_TURN_POINT": distance, "TBT_SCALE": scale,
    }))

  _step(cs, parsers, 1.0, [hda, tbt(previous_icon, 9)])
  mixed = _step(cs, parsers, 1.2, [tbt(0x42, 9)])
  assert mixed.vehicleNaviTurnInfo == -1
  assert mixed.vehicleNaviTurnDisplayType == 0x42
  assert cs.vehicleNaviTbtExitNearOdom is None
  corrected = _step(cs, parsers, 1.226, [tbt(0x42, 24, scale=1)])
  assert corrected.vehicleNaviTurnInfo == 4
  assert corrected.vehicleNaviTurnDistance == 24000
  assert cs.vehicleNaviTbtExitNearOdom is None

  # A close distance change for the same icon is accepted immediately.
  assert _step(cs, parsers, 1.4, [tbt(0x42, 20)]).vehicleNaviTurnDistance == 20
  close_left = tbt(0x47, 20)
  assert _step(cs, parsers, 1.6, [close_left]).vehicleNaviTurnInfo == -1
  # A cached CAN frame cannot confirm its own distance, even after 150 ms.
  assert _step(cs, parsers, 1.8).vehicleNaviTurnInfo == -1
  confirmed = _step(cs, parsers, 1.81, [close_left])
  assert confirmed.vehicleNaviTurnInfo == 3
  assert confirmed.vehicleNaviTurnDistance == 20

  _step(cs, parsers, 2.0, [tbt(0x08, 20)])
  # A new CarPlay route starts immediately after cancellation.
  assert _step(cs, parsers, 2.2, [tbt(0x42, 20)]).vehicleNaviTurnInfo == 4
  assert _step(cs, parsers, 2.4, [tbt(0x41, 20, side=0)]).vehicleNaviTurnInfo == 3


def _curve_ret(link_class_ok=True):
  return SimpleNamespace(vEgo=25.0, leftBlinker=False, rightBlinker=False, vehicleNaviTurnInfo=-1, vehicleNaviTurnDistance=0.0,
                         vehicleNaviCurveDistance=0.0, vehicleNaviCurveSpeed=0.0, vehicleNaviCurveTargetSpeed=0.0,
                         vehicleNaviCurveCurvature=0.0, vehicleNaviCurveIsRamp=False)


@pytest.mark.parametrize("route_state,ramp_offset,frw,tbt_dist,expect_armed", [
  (0, 36.0, 3, 66.0, True),     # 0000039c s17: TBT exit 66 m, ramp profile starts at the diverge -> armed
  (1, 36.0, 3, 66.0, False),    # destination route active: path 8 already follows the exit
  (0, 36.0, 0, 66.0, False),    # no fork warning
  (0, 900.0, 3, 66.0, False),   # ramp profile belongs to a later diverge
  (0, 36.0, 3, 450.0, False),   # TBT exit still too far
])
def test_ev4_tbt_exit_arms_ramp_profile_without_lane_zone(monkeypatch, route_state, ramp_offset, frw, tbt_dist, expect_armed):
  cs, _, _ = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  cs.totalDistance = 1150.0
  cs.vehicleNaviCurveRouteState = route_state
  cs.vehicleNaviCurveRouteActive = route_state == 1
  cs.vehicleNaviJunctions = [{"type": 1, "start": 2598.0, "end": 2628.0, "side": 2, "lane": 0}]  # only a far exit
  cs.vehicleNaviRampCurves = [
    {"target": 1150.0 + tbt_dist + ramp_offset, "span": 10.0, "curvature": 0.002, "speed": 175.0},
    {"target": 1150.0 + tbt_dist + ramp_offset + 160.0, "span": 20.0, "curvature": 0.012, "speed": 60.0},
  ]
  ret = _curve_ret()
  ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance = 4, tbt_dist
  cs._update_vehicle_navi_curve_output(ret, 1, frw, True, now_ns=1_000_000_000)
  assert (cs.vehicleNaviRampHoldSide == 2) == expect_armed
  assert (ret.vehicleNaviCurveIsRamp and ret.vehicleNaviCurveSpeed == 60.0) == expect_armed


@pytest.mark.parametrize("passed_side,passed_ago,expect_armed", [
  (2, 50.0, False),    # 000003a2 s11: right exit just passed, TBT left fork -> its leftover profile stays off
  (2, 400.0, True),    # an old right exit no longer matters
  (1, 50.0, True),     # same side as the TBT fork
])
def test_ev4_tbt_only_fork_ignores_profile_of_just_passed_other_side_exit(monkeypatch, passed_side, passed_ago, expect_armed):
  cs, _, _ = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  cs.totalDistance = 1150.0
  cs.vehicleNaviCurveRouteState = 0
  cs.vehicleNaviCurveRouteActive = False
  cs.vehicleNaviJunctions = [{"type": 1, "start": 1150.0 - passed_ago - 60.0, "end": 1150.0 - passed_ago,
                              "side": passed_side, "lane": 0, "source": "taper"}]
  ret = _curve_ret()
  cs._update_vehicle_navi_junction_output(ret, 1, 2, True)   # the exit is pruned and remembered
  assert cs.vehicleNaviPassedExit == (passed_side, 1150.0 - passed_ago)
  cs.vehicleNaviRampCurves = [
    {"target": 1150.0 + 72.0, "span": 10.0, "curvature": 0.002, "speed": 144.0},
    {"target": 1150.0 + 230.0, "span": 20.0, "curvature": 0.012, "speed": 60.0},
  ]
  ret = _curve_ret()
  ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance = 3, 41.0
  cs._update_vehicle_navi_curve_output(ret, 1, 2, True, now_ns=1_000_000_000)
  assert (cs.vehicleNaviRampHoldSide == 1) == expect_armed


def test_ev4_tbt_only_fork_ignores_other_side_exit_ending_this_frame(monkeypatch):
  cs, _, _ = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  cs.totalDistance = 1150.0
  cs.vehicleNaviCurveRouteState = 0
  cs.vehicleNaviCurveRouteActive = False
  # Not pruned yet: the curve output runs before the junction output in the same frame.
  cs.vehicleNaviJunctions = [{"type": 1, "start": 1080.0, "end": 1149.0, "side": 2, "lane": 0, "source": "taper"}]
  cs.vehicleNaviRampCurves = [{"target": 1222.0, "span": 10.0, "curvature": 0.012, "speed": 60.0}]
  ret = _curve_ret()
  ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance = 3, 41.0
  cs._update_vehicle_navi_curve_output(ret, 1, 2, True, now_ns=1_000_000_000)
  assert cs.vehicleNaviRampHoldSide == 0 and not ret.vehicleNaviCurveIsRamp


@pytest.mark.parametrize("exit_near_back_m,expect_promoted", [(50.0, True), (None, False), (450.0, False)])
def test_ev4_taken_exit_horizon_reset_promotes_armed_ramp_curves(monkeypatch, exit_near_back_m, expect_promoted):
  # 0000039c 11/30 21:52: taking the JC exit reset the stock horizon (0x099 CalculatedRoute=2) and discarded the armed
  # 0x098 profile that already held the loop (60 km/h, 155-225 m ahead); the new path's 0x094 showed it 20-40 m out.
  cs, _, _ = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  cs.totalDistance = 6565.0
  cs.vehicleNaviCurveRouteState = 0
  cs.vehicleNaviRampCurves = [
    {"target": 6644.0, "span": 10.0, "curvature": 0.004, "speed": 79.0},
    {"target": 6790.0, "span": 20.0, "curvature": 0.012, "speed": 60.0},
    {"target": 6400.0, "span": 10.0, "curvature": 0.004, "speed": 71.0},  # already behind: dropped
  ]
  cs.vehicleNaviRampHoldSide = 2
  cs.vehicleNaviRampHoldUntilNanos = 10_000_000_000
  cs.vehicleNaviTbtExitNearOdom = None if exit_near_back_m is None else cs.totalDistance - exit_near_back_m
  cs._apply_vehicle_navi_curve_segment({"calculated_route": 2, "path_index": 0}, 5_000_000_000)
  assert cs.vehicleNaviCurveRouteState == 2 and cs.vehicleNaviRampCurves == []
  ret = _curve_ret()
  cs._update_vehicle_navi_curve_output(ret, 2, 0, True, now_ns=5_100_000_000)
  if expect_promoted:
    assert [c["target"] for c in cs.vehicleNaviPromotedCurves] == [6644.0, 6790.0]
    assert ret.vehicleNaviCurveSpeed in (79.0, 60.0) and ret.vehicleNaviCurveIsRamp
    serv = _make_serv(1)
    serv.vehicleNaviRampCurveControl = serv.vehicleNaviCurveMppControl = True
    assert serv._vehicle_navi_curve_enabled(ret)
    serv.vehicleNaviRampCurveControl = False
    assert not serv._vehicle_navi_curve_enabled(ret)
    # The promoted loop survives the new path's first 0x099 (route 0) and still drives the curve target.
    cs._apply_vehicle_navi_curve_segment({"calculated_route": 0, "path_index": 8}, 5_200_000_000)
    cs.totalDistance = 6700.0
    ret = _curve_ret()
    cs._update_vehicle_navi_curve_output(ret, 3, 0, True, now_ns=5_300_000_000)
    assert ret.vehicleNaviCurveSpeed == 60.0
    # Leaving controlled-access roads drops the promoted profile.
    cs._update_vehicle_navi_curve_output(_curve_ret(), 0, 0, True, now_ns=5_400_000_000)
    assert cs.vehicleNaviPromotedCurves == []
  else:
    assert cs.vehicleNaviPromotedCurves == []
    assert ret.vehicleNaviCurveSpeed == 0.0


def test_ev4_loop_handoff_survives_preview_expiration_before_route_reset(monkeypatch):
  cs, _, _ = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  cs.totalDistance = 1000.0
  cs.vehicleNaviCurveRouteState = 0
  cs.vehicleNaviRampHoldSide = 2
  cs.vehicleNaviRampHoldTbtPosition = 1005.0
  cs.vehicleNaviRampHoldUntilNanos = 2_000_000_000
  cs.vehicleNaviRampCurves = [{"target": 1100.0, "span": 15.0, "curvature": -0.01, "speed": 50.0}]

  ret = _curve_ret()
  ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance, ret.yawRate = 4, 5.0, -0.025
  cs._update_vehicle_navi_curve_output(ret, 1, 0, True, now_ns=1_900_000_000)
  assert ret.vehicleNaviCurveIsRamp

  cs.totalDistance += 30.0
  ret = _curve_ret()
  ret.vehicleNaviTurnInfo = 9
  cs._update_vehicle_navi_curve_output(ret, 1, 0, True, now_ns=3_400_000_000)
  assert ret.vehicleNaviCurveIsRamp and ret.vehicleNaviCurveDistance == 70.0

  cs._apply_vehicle_navi_curve_segment({"calculated_route": 2, "path_index": 0}, 4_000_000_000)
  ret = _curve_ret()
  cs._update_vehicle_navi_curve_output(ret, 1, 0, True, now_ns=4_100_000_000)
  assert ret.vehicleNaviCurveIsRamp and ret.vehicleNaviCurveRouteState == 2
  ret = _curve_ret()
  cs._update_vehicle_navi_curve_output(ret, 1, 0, True, now_ns=16_100_000_000)
  assert not ret.vehicleNaviCurveIsRamp


def test_ev4_2a3_dead_reckoning_counter_burst_guards_and_timeout(monkeypatch):
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  hda = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1}))

  # Repeated & jumping ALIVE_COUNTER values (matching real EV4 bursts) must pass CRC-16 and update smoothly.
  msg1 = CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 129, "TBT_DISPLAY_TYPE": 0x42, "TBT_DISTANCE_TURN_POINT": 200, "TBT_SCALE": 0,
    "TBT_NEXT_DISTANCE": 350, "TBT_NEXT_SCALE": 0,
  })
  ret1 = _step(cs, parsers, 1.0, [hda, (Bus.pt, msg1)], v_ego=20.0)
  assert ret1.vehicleNaviTurnInfo == 4
  assert ret1.vehicleNaviTurnDistance == pytest.approx(200.0)
  assert ret1.vehicleNaviTurnNextDistance == pytest.approx(350.0)
  assert ret1.vehicleNaviTurnDisplayType == 0x42

  # Same 200m anchor + repeated ALIVE_COUNTER=129: dead-reckons smoothly down to raw - step (190m floor).
  for i in range(1, 20):
    ret_mid = _step(cs, parsers, 1.0 + 0.05 * i, [hda, (Bus.pt, msg1)], v_ego=20.0)
  assert 190.0 <= ret_mid.vehicleNaviTurnDistance < 200.0
  # Floor clamp prevents drifting below raw_dist - step_m (200 - 10 = 190m)
  for i in range(20, 80):
    ret_floor = _step(cs, parsers, 1.0 + 0.05 * i, [hda, (Bus.pt, msg1)], v_ego=20.0)
  assert ret_floor.vehicleNaviTurnDistance == pytest.approx(190.0)

  # Counter jump (129 -> 143) + new distance step (190m) re-anchors cleanly. Stock navi rounds to the nearest
  # 10 m, so a step-down to 190 m means the boundary (~194.5 m) was just crossed.
  msg2 = CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 143, "TBT_DISPLAY_TYPE": 0x42, "TBT_DISTANCE_TURN_POINT": 190, "TBT_SCALE": 0,
  })
  ret2 = _step(cs, parsers, 5.1, [hda, (Bus.pt, msg2)], v_ego=20.0)
  assert ret2.vehicleNaviTurnInfo == 4
  assert ret2.vehicleNaviTurnDistance == pytest.approx(194.5, abs=0.5)

  # Recalculating (0x09 / 0xFFFF) clears immediately.
  msg_reroute = CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 144, "TBT_DISPLAY_TYPE": 0x09, "TBT_DISTANCE_TURN_POINT": 0xFFFF, "TBT_SCALE": 0,
  })
  ret_reroute = _step(cs, parsers, 5.3, [hda, (Bus.pt, msg_reroute)], v_ego=20.0)
  assert ret_reroute.vehicleNaviTurnInfo == -1
  assert ret_reroute.vehicleNaviTurnDistance == 0.0

  # Freshness timeout (> 2.0 s) clears TBT.
  ret_fresh = _step(cs, parsers, 6.0, [hda, (Bus.pt, msg2)], v_ego=20.0)
  assert ret_fresh.vehicleNaviTurnInfo == 4
  ret_stale = _step(cs, parsers, 8.5, [hda], v_ego=20.0)
  assert ret_stale.vehicleNaviTurnInfo == -1

  # Non-zero reserved bytes (byte 3..7 or 22..23) or wrong length (32B CAM_0x2a3) fail closed.
  addr, dat, src = msg2
  bad_pad = bytearray(dat)
  bad_pad[4] = 0x01
  assert _step(cs, parsers, 9.0, [hda, (Bus.pt, (addr, bytes(bad_pad), src))], v_ego=20.0).vehicleNaviTurnInfo == -1
  assert _step(cs, parsers, 9.2, [hda, (Bus.pt, (addr, dat + bytes(8), src))], v_ego=20.0).vehicleNaviTurnInfo == -1


def test_carrot_serv_vehicle_navi_atc_gating_and_priority():
  serv = _make_serv(1)
  serv.lang = "ko"
  serv.nRoadLimitSpeed = 100
  serv.nTBTNextRoadWidth = 5
  serv.autoTurnControl = 2
  serv.autoTurnControlSpeedTurn = 25
  serv.autoTurnControlTurnEnd = 6
  serv.autoTurnMapChange = 0
  serv.atc_paused = False
  serv.atc_activate_count = 0
  serv.xTurnInfo = -1
  serv.xDistToTurn = 0.0
  serv.szTBTMainText = ""
  serv.vehicleNaviRouteDrive = False
  serv.vehicle_navi_tbt_active = False

  cs = _serv_cs(speed_limit=100, v_ego=25.0)
  cs.vehicleNaviTurnInfo = 4
  cs.vehicleNaviTurnDistance = 220.0
  cs.vehicleNaviTurnDisplayType = 0xA4
  sm = {"carState": SimpleNamespace(steeringPressed=False, steeringTorque=0.0)}

  # Default opt-in off -> stays inactive
  serv._apply_vehicle_navi_tbt(cs)
  assert serv.xTurnInfo == -1
  assert serv.szTBTMainText == ""

  # Opt-in on -> populates xTurnInfo/xDistToTurn/szTBTMainText and drives ATC fork right
  serv.vehicleNaviRouteDrive = True
  serv._apply_vehicle_navi_tbt(cs)
  assert (serv.xTurnInfo, serv.xDistToTurn, serv.szTBTMainText) == (4, pytest.approx(220.0), "우측 출구")
  atc_desired, atc_type, _, _ = serv.update_auto_turn(90.0, sm, serv.xTurnInfo, serv.xDistToTurn, True)
  assert atc_type == "fork right"
  assert atc_desired >= 100.0

  # U-turn (xTurnInfo=7) produces straight + stop-speed (no dangerous left-turn steering)
  serv.xTurnInfo = -1
  cs.vehicleNaviTurnInfo = 7
  cs.vehicleNaviTurnDistance = 35.0
  cs.vehicleNaviTurnDisplayType = 0x48
  serv._apply_vehicle_navi_tbt(cs)
  assert (serv.xTurnInfo, serv.szTBTMainText) == (7, "유턴")
  atc_desired_u, atc_type_u, _, _ = serv.update_auto_turn(50.0, sm, serv.xTurnInfo, serv.xDistToTurn, True)
  assert atc_type_u == "straight"
  assert atc_desired_u < 45.0

  # Openpilot navInstruction already set (xTurnInfo >= 0) -> stock navi must not overwrite
  serv.xTurnInfo = 1
  serv.xDistToTurn = 90.0
  serv.szTBTMainText = "NavInstruction Left"
  serv._apply_vehicle_navi_tbt(cs)
  assert (serv.xTurnInfo, serv.xDistToTurn, serv.szTBTMainText) == (1, 90.0, "NavInstruction Left")

  # External navigation active -> stock navi must not override
  serv.external_navigation_active = True
  serv.xTurnInfo = -1
  serv.szTBTMainText = "External Tmap"
  serv._apply_vehicle_navi_tbt(cs)
  assert serv.xTurnInfo == -1
  assert serv.szTBTMainText == "External Tmap"

  # Clearing TBT clears stock-navi szTBTMainText cleanly
  serv.external_navigation_active = False
  serv.szTBTMainText = ""
  cs.vehicleNaviTurnInfo = 2
  cs.vehicleNaviTurnDistance = 120.0
  cs.vehicleNaviTurnDisplayType = 0x43
  serv._apply_vehicle_navi_tbt(cs)
  assert serv.szTBTMainText == "우회전"
  serv.xTurnInfo = -1
  cs.vehicleNaviTurnInfo = -1
  cs.vehicleNaviTurnDistance = 0.0
  cs.vehicleNaviTurnDisplayType = 0x08
  serv._apply_vehicle_navi_tbt(cs)
  assert serv.szTBTMainText == ""
  assert serv.vehicle_navi_tbt_active is False

  # Close city turn holds through intersection when 0x2A3 advances early to next far maneuver,
  # and drops immediately on reroute/compass (0x09/0x08) or after -35m.
  cs.vehicleNaviTurnInfo = 2
  cs.vehicleNaviTurnDistance = 15.0
  cs.vehicleNaviTurnDisplayType = 0x43
  serv._apply_vehicle_navi_tbt(cs, delta_dist=1.0)
  assert (serv.xTurnInfo, serv.xDistToTurn) == (2, pytest.approx(15.0))
  # 0x2A3 jumps early to next maneuver (U-turn 900m) -> keep holding turn right through intersection
  serv.xTurnInfo = -1
  cs.vehicleNaviTurnInfo = 7
  cs.vehicleNaviTurnDistance = 900.0
  cs.vehicleNaviTurnDisplayType = 0x48
  serv._apply_vehicle_navi_tbt(cs, delta_dist=10.0)
  assert (serv.xTurnInfo, serv.xDistToTurn, serv.szTBTMainText) == (2, pytest.approx(5.0), "우회전")
  serv.xTurnInfo = -1
  serv._apply_vehicle_navi_tbt(cs, delta_dist=15.0)
  assert (serv.xTurnInfo, serv.xDistToTurn) == (2, pytest.approx(-10.0))
  # Past -35m -> releases to next maneuver
  serv.xTurnInfo = -1
  serv._apply_vehicle_navi_tbt(cs, delta_dist=30.0)
  assert (serv.xTurnInfo, serv.xDistToTurn, serv.szTBTMainText) == (7, pytest.approx(900.0), "유턴")
  # Explicit reroute (0x09) cancels hold immediately
  serv.xTurnInfo = -1
  cs.vehicleNaviTurnInfo = 1
  cs.vehicleNaviTurnDistance = 10.0
  cs.vehicleNaviTurnDisplayType = 0x46
  serv._apply_vehicle_navi_tbt(cs, delta_dist=1.0)
  serv.xTurnInfo = -1
  cs.vehicleNaviTurnInfo = -1
  cs.vehicleNaviTurnDistance = 0.0
  cs.vehicleNaviTurnDisplayType = 0x09
  serv._apply_vehicle_navi_tbt(cs, delta_dist=2.0)
  assert serv.xTurnInfo == -1
  assert serv.vehicle_navi_tbt_hold is None
  # Stuck 0 m for >35 m (e.g. CarPlay 0x2A3 66 m stuck 0 m in 000003a2 seg 36) must not re-arm
  # hold to +8s/0m, so switching to U-turn releases immediately instead of extending right turn.
  serv.xTurnInfo = -1
  cs.vehicleNaviTurnInfo = 2
  cs.vehicleNaviTurnDistance = 5.0
  cs.vehicleNaviTurnDisplayType = 0x43
  serv._apply_vehicle_navi_tbt(cs, delta_dist=1.0)
  cs.vehicleNaviTurnDistance = 0.0
  for _ in range(10):  # 50 m driven while CAN stays stuck at 0 m
    serv.xTurnInfo = -1
    serv._apply_vehicle_navi_tbt(cs, delta_dist=5.0)
    assert serv.xTurnInfo == 2
  serv.xTurnInfo = -1
  cs.vehicleNaviTurnInfo = 7
  cs.vehicleNaviTurnDistance = 175.0
  cs.vehicleNaviTurnDisplayType = 0x48
  serv._apply_vehicle_navi_tbt(cs, delta_dist=1.0)
  assert (serv.xTurnInfo, serv.xDistToTurn) == (7, pytest.approx(175.0))
  assert serv.vehicle_navi_tbt_hold is None
  # Valhalla maneuver mapping for navInstructionCarrot
  assert serv._vehicle_navi_tbt_maneuver(0x46, 1) == ("turn", "left")
  assert serv._vehicle_navi_tbt_maneuver(0x43, 2) == ("turn", "right")
  assert serv._vehicle_navi_tbt_maneuver(0xA4, 4) == ("off ramp", "right")
  assert serv._vehicle_navi_tbt_maneuver(0x41, 3) == ("fork", "left")


def test_carrot_planner_atc_active_accepts_stock_navi_tbt():
  class SM(dict):
    alive = {"carrotMan": True}
    valid = {"carrotMan": True}
    seen = {"carrotMan": True}
    recv_time = {"carrotMan": time.monotonic()}
  planner = CarrotPlanner.__new__(CarrotPlanner)
  planner.signal_detection_suspended = False
  planner.trafficState_carrot = 0
  planner.carrot_stay_stop = False
  planner.soft_hold_active = 0
  planner.xState = 0
  planner.traffic_starting_count = 0
  sm = SM(
    carState=SimpleNamespace(leftBlinker=False),
    carrotMan=SimpleNamespace(
      activeCarrot=0,
      xTurnInfo=1,
      xDistToTurn=60,
      atcType="atc left",
      trafficState=0,
      desiredSpeed=45,
    ),
  )
  v_cruise, atc_active = planner._update_carrot_man(sm, 40.0, 60.0)
  assert v_cruise == 45.0
  assert atc_active is True


def test_maneuver_classifier_imminent_urban_atc_turn_without_wide_edge():
  from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type
  cs = SimpleNamespace(vEgo=26.0 / 3.6, aEgo=-0.5)
  side = SimpleNamespace(
    lane_available=False,
    edge_available=False,
    dist_to_edge_far=1.8,  # urban curb <= 4.0m
    lane_exist_count=SimpleNamespace(counter=0),
  )
  # Beyond 20m -> still waits for edge_far > 4.0
  assert classify_maneuver_type(2, cs, side, False, "turn right", "lane_change", atc_dist=30.0) == "lane_change"
  # Within 20m in outer turn lane at turn speed -> transitions directly to "turn"
  assert classify_maneuver_type(2, cs, side, False, "turn right", "lane_change", atc_dist=18.0) == "turn"
  # If another lane still exists on the turn side -> does not skip lane change
  side.lane_available = True
  assert classify_maneuver_type(2, cs, side, False, "turn right", "lane_change", atc_dist=18.0) == "lane_change"


def test_vehicle_bump_active_carrot_does_not_clobber_stock_navi_instruction(monkeypatch):
  from openpilot.selfdrive.carrot import carrot_serv
  from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _car_state

  values = {
    "AutoNaviSpeedBumpSpeed": 25, "AutoNaviSpeedBumpTime": 4,
    "AutoNaviSpeedBumpEndDistance": 200, "AutoNaviSpeedCtrlMode": 2,
    "AutoNaviSpeedCtrlEnd": 10, "AutoNaviSpeedDecelRate": 120,
    "AutoNaviRearCameraHoldDistance": 100, "AutoNaviSpeedSafetyFactor": 100,
    "AutoNaviCountDownMode": 0, "VehicleNaviCanControl": 1,
    "AutoTurnControl": 2,
    "AutoTurnControlSpeedTurn": 25, "AutoTurnControlTurnEnd": 5,
    "IsMetric": 1, "AutoRoadSpeedLimitOffset": -1,
  }

  class _Params:
    def __init__(self, *_args):
      pass
    def get(self, key):
      return str(values.get(key, 0))
    def get_int(self, key):
      return int(self.get(key))
    def get_float(self, key):
      return float(self.get(key))
    def get_bool(self, key):
      return bool(self.get_int(key))

  monkeypatch.setattr(carrot_serv, "Params", _Params)
  serv = carrot_serv.CarrotServ()
  monkeypatch.setattr(serv, "_update_carrot_navi", lambda _sm: False)
  monkeypatch.setattr(serv, "_update_gps", lambda *_args: 0.)

  cs = _car_state(speed_limit=50, distance=0, v_ego=30 / 3.6)
  cs.vehicleNaviActive = cs.vehicleNaviAvailable = True
  cs.speedBumpDistance = 20.0  # triggers self.active_carrot = 5 without external nav
  cs.vehicleNaviTurnInfo = 2
  cs.vehicleNaviTurnDistance = 80.0
  cs.vehicleNaviTurnDisplayType = 0x10

  class _SM(dict):
    alive = {"carState": True, "selfdriveState": True, "navInstruction": False}
    valid = {"carState": True, "selfdriveState": True, "navInstruction": False}

  sm = _SM(carState=cs, selfdriveState=SimpleNamespace(distanceTraveled=0.))
  sent = {}
  pm = SimpleNamespace(send=lambda name, msg: sent.update({name: msg}))
  serv.update_navi("", sm, pm, 200., [], [], 200., "gpsLocationExternal")
  assert not sent["carrotMan"].carrotMan.vehicleNaviAtcActive
  assert not sent["navInstructionCarrot"].valid
  assert sent["carrotMan"].carrotMan.activeCarrot == 5

  values["VehicleNaviRouteDrive"] = 1
  serv.update_navi("", sm, pm, 200., [], [], 200., "gpsLocationExternal")

  nic = sent["navInstructionCarrot"]
  assert sent["carrotMan"].carrotMan.activeCarrot == 5
  assert nic.valid
  assert nic.navInstructionCarrot.maneuverType == "turn"
  assert nic.navInstructionCarrot.maneuverModifier == "right"
  assert nic.navInstructionCarrot.maneuverDistance == pytest.approx(80.0)
  assert len(nic.navInstructionCarrot.allManeuvers) == 1

  values["VehicleNaviRouteDrive"] = 0
  serv.update_navi("", sm, pm, 200., [], [], 200., "gpsLocationExternal")
  assert not sent["carrotMan"].carrotMan.vehicleNaviAtcActive
  assert not sent["navInstructionCarrot"].valid
  assert sent["carrotMan"].carrotMan.activeCarrot == 5


def test_carplay_tmap_0x2a3_0x41_straight_and_0x93_0x95_ramps(monkeypatch):
  from opendbc.car.hyundai.carstate import CarState
  from openpilot.selfdrive.carrot import carrot_serv
  from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _car_state

  # Stock navi 0x41 (side_street=0) -> left fork (3)
  stock_41 = CarState._decode_vehicle_navi_tbt({
    "TBT_DISPLAY_TYPE": 0x41, "TBT_SIDE_STREET": 0x0000,
    "TBT_DISTANCE_TURN_POINT": 300, "TBT_SCALE": 0, "TBT_DIST_DECIMAL": 0,
  })
  assert stock_41["turn_info"] == 3

  # CarPlay TMap 0x41 (side_street=0xFFFF) -> straight NOO-only guidance (9), never left fork
  carplay_41 = CarState._decode_vehicle_navi_tbt({
    "TBT_DISPLAY_TYPE": 0x41, "TBT_SIDE_STREET": 0xFFFF,
    "TBT_DISTANCE_TURN_POINT": 2, "TBT_SCALE": 1, "TBT_DIST_DECIMAL": 4,
  })
  assert carplay_41["turn_info"] == 9
  assert carplay_41["dist_m"] == pytest.approx(2400.0)

  # CarPlay TMap 0x93 & 0x95 -> right IC/JC exit ramp (4)
  for code in (0x93, 0x95):
    dec = CarState._decode_vehicle_navi_tbt({
      "TBT_DISPLAY_TYPE": code, "TBT_SIDE_STREET": 0xFFFF,
      "TBT_DISTANCE_TURN_POINT": 120, "TBT_SCALE": 0, "TBT_DIST_DECIMAL": 0,
    })
    assert dec["turn_info"] == 4
    assert dec["step_m"] == 5.0
    assert carrot_serv.CarrotServ._vehicle_navi_tbt_maneuver(code, 4) == ("off ramp", "right")

  # Verify turn_info=9 keeps ATC off (xTurnInfo=-1) while still emitting continue/straight navInstructionCarrot
  values = {
    "AutoNaviSpeedBumpSpeed": 25, "AutoNaviSpeedBumpTime": 4,
    "AutoNaviSpeedBumpEndDistance": 200, "AutoNaviSpeedCtrlMode": 2,
    "AutoNaviSpeedCtrlEnd": 10, "AutoNaviSpeedDecelRate": 120,
    "AutoNaviRearCameraHoldDistance": 100, "AutoNaviSpeedSafetyFactor": 100,
    "AutoNaviCountDownMode": 0, "VehicleNaviCanControl": 1,
    "VehicleNaviRouteDrive": 1, "AutoTurnControl": 2,
    "AutoTurnControlSpeedTurn": 25, "AutoTurnControlTurnEnd": 5,
    "IsMetric": 1, "AutoRoadSpeedLimitOffset": -1,
  }
  class _Params:
    def __init__(self, *_args): pass
    def get(self, key): return str(values.get(key, 0))
    def get_int(self, key): return int(self.get(key))
    def get_float(self, key): return float(self.get(key))
    def get_bool(self, key): return bool(self.get_int(key))

  monkeypatch.setattr(carrot_serv, "Params", _Params)
  serv = carrot_serv.CarrotServ()
  monkeypatch.setattr(serv, "_update_carrot_navi", lambda _sm: False)
  monkeypatch.setattr(serv, "_update_gps", lambda *_args: 0.)

  cs = _car_state(speed_limit=80, distance=0, v_ego=75 / 3.6)
  cs.vehicleNaviActive = cs.vehicleNaviAvailable = True
  cs.vehicleNaviTurnInfo = 9
  cs.vehicleNaviTurnDistance = 1200.0
  cs.vehicleNaviTurnDisplayType = 0x41

  class _SM(dict):
    alive = {"carState": True, "selfdriveState": True, "navInstruction": False}
    valid = {"carState": True, "selfdriveState": True, "navInstruction": False}

  sm = _SM(carState=cs, selfdriveState=SimpleNamespace(distanceTraveled=0.))
  sent = {}
  pm = SimpleNamespace(send=lambda name, msg: sent.update({name: msg}))
  serv.update_navi("", sm, pm, 200., [], [], 200., "gpsLocationExternal")

  assert sent["carrotMan"].carrotMan.xTurnInfo == -1
  assert sent["carrotMan"].carrotMan.atcType == "none"
  assert serv.vehicle_navi_guidance is not None
  nic = sent["navInstructionCarrot"]
  assert nic.valid
  assert nic.navInstructionCarrot.maneuverType == "continue"
  assert nic.navInstructionCarrot.maneuverModifier == "straight"


def test_stock_navi_0x2a3_0xb7_straight_enables_noo_without_atc(monkeypatch):
  """Regression for 00000373--25..26 (2026-11-29 03:03): stock-navi highway straight 0xB7 (13.1 km)
  must emit turn_info=9, valid continue/straight navInstructionCarrot, and activate mapsd NOO
  while keeping ATC steering/decel off."""
  from opendbc.car.hyundai.carstate import CarState
  from openpilot.selfdrive.carrot import carrot_serv
  from openpilot.selfdrive.navigation.mapsd import stock_navi_map_active
  from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _car_state

  cs_can, parsers, _ = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  bus = parsers[Bus.pt].bus
  raw_b7 = bytes.fromhex("86d61d0000000000b70000000d00f11011000d002c010000")
  ret_can = _step(cs_can, parsers, 1.0, [(Bus.pt, (0x2A3, raw_b7, bus))], v_ego=100 / 3.6)
  assert ret_can.vehicleNaviTurnInfo == 9
  assert ret_can.vehicleNaviTurnDisplayType == 0xB7
  assert ret_can.vehicleNaviTurnDistance == pytest.approx(13100.0)

  values = {
    "AutoNaviSpeedBumpSpeed": 25, "AutoNaviSpeedBumpTime": 4,
    "AutoNaviSpeedBumpEndDistance": 200, "AutoNaviSpeedCtrlMode": 2,
    "AutoNaviSpeedCtrlEnd": 10, "AutoNaviSpeedDecelRate": 120,
    "AutoNaviRearCameraHoldDistance": 100, "AutoNaviSpeedSafetyFactor": 100,
    "AutoNaviCountDownMode": 0, "VehicleNaviCanControl": 1,
    "VehicleNaviRouteDrive": 1, "AutoTurnControl": 2,
    "AutoTurnControlSpeedTurn": 25, "AutoTurnControlTurnEnd": 5,
    "IsMetric": 1, "AutoRoadSpeedLimitOffset": -1,
  }
  class _Params:
    def __init__(self, *_args): pass
    def get(self, key): return str(values.get(key, 0))
    def get_int(self, key): return int(self.get(key))
    def get_float(self, key): return float(self.get(key))
    def get_bool(self, key): return bool(self.get_int(key))

  monkeypatch.setattr(carrot_serv, "Params", _Params)
  serv = carrot_serv.CarrotServ()
  monkeypatch.setattr(serv, "_update_carrot_navi", lambda _sm: False)
  monkeypatch.setattr(serv, "_update_gps", lambda *_args: 0.)

  cs = _car_state(speed_limit=100, distance=0, v_ego=100 / 3.6)
  cs.vehicleNaviActive = cs.vehicleNaviAvailable = True
  cs.vehicleNaviTurnInfo = ret_can.vehicleNaviTurnInfo
  cs.vehicleNaviTurnDistance = ret_can.vehicleNaviTurnDistance
  cs.vehicleNaviTurnDisplayType = ret_can.vehicleNaviTurnDisplayType

  class _SM(dict):
    alive = {"carState": True, "selfdriveState": True, "navInstruction": False, "carrotNavi": False}
    valid = {"carState": True, "selfdriveState": True, "navInstruction": False, "carrotNavi": False}

  sm = _SM(carState=cs, selfdriveState=SimpleNamespace(distanceTraveled=0.))
  sent = {}
  pm = SimpleNamespace(send=lambda name, msg: sent.update({name: msg}))
  serv.update_navi("", sm, pm, 200., [], [], 200., "gpsLocationExternal")

  cm_msg = sent["carrotMan"].carrotMan
  nic = sent["navInstructionCarrot"]
  assert cm_msg.xTurnInfo == -1
  assert cm_msg.atcType == "none"
  assert serv.vehicle_navi_guidance is not None
  assert nic.valid
  assert nic.navInstructionCarrot.maneuverType == "continue"
  assert nic.navInstructionCarrot.maneuverModifier == "straight"
  assert nic.navInstructionCarrot.maneuverDistance == pytest.approx(13100.0)

  # Confirm mapsd enables local Mapbox NOO rendering for stock-navi straight 0xB7.
  sm_map = _SM(carrotMan=cm_msg, carState=cs)
  sm_map.valid = {"carrotMan": True, "carState": True, "carrotNavi": False}
  sm_map.alive = {"carrotMan": True, "carState": True, "carrotNavi": False}
  assert stock_navi_map_active(sm_map, route_id=12345, tracker=None, fresh_tbt=True, enabled=True)


def test_ev4_098_ramp_tbt_auto_arm_suppression_and_6s_hold(monkeypatch):
  CS, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4, can_control=1, ramp_control=True)
  bus = parsers[Bus.pt].bus
  seg_frame = (Bus.pt, packer.make_can_msg("CANFD_NAVI_SEGMENT_099", bus, _segment_values(calc_route=0, path_idx=8)))
  hda_fork = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1, "Frwinfo": 3}))
  hda_ramp_fork = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 2, "Frwinfo": 3}))
  hda_ramp_clear = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 2, "Frwinfo": 0}))
  hda_clear = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1, "Frwinfo": 0}))
  hda_local = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 0, "Frwinfo": 0}))
  ramp_curve = (Bus.pt, packer.make_can_msg("CANFD_NAVI_RAMP_098", bus, {
    "PROSHORT_OFFSET": 400, "PROSHORT_PATH_INDEX": 9, "PROSHORT_DISTANCE": 5,
    "PROSHORT_VALUE_0": 521, "PROSHORT_VALUE_1": 0, "PROSHORT_PROFILE_TYPE": 1,
  }))
  stub_right = (Bus.pt, packer.make_can_msg("CANFD_NAVI_STUB_09A", bus, {
    "STUB_OFFSET": 350, "STUB_PATH_INDEX": 8, "STUB_BRANCH_TYPE": 0x49, "STUB_TURN_ANGLE": 16.875,
  }))
  tbt_straight = (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 1, "TBT_DISPLAY_TYPE": 0x41, "TBT_SIDE_STREET": 0xFFFF,
    "TBT_DISTANCE_TURN_POINT": 1, "TBT_SCALE": 1, "TBT_DIST_DECIMAL": 2,
  }))
  tbt_left_city = (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 2, "TBT_DISPLAY_TYPE": 0x46, "TBT_SIDE_STREET": 0x0000,
    "TBT_DISTANCE_TURN_POINT": 65, "TBT_SCALE": 0, "TBT_DIST_DECIMAL": 0,
  }))
  tbt_exit_far = (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 3, "TBT_DISPLAY_TYPE": 0x42, "TBT_SIDE_STREET": 0x0000,
    "TBT_DISTANCE_TURN_POINT": 700, "TBT_SCALE": 0, "TBT_DIST_DECIMAL": 0,
  }))
  tbt_exit_right = (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 4, "TBT_DISPLAY_TYPE": 0x93, "TBT_SIDE_STREET": 0xFFFF,
    "TBT_DISTANCE_TURN_POINT": 250, "TBT_SCALE": 0, "TBT_DIST_DECIMAL": 0,
  }))
  tbt_no_route = (Bus.pt, CANPacker(hyundai_carstate.CANFD_NAVI_TBT_DBC).make_can_msg(hyundai_carstate.CANFD_NAVI_TBT_MSG, bus, {
    "ALIVE_COUNTER": 5, "TBT_DISPLAY_TYPE": 0x08, "TBT_SIDE_STREET": 0x0000,
    "TBT_DISTANCE_TURN_POINT": 0xFFFF, "TBT_SCALE": 0, "TBT_DIST_DECIMAL": 0,
  }))

  # 1. Active 0x2A3 TBT straight (CarPlay 0x41 -> turn_info=9) suppresses right lane-change blinker false trigger.
  ret = _step(CS, parsers, 1.0, [seg_frame, hda_fork, ramp_curve, stub_right, tbt_straight], v_ego=20.0, right_blinker=True)
  assert ret.vehicleNaviTurnInfo == 9
  assert ret.vehicleNaviCurveIsRamp is False
  assert ret.vehicleNaviCurveSpeed == 0.0

  # 2. Active 0x2A3 TBT non-exit (city left 0x46 @ 65m, or far exit > 500m) also suppresses right blinker.
  ret = _step(CS, parsers, 1.5, [hda_fork, tbt_left_city], v_ego=20.0, right_blinker=True)
  assert ret.vehicleNaviCurveIsRamp is False
  ret = _step(CS, parsers, 2.0, [hda_fork, tbt_exit_far], v_ego=20.0, right_blinker=True)
  assert ret.vehicleNaviCurveIsRamp is False

  # 3. Matching 0x2A3 TBT right exit within 500m arms 0x098 automatically with NO blinker!
  ret = _step(CS, parsers, 2.5, [hda_fork, tbt_exit_right], v_ego=20.0, right_blinker=False)
  assert ret.vehicleNaviTurnInfo == 4
  assert ret.vehicleNaviCurveIsRamp is True
  assert ret.vehicleNaviCurveSpeed > 0.0

  # The same confirmed exit survives loss of Frwinfo during an opposite blinker.
  ret = _step(CS, parsers, 3.0, [hda_clear, tbt_exit_right], v_ego=20.0, left_blinker=True)
  assert ret.vehicleNaviTurnInfo == 4
  assert ret.vehicleNaviCurveIsRamp is True

  # 4. At ramp entry, Frwinfo drops (3 -> 0) and 0x2A3 advances to next straight maneuver: 6s hold bridges cleanly.
  ret = _step(CS, parsers, 5.5, [hda_clear, tbt_straight], v_ego=20.0, right_blinker=False)
  assert ret.vehicleNaviCurveIsRamp is True
  ret = _step(CS, parsers, 8.4, [hda_clear, tbt_straight], v_ego=20.0, right_blinker=False)
  assert ret.vehicleNaviCurveIsRamp is True
  # After 6s hold expires (2.5 + 6.0 = 8.5s), drops cleanly.
  ret = _step(CS, parsers, 8.6, [hda_clear, tbt_straight], v_ego=20.0, right_blinker=False)
  assert ret.vehicleNaviCurveIsRamp is False

  # 5. Free driving needs a ramp link before a blinker can arm the profile.
  ret = _step(CS, parsers, 10.0, [hda_fork, tbt_no_route], v_ego=20.0, right_blinker=True)
  assert ret.vehicleNaviCurveIsRamp is False
  ret = _step(CS, parsers, 10.1, [hda_ramp_fork, tbt_no_route], v_ego=20.0, right_blinker=True)
  assert ret.vehicleNaviCurveIsRamp is True
  ret = _step(CS, parsers, 13.0, [hda_ramp_clear, tbt_no_route], v_ego=20.0, right_blinker=False)
  assert ret.vehicleNaviCurveIsRamp is True
  # Opposite blinker immediately cancels hold.
  ret = _step(CS, parsers, 13.5, [hda_ramp_clear, tbt_no_route], v_ego=20.0, left_blinker=True)
  assert ret.vehicleNaviCurveIsRamp is False

  # 6. Re-arm and verify hazards or leaving controlled-access road cancels hold immediately.
  assert _step(CS, parsers, 14.0, [hda_ramp_fork, tbt_no_route], v_ego=20.0, right_blinker=True).vehicleNaviCurveIsRamp is True
  assert _step(CS, parsers, 14.5, [hda_clear, tbt_no_route], v_ego=20.0, left_blinker=True, right_blinker=True).vehicleNaviCurveIsRamp is False
  assert _step(CS, parsers, 15.0, [hda_ramp_fork, tbt_no_route], v_ego=20.0, right_blinker=True).vehicleNaviCurveIsRamp is True
  assert _step(CS, parsers, 15.5, [hda_local, tbt_no_route], v_ego=20.0).vehicleNaviCurveIsRamp is False
  assert _step(CS, parsers, 16.0, [hda_clear, tbt_no_route], v_ego=20.0).vehicleNaviCurveIsRamp is False


def test_ev4_093_ignores_branch_path_9_camera_alongside_mainline_path_8_camera(monkeypatch):
  CS, parsers, packer = _make_hyundai_state(monkeypatch, CAR.KIA_EV4, can_control=1)
  bus = parsers[Bus.pt].bus
  hda = (Bus.pt, packer.make_can_msg("CANFD_HDA_INFO_364", bus, {"LinkClass": 1, "SPEED_LIMIT": 90, "MapSource": 1}))
  seg = (Bus.pt, packer.make_can_msg("CANFD_NAVI_SEGMENT_099", bus, _segment_values(calc_route=0, path_idx=8)))
  # Real EV4 00000371--4 t=294.66 0x093 frame:
  #   slot 0: path_index=8 (mainline), 90 km/h @ 815m
  #   slot 1: path_index=9 (off-ramp branch), 40 km/h @ 810m
  raw_093 = bytes.fromhex("cdb82effffffffff320100002fe3081c920000002ae30904")
  ret = _step(CS, parsers, 1.0, [hda, seg, (Bus.pt, (0x093, raw_093, bus))], v_ego=26.5)

  cameras = [e for e in CS.vehicleNaviEvents if e["type"] == "camera"]
  assert len(cameras) == 1
  assert cameras[0]["speed"] == 90
  assert cameras[0]["target"] - CS.totalDistance == pytest.approx(815.0)
  assert ret.speedLimit == pytest.approx(90.0)
  assert CS.vehicleNaviCameraTarget - CS.totalDistance == pytest.approx(815.0)

  # Even before 0x099 is received, EV4 must reject path_index=9 branch cameras
  CS2, parsers2, packer2 = _make_hyundai_state(monkeypatch, CAR.KIA_EV4, can_control=1)
  bus2 = parsers2[Bus.pt].bus
  hda2 = (Bus.pt, packer2.make_can_msg("CANFD_HDA_INFO_364", bus2, {"LinkClass": 1, "SPEED_LIMIT": 90, "MapSource": 1}))
  ret2 = _step(CS2, parsers2, 1.0, [hda2, (Bus.pt, (0x093, raw_093, bus2))], v_ego=26.5)
  cameras2 = [e for e in CS2.vehicleNaviEvents if e["type"] == "camera"]
  assert len(cameras2) == 1
  assert cameras2[0]["speed"] == 90
  assert ret2.speedLimit == pytest.approx(90.0)
  assert CS2.vehicleNaviCameraTarget - CS2.totalDistance == pytest.approx(815.0)


@pytest.mark.parametrize(
  ("radius_m", "expected_kph"),
  (
    (800.0, 150.0),
    (440.0, 100.0),
    (190.0, 70.0),
    (135.0, 60.0),
    (85.0, 50.0),
    (55.0, 40.0),
    (30.0, 15.0),
    (25.0, 5.0),
  ),
)
def test_vnavi_curve_reference_speed_matches_external_navi_lookup(radius_m, expected_kph):
  assert CarState._vehicle_navi_curve_reference_speed(1.0 / radius_m) == pytest.approx(expected_kph)
  assert CarState._vehicle_navi_curve_reference_speed(-1.0 / radius_m) == pytest.approx(expected_kph)


def test_carplay_tmap_0x42_decodes_slight_right_on_surface_roads_and_fork_on_highway():
  vals = {"TBT_DISPLAY_TYPE": 0x42, "TBT_SIDE_STREET": 0xFFFF, "TBT_DISTANCE_TURN_POINT": 180, "TBT_SCALE": 0}
  assert CarState._decode_vehicle_navi_tbt(vals, link_class=0)["turn_info"] == 2   # 3c8 s23/s25 surface road
  assert CarState._decode_vehicle_navi_tbt(vals, link_class=1)["turn_info"] == 4   # highway
  assert CarState._decode_vehicle_navi_tbt(vals, link_class=2)["turn_info"] == 4   # 3c7 s47 IC link
  # Stock navi 0x42 keeps fork right (4) regardless of link_class.
  stock_vals = {**vals, "TBT_SIDE_STREET": 0}
  assert CarState._decode_vehicle_navi_tbt(stock_vals, link_class=0)["turn_info"] == 4


def test_ev4_exit_points_keep_branch_position_next_to_taper(monkeypatch):
  # Manjong JCT (000003d0 20:24): the earlier exit's stub sits 286 m past its taper start. The merged junction
  # list folds the stub into the taper; the exit point list must keep both positions.
  cs, _, _ = _make_hyundai_state(monkeypatch, CAR.KIA_EV4)
  cs.totalDistance = 1000.0
  taper = {"offset": 1300, "path_index": 0, "type": 1, "length": 154.0, "lane": 3, "side": 0, "source": "taper"}
  stub = {"offset": 1586, "path_index": 0, "type": 1, "length": 0.0, "lane": 0, "side": 2, "source": "stub"}
  merge = {**stub, "offset": 1700, "type": 2}
  for junction in (taper, stub, merge, {**stub, "offset": 1590}):
    cs._add_vehicle_navi_junction(junction)
  assert len([j for j in cs.vehicleNaviJunctions if j["type"] == 1]) == 1   # merged list unchanged
  ret = _curve_ret()
  cs._update_vehicle_navi_junction_output(ret, 1, 0, True)
  assert [(p["source"], p["side"], round(p["distance"]), p["length"]) for p in ret.vehicleNaviExitPoints] == \
         [(2, 0, 1300, 154.0), (1, 2, 1590, 0.0)]
  cs.totalDistance = 2700.0   # stub passed by more than 60 m, taper long gone
  ret = _curve_ret()
  cs._update_vehicle_navi_junction_output(ret, 1, 0, True)
  assert ret.vehicleNaviExitPoints == []
