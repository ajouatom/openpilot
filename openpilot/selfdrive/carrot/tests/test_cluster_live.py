from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest


CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

from cluster_live import (
  LIVE_SERVICES_BASE,
  OpenpilotLiveSource,
  deceleration_source_presentation,
  deceleration_source_display_label,
  live_route_parser,
  standby_state,
)
import cluster_live
from cluster_models import ClusterAlert


@pytest.mark.parametrize(
  ("source", "expected"),
  (
    ("cam", "cam"),
    ("hda", "cam"),
    ("hda_section", "section"),
    ("hda_bump", "bump"),
    ("hda_curve", "curve"),
    ("hda_ramp", "ramp"),
    ("curve:v", "curve"),
    ("ramp:v", "ramp"),
    ("school", "school"),
    ("route", "route"),
    ("vturn", "vturn"),
    ("model", "model"),
    ("atc", "turn"),
    ("section", "section"),
    ("longsource:c", "longsour"),
    ("custom-source", "custom-s"),
    (None, "apply"),
  ),
)
def test_deceleration_source_display_label(source, expected) -> None:
  assert deceleration_source_display_label(source) == expected


@pytest.mark.parametrize(
  ("desired_source", "expected_label", "expected_mode"),
  (
    ("cam", "cam", 4),
    ("hda", "cam", 3),
    ("hda_section", "section", 3),
    ("hda_bump", "bump", 3),
    ("hda_curve", "curve", 3),
    ("hda_ramp", "ramp", 3),
    ("curve:v", "curve", 3),
    ("ramp:v", "ramp", 3),
    ("school", "school", 3),
    ("route", "route", 4),
    ("model", "model", 2),
  ),
)
def test_live_deceleration_override_presents_navigation_origin(desired_source, expected_label, expected_mode) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  carrot_man = SimpleNamespace(activeCarrot=3, desiredSpeed=55.0, desiredSource=desired_source)
  source._service_data = lambda service: carrot_man if service == "carrotMan" else None
  source._service_alive = lambda _service: False
  state = replace(standby_state(), cruise_kph=100, cruise_display_state="engaged")

  decorated = source._with_live_hud_state(state)

  assert decorated.cruise_override_kph == 55.0
  assert decorated.cruise_override_label == expected_label
  assert decorated.cruise_override_color_mode == expected_mode


@pytest.mark.parametrize(("reason", "turn", "label", "mode"), (
  ("atc", 1, "turn", 4), ("atc", 2, "turn", 4), ("atc", 3, "fork", 4), ("hda_atc", 4, "fork", 3),
  ("hda_atc", 7, "uturn", 3), ("atc", 8, "atc", 4), ("atc2", 7, "atc2", 4),
  ("vturn", 1, "vturn", 2), ("model", 3, "model", 2), ("route", 4, "route", 4),
  ("hda_curve", 7, "curve", 3), ("hda_ramp", 1, "ramp", 3), ("turn:v", 3, "turn", 3),
))
def test_usb_hud_shows_only_fresh_winning_maneuver(monkeypatch, reason, turn, label, mode):
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  cm = SimpleNamespace(desiredSource=reason, desiredSpeed=42, xTurnInfo=turn, atcType="none")
  source._service_data = lambda service: cm if service == "carrotMan" else None
  source.sm = SimpleNamespace(recv_time={"carrotMan": 10.0})
  state = replace(standby_state(), cruise_kph=80, cruise_display_state="engaged")
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 10.999)
  hud = source._with_live_hud_state(state)
  assert (hud.cruise_override_label, hud.cruise_override_color_mode, hud.cruise_override_kph) == (label, mode, 42)
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 11.0)
  hud = source._with_live_hud_state(state)
  assert hud.cruise_override_label is None and hud.cruise_override_kph is None
  cm.desiredSource = "cam"
  assert source._with_live_hud_state(state).cruise_override_label == "cam"


def test_live_hud_reads_active_egpu_param(monkeypatch) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  source.params = SimpleNamespace(get_bool=lambda key: key == "UsbGpuActive")
  source._service_data = lambda _service: None
  source._service_alive = lambda _service: False
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 100.0)

  decorated = source._with_live_hud_state(standby_state())

  assert decorated.egpu_active


def test_vehicle_navigation_deceleration_presents_actual_reason() -> None:
  assert deceleration_source_presentation("hda") == ("cam", 3)
  assert deceleration_source_presentation("hda_section") == ("section", 3)
  assert deceleration_source_presentation("hda_bump") == ("bump", 3)
  assert deceleration_source_presentation("school") == ("school", 3)


def test_vehicle_navigation_availability_does_not_force_speed_with_cruise_off() -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  carrot_man = SimpleNamespace(
    activeCarrot=0,
    desiredSpeed=250.0,
    desiredSource="none",
    vehicleNaviActive=True,
    vehicleNaviSpeed=105,
    vehicleNaviAvailable=True,
  )
  source._service_data = lambda service: carrot_man if service == "carrotMan" else None
  source._service_alive = lambda _service: False
  source._service_valid = lambda _service: False

  decorated = source._with_live_hud_state(standby_state())

  assert decorated.cruise_display_state == "off"
  assert decorated.cruise_override_kph is None
  assert decorated.cruise_override_label is None
  assert decorated.cruise_override_color_mode == 0
  assert decorated.vehicle_navi_available


def test_external_navigation_deceleration_presents_actual_reason() -> None:
  assert deceleration_source_presentation("cam") == ("cam", 4)
  assert deceleration_source_presentation("bump") == ("bump", 4)
  assert deceleration_source_presentation("route") == ("route", 4)


@pytest.mark.parametrize(
  ("active_carrot", "desired_source", "legacy_remote", "carrot_navi_connected", "expected"),
  (
    (5, "hda_bump", "", False, False),
    (6, "school", "", False, False),
    (3, "cam", "", False, False),
    (0, "none", "192.168.0.2", False, True),
    (5, "hda_bump", "192.168.0.2", False, True),
    (0, "none", "", True, True),
  ),
)
def test_external_navigation_connection_does_not_follow_speed_control_state(
  active_carrot, desired_source, legacy_remote, carrot_navi_connected, expected,
) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  carrot_man = SimpleNamespace(
    activeCarrot=active_carrot,
    desiredSpeed=55.0,
    desiredSource=desired_source,
    remote=legacy_remote,
  )
  carrot_navi = SimpleNamespace(connected=carrot_navi_connected)
  source._service_data = lambda service: carrot_man if service == "carrotMan" else carrot_navi if service == "carrotNavi" else None
  source._service_alive = lambda service: carrot_navi_connected if service == "carrotNavi" else False
  source._service_valid = lambda service: carrot_navi_connected if service == "carrotNavi" else False

  decorated = source._with_live_hud_state(replace(standby_state(), cruise_kph=100, cruise_display_state="engaged"))

  assert decorated.external_nav_active is expected


@pytest.mark.parametrize(
  ("alive", "valid", "expected"),
  ((True, True, 2), (True, False, None), (False, True, None), (False, False, None)),
)
def test_live_driving_mode_requires_alive_valid_longitudinal_plan(alive, valid, expected) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  source._service_data = lambda _service: None
  source._service_alive = lambda service: alive if service == "longitudinalPlan" else False
  source._service_valid = lambda service: valid if service == "longitudinalPlan" else True

  decorated = source._with_live_hud_state(replace(standby_state(), driving_mode=2))

  assert decorated.driving_mode == expected


def test_usb_carrot_status_uses_live_controls_even_without_plan():
  from openpilot.selfdrive.car.parallax_auto import OFF, READY, REQUESTS

  class SM(dict):
    pass

  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  cs = SimpleNamespace(parallaxAutoState=READY, carrotCruise=0, softHoldActive=False, brakeHoldActive=False)
  actuators = SimpleNamespace(parallaxActive=True)
  sm = source.sm = SM(carState=cs, carControl=SimpleNamespace(actuators=actuators))
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = sm.valid.copy()

  def color():
    return source._with_live_hud_state(standby_state()).carrot_cruise_color

  gray, green = (180, 180, 180, 230), (0, 255, 0, 230)
  assert color() == gray
  for section in REQUESTS:
    cs.parallaxAutoState = section
    assert color() == green
    actuators.parallaxActive = False
    assert color() == gray
    actuators.parallaxActive = True
    for flags in (sm.alive, sm.valid):
      flags["carControl"] = False
      assert color() == gray
      flags["carControl"] = True
      flags["carState"] = False
      assert color() is None
      flags["carState"] = True
  cs.carrotCruise = 1
  cs.parallaxAutoState = OFF
  assert color() is None
  cs.parallaxAutoState = 0
  assert color() == green
  cs.softHoldActive = True
  assert color() is None


def test_live_cluster_subscribes_only_to_the_c3_gps_fix_source() -> None:
  assert "livePose" in LIVE_SERVICES_BASE
  assert "gpsLocationExternal" in LIVE_SERVICES_BASE
  assert "gpsLocation" not in LIVE_SERVICES_BASE


@pytest.mark.parametrize(("network", "strength", "kind", "dots"), [
  ("wifi", "great", "Wi-Fi", 5), ("wifi", "good", "Wi-Fi", 4), ("wifi", "moderate", "Wi-Fi", 3),
  ("wifi", "poor", "Wi-Fi", 2), ("wifi", "unknown", "Wi-Fi", 0), ("none", "unknown", "OFF", 0),
  ("cell4G", "good", "4G", 4), ("cell5G", "great", "5G", 5), ("ethernet", "unknown", "LAN", 0),
  ("unexpected", "unknown", "?", 0),
])
def test_usb_link_status_is_independent_of_phone_position_and_ip(network, strength, kind, dots):
  source = object.__new__(OpenpilotLiveSource)
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  data = {
    "deviceState": SimpleNamespace(networkType=network, networkStrength=strength),
    "gpsLocationExternal": SimpleNamespace(hasFix=False),
    "carrotMan": SimpleNamespace(activeCarrot=2, externalRouteActive=True, vehicleNaviAvailable=True),
    "carrotNavi": SimpleNamespace(connected=True, vehicle=SimpleNamespace(virtualGps=False, latitude=37., longitude=127.)),
  }
  source._service_data = data.get
  source.sm = SimpleNamespace(alive=dict.fromkeys(data, True), valid=dict.fromkeys(data, True))
  state = replace(standby_state(), network_connected=True)
  hud = source._with_live_hud_state(state)
  assert (hud.network_type, hud.network_strength) == (kind, dots)
  assert hud.external_nav_active and hud.vehicle_navi_available and not hud.gps_fix
  assert hud.external_route_active and hud.active_carrot == 2
  data["gpsLocationExternal"].hasFix = True
  data["carrotMan"].activeCarrot = 1
  data["carrotMan"].externalRouteActive = False
  hud = source._with_live_hud_state(state)
  assert hud.gps_fix and not hud.external_route_active and hud.active_carrot == 1
  for flags in (source.sm.alive, source.sm.valid):
    flags.update(dict.fromkeys(data, False))
    hud = source._with_live_hud_state(state)
    assert not hud.gps_fix and not hud.external_route_active and not hud.active_carrot
    assert (hud.network_type, hud.network_strength) == ("?", 0)
    flags.update(dict.fromkeys(data, True))


def test_live_cluster_uses_authoritative_recorded_cutin_without_recomputation() -> None:
  parser = live_route_parser()

  def fail_if_called(*_args) -> None:
    raise AssertionError("live cluster must not recompute CUT-IN from liveTracks")

  parser._update_offline_cutin = fail_if_called
  parser._update_live_tracks(SimpleNamespace(points=()), 1.0)

  assert not parser.recompute_cutins


def test_live_onroad_state_is_unknown_until_device_state_is_alive() -> None:
  source = object.__new__(OpenpilotLiveSource)
  device_state = SimpleNamespace(started=False)
  source._service_alive = lambda _service: False
  source._service_data = lambda _service: device_state
  assert source.onroad_state() is None

  source._service_alive = lambda service: service == "deviceState"
  assert source.onroad_state() is False
  device_state.started = True
  assert source.onroad_state() is True


def test_cached_calibration_is_loaded_for_installation_angle() -> None:
  calibration = SimpleNamespace(rpyCalib=(0.0, 0.02, -0.01))
  event = SimpleNamespace(valid=True, liveCalibration=calibration)
  calls = []
  source = object.__new__(OpenpilotLiveSource)
  source.params = SimpleNamespace(get=lambda key: b"calibration" if key == "CalibrationParams" else None)
  source.log = SimpleNamespace(Event=object())
  source.messaging = SimpleNamespace(log_from_bytes=lambda payload, schema: event)
  source.parser = SimpleNamespace(
    _update_live_calibration=lambda value, valid: calls.append((value, valid)),
  )

  source._load_cached_calibration()

  assert calls == [(calibration, True)]


def test_live_alert_reports_selfdrive_timeout_like_device_ui(monkeypatch) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._alert_onroad = True
  source._alert_onroad_started_t = 80.0
  source._selfdrive_seen_onroad = True
  source.sm = SimpleNamespace(recv_time={"selfdriveState": 94.0})
  source._service_updated = lambda _service: False
  source._service_data = lambda _service: SimpleNamespace(enabled=True)
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 100.0)

  alert = source._live_cluster_alert(None, True)

  assert alert == ClusterAlert(
    "TAKE CONTROL IMMEDIATELY",
    "System Unresponsive",
    size=3,
    status=2,
    alert_type="clusterSelfdriveTimeout",
  )


def test_live_alert_reports_startup_wait_after_five_seconds(monkeypatch) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._alert_onroad = True
  source._alert_onroad_started_t = 90.0
  source._selfdrive_seen_onroad = False
  source.sm = SimpleNamespace(recv_time={})
  source._service_updated = lambda _service: False
  monkeypatch.setattr(cluster_live.time, "monotonic", lambda: 100.0)

  alert = source._live_cluster_alert(None, True)

  assert alert == ClusterAlert(
    "openpilot Unavailable",
    "Waiting to start",
    size=2,
    status=0,
    alert_type="clusterSelfdriveStartup",
  )


@pytest.mark.parametrize(
  ("curve_speed", "is_ramp", "jtype", "jside", "jdist", "external", "exp_speed", "exp_ramp", "exp_badge"),
  (
    (85.4, False, 1, 2, 220, False, 85.4, False, "FORK -> 220m"),
    (62.0, True, 2, 1, 0, False, 62.0, True, "<- MERGE NOW"),
    (250.0, False, 0, 0, 0, False, None, False, ""),
    (0.0, False, 0, 0, 0, False, None, False, ""),
    (75.0, True, 1, 2, 150, True, None, False, ""),
  ),
)
def test_live_hud_exposes_conditional_vehicle_curve_ramp_and_junction(
  curve_speed, is_ramp, jtype, jside, jdist, external, exp_speed, exp_ramp, exp_badge,
) -> None:
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel = 3.0
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _now: None
  carrot_man = SimpleNamespace(
    remote="192.168.1.2" if external else "",
    vehicleNaviCurveCurrentSpeed=curve_speed,
    vehicleNaviCurveIsRamp=is_ramp,
    vehicleNaviJunctionType=jtype,
    vehicleNaviJunctionSide=jside,
    vehicleNaviJunctionDistance=jdist,
  )
  source._service_data = lambda service: carrot_man if service == "carrotMan" else None
  source._service_alive = lambda _service: False

  decorated = source._with_live_hud_state(standby_state())

  assert decorated.vehicle_navi_curve_speed_kph == exp_speed
  assert decorated.vehicle_navi_curve_is_ramp == exp_ramp
  assert decorated.vehicle_navi_junction_badge == exp_badge


def test_carrot_plus_requires_live_lateral_acceptance():
  from types import SimpleNamespace
  from openpilot.selfdrive.carrot.cruise_display import carrot_cruise_label, SECTION

  class Stream(dict):
    pass

  assert carrot_cruise_label(SimpleNamespace()) == "Carrot"
  sm = Stream(carState=SimpleNamespace(parallaxAutoState=SECTION),
              carControl=SimpleNamespace(latActive=True, actuators=SimpleNamespace(parallaxActive=True)),
              controlsState=SimpleNamespace(parallaxSteeringActive=True))
  sm.valid, sm.alive = dict.fromkeys(sm, True), dict.fromkeys(sm, True)
  assert carrot_cruise_label(sm) == "Carrot+"
  sm.alive["controlsState"] = False
  assert carrot_cruise_label(sm) == "Carrot"


def test_corner_warning_requires_fresh_drive_inputs_and_supports_old_messages():
  class SM(dict):
    pass

  source = object.__new__(OpenpilotLiveSource)
  sm = source.sm = SM(carState=SimpleNamespace(gearShifter="drive"), modelV2=SimpleNamespace(meta=SimpleNamespace()),
                      radarState=SimpleNamespace())
  sm.alive = dict.fromkeys(sm, True)
  sm.valid = dict.fromkeys(sm, True)
  sm.recv_time = dict.fromkeys(sm, 10.0)
  sm.logMonoTime = dict.fromkeys(sm, 10_000_000_000)
  assert source._corner_blocked(10.1) == (False, False)
  sm["modelV2"].meta.cornerBlockedRight = True
  assert source._corner_blocked(10.1) == (False, True)
  for service in sm:
    for field, stale in ((sm.valid, False), (sm.alive, False), (sm.recv_time, 9.0), (sm.logMonoTime, 9_000_000_000)):
      old = field[service]
      field[service] = stale
      assert source._corner_blocked(10.1) == (False, False)
      field[service] = old
  for gear in ("park", "reverse", "neutral"):
    sm["carState"].gearShifter = gear
    assert source._corner_blocked(10.1) == (False, False)


@pytest.mark.parametrize("kind", [0, 1, 7, 8, 75, 76])
def test_usb_camera_uses_posted_limit_even_with_cruise_off(kind):
  source = object.__new__(OpenpilotLiveSource)
  source._max_lateral_accel, source._energy_gauge_label = 3., "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda _: None
  cm = SimpleNamespace(activeCarrot=3, xSpdType=kind, xSpdLimit=96, xSpdPostedKph=90, xSpdDist=350)
  car = SimpleNamespace(speedLimit=80, speedLimitDistance=120.)
  source._service_data = {"carState": car, "carrotMan": cm}.get
  source._service_alive = source._service_valid = lambda key: key in ("carrotMan", "carState")
  state = replace(standby_state(), speed_limit_kph=100, speed_limit_source="v")
  hud = source._with_live_hud_state(state)
  assert hud.speed_camera == (90, 350) and hud.cruise_override_kph is None
  del cm.xSpdPostedKph
  assert source._with_live_hud_state(state).speed_camera == (None, 350)
  cm.xSpdDist = 0
  hud = source._with_live_hud_state(state)
  assert hud.speed_camera is None and hud.speed_limit_kph == 100
  cm.activeCarrot = 0
  assert source._with_live_hud_state(state).speed_camera == (80, 120)
  source._service_valid = lambda _: False
  assert source._with_live_hud_state(state).speed_camera is None


@pytest.mark.parametrize("kind", [-1, 2, 3, 4, 6, 22, 100])
def test_usb_camera_excludes_other_events(kind):
  cm = SimpleNamespace(activeCarrot=3, xSpdType=kind, xSpdDist=250, xSpdLimit=55)
  assert cluster_live.speed_camera_info(None, cm, None, True) is None


def test_usb_camera_pairs_are_not_mixed_between_sources():
  from cluster_models import NaviItemMeta, NaviLiveState, NaviSpeedInfo
  from cluster_navi import fresh_carrot_navi
  car = SimpleNamespace(speedLimit=30, speedLimitDistance=45, schoolZoneActive=True)
  assert cluster_live.speed_camera_info(car, None, None, False) is None
  car.schoolZoneActive, car.vehicleNaviSectionActive = False, True
  assert cluster_live.speed_camera_info(car, None, None, False) is None
  speed = NaviSpeedInfo(NaviItemMeta(1, 1, 10.), 105., 100, 1, 350, 90, 75, 240, 80)
  nav = NaviLiveState(1, 'test', speed=speed)
  assert cluster_live.speed_camera_info(car, None, nav, True) == (80, 240)
  assert cluster_live.speed_camera_info(car, None, replace(nav, speed=replace(speed, secondary_sdi_type=22)), True) == (90, 350)
  assert cluster_live.speed_camera_info(car, None, replace(nav, speed=replace(speed, section_active=True)), True) is None
  expired, _ = fresh_carrot_navi(nav, 18.)
  assert cluster_live.speed_camera_info(car, None, expired, True) is None

def test_path_slowdown_needs_fresh_active_longitudinal_control_and_the_2_5_second_sample(monkeypatch):
  source = OpenpilotLiveSource.__new__(OpenpilotLiveSource)
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda now: None
  monkeypatch.setattr(cluster_live, "time", SimpleNamespace(monotonic=lambda: 10.))

  class SM(dict):
    pass

  car = SimpleNamespace(vEgo=20., brakeHoldActive=False, softHoldActive=False, carrotCruise=True)
  plan = SimpleNamespace(desiredDistance=36.5, hasLead=False, speeds=[20.] * 16 + [15., 1.])
  source.sm = sm = SM(carControl=SimpleNamespace(longActive=True), carState=car, longitudinalPlan=plan)
  sm["deviceState"] = SimpleNamespace(started=True)
  sm.logMonoTime = {}
  sm.recv_time = dict.fromkeys(sm, 9.95)
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  state = replace(standby_state(), longitudinal_desired_distance_m=99.)

  def hud():
    result = source._with_live_hud_state(state)
    return result.path_slowdown_kph, result.longitudinal_desired_distance_m

  assert hud() == (18., 36.5)
  for name in ("carState", "carControl", "longitudinalPlan"):
    for values, bad in ((sm.valid, False), (sm.alive, False), (sm.recv_time, 9.), (sm.recv_time, 11.)):
      old, values[name] = values[name], bad
      assert hud() == (None, None)
      values[name] = old
  sm["carControl"].longActive = False
  assert hud() == (None, None)
  sm["carControl"].longActive = True
  car.vEgo = 2.5
  assert hud() == (None, 36.5)
  car.vEgo = 20.
  for speeds in ([], [1.] * 16, [float("nan")] * 17):
    plan.speeds = speeds
    assert hud() == (None, 36.5)
  car.vEgo, plan.desiredDistance = 0., 6.3
  assert hud() == (None, 6.3)
  sm["deviceState"].started = False
  assert hud() == (None, None)
  sm["deviceState"].started = True
  del plan.desiredDistance
  assert hud() == (None, None)


def test_usb_temperature_color_requires_a_current_device_sample():
  source = object.__new__(OpenpilotLiveSource)
  source.parser = live_route_parser()
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda now: None
  data = {"deviceState": SimpleNamespace(started=True, networkType="none")}
  source._service_data = data.get
  source.sm = SimpleNamespace(alive={"deviceState": True}, valid={"deviceState": True})
  for temps, current in (([56, 61], True), ([], False), ([float("nan")], False), ([61], True)):
    data["deviceState"].cpuTempC = temps
    source.parser._update_device_state(data["deviceState"])
    state = replace(standby_state(), cpu_temp_c=source.parser.cpu_temp_c)
    hud = source._with_live_hud_state(state)
    assert hud.cpu_temp_c == 61 and hud.cpu_temp_current is current
  for flags in (source.sm.valid, source.sm.alive):
    flags["deviceState"] = False
    assert not source._with_live_hud_state(state).cpu_temp_current
    flags["deviceState"] = True


def test_usb_guidance_follows_selected_carrot_maneuver_and_clears(monkeypatch):
  source = object.__new__(OpenpilotLiveSource)
  source._energy_gauge_label = "fuel"
  source._carrot_navi_media = None
  source._current_carrot_navi = lambda now: None
  man = SimpleNamespace(xTurnInfo=2, xDistToTurn=320, remote="192.0.2.1", activeCarrot=2)
  source._service_data = {"carrotMan": man}.get
  sm = source.sm = SimpleNamespace(alive={"carrotMan": True}, valid={"carrotMan": True},
                                  recv_time={"carrotMan": 10.0}, logMonoTime={"carrotMan": 10_000_000_000})
  monkeypatch.setattr(cluster_live, "time", SimpleNamespace(monotonic=lambda: 10.5))

  def guide():
    return source._with_live_hud_state(standby_state()).turn_guide

  assert guide() == (2, 320)
  man.remote, man.vehicleNaviAtcActive, man.activeCarrot = "", True, 0
  man.xDistToTurn = 1400
  for turn in range(1, 9):
    man.xTurnInfo = turn
    assert guide() == (turn, 1400)
  for turn, distance in ((-1, 320), (0, 320), (99, 320), (1, 0), (2, -1)):
    man.xTurnInfo, man.xDistToTurn = turn, distance
    assert guide() is None
  man.xTurnInfo, man.xDistToTurn = 1, 90
  for field, bad in ((sm.alive, False), (sm.valid, False), (sm.recv_time, 9.5),
                     (sm.recv_time, 11.0), (sm.logMonoTime, 9_000_000_000)):
    old = field["carrotMan"]
    field["carrotMan"] = bad
    assert guide() is None
    field["carrotMan"] = old
    assert guide() == (1, 90)
