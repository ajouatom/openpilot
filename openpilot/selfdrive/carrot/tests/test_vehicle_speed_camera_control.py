from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.carrot_serv import CarrotServ


def _serv(mode):
  serv = CarrotServ.__new__(CarrotServ)
  serv.external_navigation_active = False
  serv.carrot_navi_active = False
  serv.carrot_navi_off_route = False
  serv.active_count = serv.active_kisa_count = 0
  serv.vehicleSpeedCameraControlMode = mode
  serv.vehicleNaviCanControl = True
  serv.vehicleNaviSchoolZoneControl = False
  serv.autoNaviSpeedSafetyFactor = 1.05
  serv.autoNaviSpeedBumpSpeed = 25
  serv.autoNaviSpeedBumpTime = 1
  serv.autoNaviSpeedBumpEndDistance = 2
  serv.autoNaviSpeedCtrlMode = 2
  serv.autoCurveSpeedLowerLimit = 30
  serv.vehicleNaviSpeedCtrlEnd = 6
  serv.autoNaviSpeedDecelRate = 2.0
  serv.gas_override_speed = 0
  serv.gas_pressed_state = False
  serv.speed_event_gas_pressed = False
  serv.source_last = "none"
  serv.school_zone_gas_override_started_at = None
  serv.school_zone_suppressed = False
  return serv


def _car_state(*, gas=False, brake=False, speed_limit=50, distance=300, v_ego=20):
  return SimpleNamespace(
    gasPressed=gas,
    brakePressed=brake,
    speedLimit=speed_limit,
    speedLimitDistance=distance,
    speedBumpDistance=0,
    schoolZoneActive=False,
    vehicleNaviActive=False,
    vehicleNaviSectionActive=False,
    vehicleNaviSpeed=0,
    naviMotorway=False,
    vehicleNaviControlledAccessRoad=False,
    vehicleNaviCurveRoadAllowed=False,
    vEgo=v_ego,
    vCruiseCluster=0,
    cruiseState=SimpleNamespace(enabled=False),
  )


def test_route_gas_override_releases_before_next_turn_target():
  serv = _serv(2)
  serv.source_last = "route"
  assert serv._apply_speed_source_gas_floor(_car_state(gas=True), 80, "route", 65, False) == (80, "route")
  assert serv._apply_speed_source_gas_floor(_car_state(gas=True), 50, "route", 65, False) == (65, "gas")
  assert serv._apply_speed_source_gas_floor(_car_state(), 45, "route", 62, False) == (45, "route")
  assert serv.gas_override_speed == 0


def test_route_does_not_inherit_latched_road_override():
  serv = _serv(2)
  serv.source_last = "road"
  serv.gas_override_speed = 80
  assert serv._apply_speed_source_gas_floor(_car_state(), 25, "route", 60, False) == (25, "route")


@pytest.mark.parametrize(("mode", "gas_pressed", "expected"), (
  (0, False, False),
  (0, True, False),
  (1, False, True),
  (1, True, True),
  (2, False, True),
  (2, True, True),
  (3, False, True),
  (3, True, False),
))
def test_vehicle_speed_camera_mode_controls_candidate(mode, gas_pressed, expected):
  serv = _serv(mode)
  assert serv._vehicle_speed_camera_enabled(_car_state(gas=gas_pressed)) is expected


def test_gas_floor_tracks_override_peak_during_decel_and_remains_after_release():
  serv = _serv(2)
  serv.source_last = "hda"
  CS = _car_state(gas=True)

  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 60, "hda", 80, False)
  assert (desired_speed, source, serv.gas_override_speed) == (80, "gas", 80)

  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 60, "hda", 85, False)
  assert (desired_speed, source, serv.gas_override_speed) == (85, "gas", 85)

  CS.gasPressed = False
  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 60, "hda", 82, False)
  assert (desired_speed, source, serv.gas_override_speed) == (85, "gas", 85)


def test_gas_floor_does_not_arm_before_camera_deceleration_starts():
  serv = _serv(2)
  serv.source_last = "hda"
  CS = _car_state(gas=True)

  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 90, "hda", 80, False)
  assert (desired_speed, source, serv.gas_override_speed) == (90, "hda", 0)

  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 60, "hda", 80, False)
  assert (desired_speed, source, serv.gas_override_speed) == (60, "hda", 0)

  CS.gasPressed = False
  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 60, "hda", 80, False)
  assert (desired_speed, source, serv.gas_override_speed) == (60, "hda", 0)

  CS.gasPressed = True
  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 60, "hda", 80, False)
  assert (desired_speed, source, serv.gas_override_speed) == (80, "gas", 80)


def test_gas_floor_can_latch_when_camera_deceleration_first_becomes_source():
  serv = _serv(2)

  desired_speed, source = serv._apply_speed_source_gas_floor(
    _car_state(gas=True), 60, "hda", 80, False,
  )

  assert (desired_speed, source, serv.gas_override_speed) == (80, "gas", 80)


@pytest.mark.parametrize(("source", "bump_source"), (
  ("hda_bump", "hda_bump"), ("bump", "bump"), ("hda_atc", "hda_bump"), ("atc", "bump"),
))
def test_active_speed_bump_limits_accelerator_floor_after_pedal_release(source, bump_source):
  serv = _serv(1)
  CS = _car_state()
  serv._apply_navigation_speed_overrides(CS, 30, source, 43, False, (30, bump_source))

  CS.gasPressed = True
  assert serv._apply_navigation_speed_overrides(CS, 30, source, 43, False, (30, bump_source)) == (43, "gas")

  CS.gasPressed = False
  bump_speed = 30 if source == bump_source else 37
  assert serv._apply_navigation_speed_overrides(CS, 30, source, 43, False,
                                                (bump_speed, bump_source)) == (bump_speed, bump_source)


@pytest.mark.parametrize("bump_speed", (250, 60))
def test_accelerator_floor_is_preserved_without_a_lower_bump_target(bump_speed):
  serv = _serv(2)
  CS = _car_state(gas=True)
  serv._apply_navigation_speed_overrides(CS, 30, "hda", 43, False, (bump_speed, "hda_bump"))
  CS.gasPressed = False

  assert serv._apply_navigation_speed_overrides(CS, 30, "hda", 43, False, (bump_speed, "hda_bump")) == (43, "gas")


def test_bump_arbitration_preserves_a_lower_enforced_camera_target():
  serv = _serv(1)
  CS = _car_state()

  assert serv._apply_navigation_speed_overrides(CS, 30, "hda", 43, False, (37, "hda_bump")) == (30, "hda")


@pytest.mark.parametrize(("v_ego_kph", "road_flag"), (
  (61, None), (43, "naviMotorway"), (43, "vehicleNaviControlledAccessRoad"), (43, "vehicleNaviCurveRoadAllowed"),
))
def test_bump_arbitration_preserves_accelerator_floor_on_fast_roads(v_ego_kph, road_flag):
  serv = _serv(1)
  CS = _car_state(gas=True, v_ego=v_ego_kph / 3.6)
  if road_flag is not None:
    setattr(CS, road_flag, True)

  assert serv._apply_navigation_speed_overrides(CS, 30, "hda_bump", v_ego_kph, False, (30, "hda_bump")) == (v_ego_kph, "gas")
  CS.gasPressed = False
  assert serv._apply_navigation_speed_overrides(CS, 30, "hda_bump", v_ego_kph, False, (30, "hda_bump")) == (v_ego_kph, "gas")


@pytest.mark.parametrize("mode", (0, 1, 3))
def test_non_floor_modes_do_not_raise_vehicle_camera_target(mode):
  serv = _serv(mode)
  serv.gas_override_speed = 90

  desired_speed, source = serv._apply_speed_source_gas_floor(
    _car_state(gas=True), 60, "hda", 80, False,
  )

  assert (desired_speed, source, serv.gas_override_speed) == (60, "hda", 0)


def test_vehicle_navi_exact_distance_feeds_countdown():
  serv = _serv(1)
  serv.autoNaviCountDownMode = 1
  serv.xSpdType = -1
  serv.xSpdDist = 0
  CS = _car_state(distance=1997)
  CS.vehicleNaviActive = True

  assert serv._speed_countdown_distance(CS) == 1997


def test_vehicle_navi_bump_countdown_follows_countdown_mode():
  serv = _serv(1)
  serv.xSpdType = -1
  serv.xSpdDist = 0
  CS = _car_state(distance=0)
  CS.vehicleNaviActive = True
  CS.speedBumpDistance = 120

  serv.autoNaviCountDownMode = 1
  assert serv._speed_countdown_distance(CS) == 0
  serv.autoNaviCountDownMode = 2
  assert serv._speed_countdown_distance(CS) == 120


@pytest.mark.parametrize(("distance", "expected"), (
  (0, False),
  (1.99, False),
  (2.0, False),
  (2.01, True),
))
def test_speed_bump_control_releases_at_configured_distance(distance, expected):
  serv = _serv(1)
  CS = _car_state()
  CS.speedBumpDistance = distance

  assert serv._vehicle_speed_bump_enabled(CS) is expected


def test_vehicle_navigation_display_releases_bump_at_configured_distance():
  serv = _serv(1)
  CS = _car_state()
  CS.vehicleNaviActive = True
  CS.speedBumpDistance = 2

  assert serv._vehicle_navigation_display(CS) == (False, 0, False)


def test_countdown_idle_reset_rearms_same_second_for_next_camera():
  serv = _serv(1)
  serv.left_sec = 5
  serv.max_left_sec = 6
  serv.carrot_left_sec = 5
  serv.sdi_inform = True

  serv._update_countdown_alert(100, "none", 50)
  assert (serv.left_sec, serv.carrot_left_sec) == (100, 100)

  serv._update_countdown_alert(5, "hda", 50)
  assert (serv.left_sec, serv.carrot_left_sec) == (5, 5)


def test_countdown_distance_jump_publishes_idle_before_next_event():
  left_sec, distance, rearmed = CarrotServ._countdown_channel(85, 5, 1, 10)
  assert (left_sec, distance, rearmed) == (100, 85, True)

  left_sec, distance, rearmed = CarrotServ._countdown_channel(84, distance, left_sec, 10)
  assert (left_sec, distance, rearmed) == (7, 84, False)


def test_countdown_distance_jump_resets_to_new_time_before_announcement_window():
  left_sec, distance, rearmed = CarrotServ._countdown_channel(400, 100, 15, 10)
  assert (left_sec, distance, rearmed) == (39, 400, False)


@pytest.mark.parametrize("mode", (0, 1, 2, 3))
def test_road_limit_keeps_accelerator_speed_floor_after_release(mode):
  serv = _serv(mode)
  serv.source_last = "road"
  CS = _car_state(gas=True)

  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 52, "road", 79, False)
  assert (desired_speed, source, serv.gas_override_speed) == (79, "gas", 79)

  CS.gasPressed = False
  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 52, "road", 79, False)
  assert (desired_speed, source, serv.gas_override_speed) == (79, "gas", 79)


def test_road_limit_change_resets_accelerator_speed_floor():
  serv = _serv(1)
  serv.source_last = "road"
  serv.gas_override_speed = 79

  desired_speed, source = serv._apply_speed_source_gas_floor(
    _car_state(), 52, "road", 79, True,
  )

  assert (desired_speed, source, serv.gas_override_speed) == (52, "road", 0)


@pytest.mark.parametrize("source", ("cam", "section", "police"))
def test_enforced_navigation_sources_reject_accelerator_speed_floor(source):
  serv = _serv(2)
  serv.source_last = source
  serv.gas_override_speed = 80

  desired_speed, returned_source = serv._apply_speed_source_gas_floor(
    _car_state(gas=True), 30, source, 80, False,
  )

  assert (desired_speed, returned_source, serv.gas_override_speed) == (30, source, 0)


@pytest.mark.parametrize(("mode", "gas_pressed", "expected"), (
  (0, False, False),
  (1, False, True),
  (1, True, True),
  (2, False, True),
  (2, True, True),
  (3, False, True),
  (3, True, False),
))
def test_school_control_follows_vehicle_camera_mode(mode, gas_pressed, expected):
  serv = _serv(mode)
  CS = _car_state()
  CS.schoolZoneActive = True
  CS.gasPressed = gas_pressed
  serv.vehicleNaviSchoolZoneControl = True

  assert serv._vehicle_school_zone_enabled(CS) is expected
  assert serv._vehicle_school_zone_speed(CS) == (30 if expected else 250)


def test_school_mode_two_uses_accelerator_speed_floor():
  serv = _serv(2)
  serv.vehicleNaviSchoolZoneControl = True
  serv.source_last = "school"
  CS = _car_state(gas=True)
  CS.schoolZoneActive = True

  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 30, "school", 48, False)

  assert (desired_speed, source, serv.gas_override_speed) == (48, "gas", 48)


@pytest.mark.parametrize("mode", (0, 1, 2, 3))
def test_vehicle_bump_always_uses_accelerator_speed_floor(mode):
  serv = _serv(mode)
  serv.source_last = "hda_bump"

  desired_speed, source = serv._apply_speed_source_gas_floor(
    _car_state(gas=True), 22, "hda_bump", 35, False,
  )

  assert (desired_speed, source, serv.gas_override_speed) == (35, "gas", 35)


def test_vehicle_bump_override_requires_new_pedal_input_during_decel():
  serv = _serv(1)
  CS = _car_state(gas=True)

  serv._apply_speed_source_gas_floor(CS, 90, "cam", 34, False)
  assert serv._apply_speed_source_gas_floor(CS, 22, "hda_bump", 34, False)[:2] == (22, "hda_bump")

  CS.gasPressed = False
  assert serv._apply_speed_source_gas_floor(CS, 22, "hda_bump", 34, False)[:2] == (22, "hda_bump")

  CS.gasPressed = True
  assert serv._apply_speed_source_gas_floor(CS, 22, "hda_bump", 35, False)[:2] == (35, "gas")
  assert serv._apply_speed_source_gas_floor(CS, 22, "hda_bump", 40, False)[:2] == (40, "gas")


@pytest.mark.parametrize(("mode", "source"), ((2, "hda"), (1, "hda_bump"), (1, "bump")))
def test_speed_event_gas_floor_resets_when_event_source_ends(mode, source):
  serv = _serv(mode)
  serv.source_last = source
  CS = _car_state(gas=True)

  assert serv._apply_speed_source_gas_floor(CS, 22, source, 35, False)[:2] == (35, "gas")

  CS.gasPressed = False
  desired_speed, returned_source = serv._apply_speed_source_gas_floor(CS, 200, "road", 35, False)
  assert (desired_speed, returned_source, serv.gas_override_speed) == (200, "road", 0)


def test_legacy_bump_override_requires_new_pedal_input_during_decel():
  serv = _serv(1)
  serv.source_last = "bump"
  CS = _car_state(gas=True)

  assert serv._apply_speed_source_gas_floor(CS, 40, "bump", 35, False)[:2] == (40, "bump")
  assert serv._apply_speed_source_gas_floor(CS, 22, "bump", 35, False)[:2] == (22, "bump")

  CS.gasPressed = False
  serv._apply_speed_source_gas_floor(CS, 22, "bump", 35, False)
  CS.gasPressed = True
  assert serv._apply_speed_source_gas_floor(CS, 22, "bump", 35, False)[:2] == (35, "gas")
  assert serv._apply_speed_source_gas_floor(CS, 22, "bump", 40, False)[:2] == (40, "gas")


def test_school_gas_override_suppresses_zone_after_three_seconds(monkeypatch):
  serv = _serv(2)
  serv.vehicleNaviSchoolZoneControl = True
  serv.source_last = "school"
  CS = _car_state(gas=True)
  CS.schoolZoneActive = True
  now = [100.0]
  monkeypatch.setattr(CarrotServ._update_school_zone_gas_override.__globals__["time"], "monotonic", lambda: now[0])

  assert serv._apply_speed_source_gas_floor(CS, 30, "school", 48, False)[:2] == (48, "gas")
  now[0] += 2.9
  serv._apply_speed_source_gas_floor(CS, 30, "school", 48, False)
  assert serv._vehicle_school_zone_enabled(CS)

  now[0] += 0.2
  serv._apply_speed_source_gas_floor(CS, 30, "school", 48, False)
  assert not serv._vehicle_school_zone_enabled(CS)
  assert not serv._vehicle_speed_camera_enabled(CS)

  CS.schoolZoneActive = False
  assert not serv._vehicle_school_zone_enabled(CS)
  CS.schoolZoneActive = True
  assert serv._vehicle_school_zone_enabled(CS)


@pytest.mark.parametrize(("mode", "gas_pressed", "expected"), (
  (0, False, False),
  (1, False, True),
  (1, True, True),
  (2, True, True),
  (3, False, True),
  (3, True, False),
))
def test_vehicle_section_zone_holds_speed_cap(mode, gas_pressed, expected):
  serv = _serv(mode)
  CS = _car_state(gas=gas_pressed)
  CS.vehicleNaviActive = True
  CS.vehicleNaviSectionActive = True
  CS.vehicleNaviSpeed = 100

  assert serv._vehicle_section_zone_enabled(CS) is expected
  if expected:
    assert CS.vehicleNaviSpeed * serv.autoNaviSpeedSafetyFactor == pytest.approx(105.0)


def test_vehicle_navigation_display_is_independent_of_cruise_state():
  serv = _serv(1)
  CS = _car_state()
  CS.vehicleNaviActive = True
  CS.vehicleNaviSectionActive = True
  CS.vehicleNaviSpeed = 100
  CS.vCruiseCluster = 60  # disengaged: cruise.py keeps a stale set speed

  assert serv._vehicle_navigation_display(CS) == (True, 105, True)


def test_vehicle_navigation_display_caps_section_at_engaged_set_speed():
  serv = _serv(1)
  CS = _car_state()
  CS.vehicleNaviActive = CS.vehicleNaviSectionActive = True
  CS.cruiseState.enabled = True
  CS.vehicleNaviSpeed = 200  # unlocked section: carstate overwrites with the bank allowance
  CS.vCruiseCluster = 115
  assert serv._vehicle_navigation_display(CS) == (True, 115, True)

  CS.vehicleNaviSpeed = 100  # locked section with set speed below limit x factor: shows the effective cap
  CS.vCruiseCluster = 90
  assert serv._vehicle_navigation_display(CS) == (True, 90, True)

  CS.vCruiseCluster = 0  # paddle decel
  assert serv._vehicle_navigation_display(CS) == (True, 105, True)


def test_vehicle_section_mode_two_uses_accelerator_speed_floor():
  serv = _serv(2)
  serv.source_last = "hda_section"
  CS = _car_state(gas=True)

  desired_speed, source = serv._apply_speed_source_gas_floor(CS, 105, "hda_section", 115, False)

  assert (desired_speed, source, serv.gas_override_speed) == (115, "gas", 115)


@pytest.mark.parametrize("connection", ("active_count", "active_kisa_count", "carrot_navi_active"))
def test_connected_external_allows_only_stock_camera_without_a_hazard(connection):
  serv = _serv(1)
  serv.vehicleNaviSchoolZoneControl = True
  serv.autoNaviCountDownMode = 2
  serv.xSpdType = -1
  serv.xSpdDist = 0
  CS = _car_state(distance=30)
  CS.vehicleNaviActive = CS.vehicleNaviSectionActive = CS.schoolZoneActive = True
  CS.vehicleNaviSpeed = 50
  CS.speedBumpDistance = 20

  setattr(serv, connection, 1)
  assert serv._update_navigation_source()
  assert not serv._update_navigation_source()
  assert not serv._vehicle_speed_camera_enabled(CS)
  assert not serv._vehicle_speed_bump_enabled(CS)
  assert not serv._vehicle_school_zone_enabled(CS)
  assert not serv._vehicle_section_zone_enabled(CS)
  assert serv._vehicle_navigation_display(CS) == (False, 0, False)
  assert serv._speed_countdown_distance(CS) == 0

  CS.schoolZoneActive = False
  CS.vehicleNaviSpeed = 90  # Section allowance must not override the spot camera.
  assert serv._vehicle_speed_camera_enabled(CS)
  assert serv._vehicle_navigation_display(CS) == (True, 52, False)
  CS.vCruiseCluster, CS.cruiseState.enabled = 45, True
  assert serv._vehicle_navigation_display(CS) == (True, 45, False)
  CS.vCruiseCluster, CS.cruiseState.enabled, CS.vehicleNaviSpeed = 0, False, 50
  assert serv._speed_countdown_distance(CS) == 30  # The closer stock bump stays excluded.
  CS.schoolZoneActive = True

  serv.xSpdType, serv.xSpdDist, serv.xSpdLimit = 22, 13, 25
  assert serv._speed_countdown_distance(CS) == 13
  serv.autoNaviCountDownMode = 1
  assert serv._speed_countdown_distance(CS) == 0
  serv.autoNaviCountDownMode = 2
  serv.left_spd_sec = serv.left_tbt_sec = 0
  serv.speed_countdown_distance_last = serv.turn_countdown_distance_last = 13
  serv.gas_override_speed = 80
  serv.school_zone_suppressed = True

  setattr(serv, connection, 0)
  assert serv._update_navigation_source()
  assert (serv.left_spd_sec, serv.left_tbt_sec, serv.speed_countdown_distance_last,
          serv.turn_countdown_distance_last, serv.gas_override_speed) == (100, 100, 0, 0, 0)
  assert serv._vehicle_speed_camera_enabled(CS)
  assert serv._vehicle_speed_bump_enabled(CS)
  assert serv._vehicle_school_zone_enabled(CS)
  assert serv._vehicle_section_zone_enabled(CS)
  assert serv._vehicle_navigation_display(CS) == (True, 30, True)
  assert serv._speed_countdown_distance(CS) == 20  # Ignore stale external distance.


@pytest.mark.parametrize(("brake_pressed", "road_limit_changed"), (
  (True, False),
  (False, True),
))
def test_gas_floor_resets_on_brake_or_camera_speed_change(brake_pressed, road_limit_changed):
  serv = _serv(2)
  serv.source_last = "hda"
  serv.gas_override_speed = 85

  desired_speed, source = serv._apply_speed_source_gas_floor(
    _car_state(brake=brake_pressed), 60, "hda", 80, road_limit_changed,
  )

  assert (desired_speed, source, serv.gas_override_speed) == (60, "hda", 0)


def test_section_source_wins_tie_over_spot_camera_source():
  serv = _serv(1)
  serv.autoNaviSpeedSafetyFactor = 1.08
  CS = _car_state(distance=1.0, speed_limit=110.0)
  CS.vehicleNaviActive = True
  CS.vehicleNaviSectionActive = True
  CS.vehicleNaviSpeed = 110.0

  cam_speed = serv.calculate_current_speed(
    CS.speedLimitDistance, CS.speedLimit * serv.autoNaviSpeedSafetyFactor,
    serv.vehicleNaviSpeedCtrlEnd, serv.autoNaviSpeedDecelRate,
  )
  sec_speed = CS.vehicleNaviSpeed * serv.autoNaviSpeedSafetyFactor
  assert cam_speed == pytest.approx(sec_speed)
  _, source = min([(sec_speed, "hda_section"), (cam_speed, "hda")], key=lambda x: x[0])
  assert source == "hda_section"


def test_vehicle_bump_dropout_hold_bridges_brief_can_gap_and_clears_on_override():
  serv = _serv(1)
  CS = _car_state(distance=0)
  CS.vEgo = 12.5
  CS.vCruise = 60.0
  CS.steeringAngleDeg = 2.0
  CS.speedBumpDistance = 58.1
  assert serv._effective_vehicle_bump_distance(CS, 0.5, 100.0) == pytest.approx(58.1)

  # 3c8 s23 style 1.04 s dropout: hold by wheel distance without releasing brakes.
  CS.speedBumpDistance = 0.0
  d1 = serv._effective_vehicle_bump_distance(CS, 2.5, 100.2)
  assert d1 == pytest.approx(55.6)
  d2 = serv._effective_vehicle_bump_distance(CS, 2.5, 100.4)
  assert d2 == pytest.approx(53.1)

  # Reappearance hands back cleanly to live CAN distance.
  CS.speedBumpDistance = 39.0
  assert serv._effective_vehicle_bump_distance(CS, 2.5, 100.6) == pytest.approx(39.0)

  # Driver gas override or sharp turn clears the hold immediately.
  CS.speedBumpDistance = 0.0
  CS.gasPressed = True
  assert serv._effective_vehicle_bump_distance(CS, 2.5, 100.8) == 0.0

  CS.gasPressed = False
  CS.speedBumpDistance = 30.0
  assert serv._effective_vehicle_bump_distance(CS, 0.5, 101.0) == pytest.approx(30.0)
  CS.speedBumpDistance = 0.0
  CS.steeringAngleDeg = 55.0
  assert serv._effective_vehicle_bump_distance(CS, 0.5, 101.2) == 0.0


def test_vehicle_bump_dropout_hold_clears_on_normal_crossing_and_cruise_cancel():
  serv = _serv(1)
  CS = _car_state(distance=0)
  CS.vEgo = 8.0
  CS.vCruise = 50.0
  CS.steeringAngleDeg = 0.0
  CS.speedBumpDistance = 3.0
  assert serv._effective_vehicle_bump_distance(CS, 0.5, 200.0) == pytest.approx(3.0)

  # Crossing past autoNaviSpeedBumpEndDistance (2.0 m) must never hold a ghost bump.
  CS.speedBumpDistance = 0.0
  assert serv._effective_vehicle_bump_distance(CS, 1.5, 200.2) == 0.0

  # Cruise + button bump cancel clears hold immediately.
  CS.speedBumpDistance = 40.0
  assert serv._effective_vehicle_bump_distance(CS, 0.5, 201.0) == pytest.approx(40.0)
  CS.speedBumpDistance = 0.0
  CS.vCruise = 51.0
  assert serv._effective_vehicle_bump_distance(CS, 0.5, 201.2) == 0.0
