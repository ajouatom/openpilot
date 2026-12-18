from collections import deque
from types import SimpleNamespace

import pytest

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.carcontroller import CANFD_JERK_ERROR_DELAY, CANFD_JERK_ERROR_FILTER_TIME, CarController, HyundaiJerk, LongCtrlState, \
                                                   calculate_canfd_jerk_limits
from opendbc.car.hyundai.carstate import is_canfd_avh_active, is_canfd_parking_brake_active
from opendbc.car.hyundai.hyundaicanfd import apply_accel_jerk_limit, create_acc_control, create_acc_control_scc2, create_tcs_messages, \
                                                 longitudinal_interlock_active
from opendbc.car.hyundai.values import HyundaiFlags
from openpilot.common.filter_simple import MyMovingAverage


@pytest.mark.parametrize(("avh_state", "active"), [(0, False), (1, True), (2, True), (3, False)])
def test_canfd_avh_interlock_states(avh_state, active):
  assert is_canfd_avh_active(avh_state) is active


@pytest.mark.parametrize(("parking_brake_state", "active"), [(0, False), (1, True), (2, False), (3, False)])
def test_canfd_parking_brake_states(parking_brake_state, active):
  assert is_canfd_parking_brake_active(parking_brake_state) is active


@pytest.mark.parametrize(("brake_hold_active", "parking_brake", "active"), [
  (False, False, False),
  (True, False, True),
  (False, True, True),
  (True, True, True),
])
def test_canfd_longitudinal_interlock_sources(brake_hold_active, parking_brake, active):
  CS = SimpleNamespace(out=SimpleNamespace(brakeHoldActive=brake_hold_active, parkingBrake=parking_brake))
  assert longitudinal_interlock_active(CS) is active


def test_canfd_incident_transition_has_no_interlock_gap():
  # K5 incident sequence: held -> releasing -> AVH briefly clears while the
  # error-applied parking brake remains engaged.
  incident_states = [(1, 0), (2, 0), (0, 1), (1, 1), (2, 1)]

  for avh_state, parking_brake_state in incident_states:
    CS = SimpleNamespace(out=SimpleNamespace(
      brakeHoldActive=is_canfd_avh_active(avh_state),
      parkingBrake=is_canfd_parking_brake_active(parking_brake_state),
    ))
    assert longitudinal_interlock_active(CS)


@pytest.mark.parametrize(("brake_hold_active", "parking_brake"), [(True, False), (False, True)])
def test_canfd_hold_interlock_blocks_all_automatic_button_paths(brake_hold_active, parking_brake):
  controller = CarController.__new__(CarController)
  controller.activateCruise = 1
  controller.MainMode_ACC_trigger = 6
  controller.LFA_trigger = 6
  CS = SimpleNamespace(out=SimpleNamespace(brakePressed=False, brakeHoldActive=brake_hold_active, parkingBrake=parking_brake))

  assert controller.create_button_messages(SimpleNamespace(), CS, use_clu11=False) == []
  assert controller.make_spam_button(SimpleNamespace(), CS) == 0
  assert controller.activateCruise == 0

  controller.canfd_toggle_adas(SimpleNamespace(), CS)
  assert controller.MainMode_ACC_trigger == -200


def build_jerk_controller():
  controller = HyundaiJerk.__new__(HyundaiJerk)
  controller.jerk = 0.0
  controller.jerk_u = controller.jerk_l = 0.0
  controller.cb_upper = controller.cb_lower = 0.0
  controller.jerk_u_min = 0.5
  controller.accel_request_history = deque(maxlen=max(1, round(CANFD_JERK_ERROR_DELAY / DT_CTRL)))
  controller.jerk_error_filter = MyMovingAverage(max(1, round(CANFD_JERK_ERROR_FILTER_TIME / DT_CTRL)), 0.0)
  return controller


@pytest.mark.parametrize('activation', [-3, -2, -1, 0, 1])
def test_cancel_request_never_becomes_stock_cruise_resume(activation):
  controller = CarController.__new__(CarController)
  controller.activateCruise = 0
  controller.prev_clu_speed = 72
  controller.button_spam1 = controller.button_spam2 = 8
  controller.frame = 100
  controller.last_button_frame = controller.button_wait = controller.button_spamming_count = 0
  CC = SimpleNamespace(enabled=False, hudControl=SimpleNamespace(setSpeed=20, leadVisible=True))
  CS = SimpleNamespace(is_metric=True, cruise_buttons=[0], out=SimpleNamespace(
    brakePressed=False, gasPressed=False, brakeHoldActive=False, parkingBrake=False,
    vEgo=20, activateCruise=activation, cruiseState=SimpleNamespace(speed=20)))
  assert controller.make_spam_button(CC, CS) == (1 if activation > 0 else 0)
  assert controller.activateCruise == int(activation > 0)


@pytest.mark.parametrize(
  "accel",
  [
    0.0,
    -0.8,
    -1.2,
    -1.5,
    -2.0,
    -2.5,
    -3.2,
  ],
)
def test_canfd_lower_jerk_does_not_use_accel_without_tracking_error(accel):
  upper, lower = calculate_canfd_jerk_limits(accel, jerk=0.0)

  assert upper == pytest.approx(1.0)
  assert lower == pytest.approx(1.0)


def test_canfd_lower_jerk_keeps_mpc_transient_authority():
  _, lower = calculate_canfd_jerk_limits(accel=-1.0, jerk=-1.0)

  assert lower == pytest.approx(4.0)


def test_canfd_lower_jerk_blends_feedforward_for_tracking_error():
  _, partial_lower = calculate_canfd_jerk_limits(accel=-2.0, jerk=0.0, tracking_error=0.5)
  _, full_lower = calculate_canfd_jerk_limits(accel=-2.0, jerk=0.0, tracking_error=0.75)
  _, capped_lower = calculate_canfd_jerk_limits(accel=-3.2, jerk=-2.0, tracking_error=2.0)

  assert partial_lower == pytest.approx(2.0)
  assert full_lower == pytest.approx(3.0)
  assert capped_lower == pytest.approx(5.0)


def test_canfd_positive_jerk_releases_feedforward_immediately():
  _, lower = calculate_canfd_jerk_limits(accel=-3.2, jerk=0.2, tracking_error=2.0)

  assert lower == pytest.approx(1.0)


def test_canfd_small_jerk_noise_keeps_feedforward():
  _, lower = calculate_canfd_jerk_limits(accel=-2.0, jerk=0.05, tracking_error=0.75)

  assert lower == pytest.approx(3.0)


def test_canfd_upper_jerk_uses_stock_like_floor():
  upper_floor, _ = calculate_canfd_jerk_limits(accel=0.0, jerk=0.0)
  upper_dynamic, _ = calculate_canfd_jerk_limits(accel=0.0, jerk=0.8)

  assert upper_floor == pytest.approx(1.0)
  assert upper_dynamic == pytest.approx(1.6)


def test_canfd_accel_value_uses_lower_jerk_while_decelerating():
  value = apply_accel_jerk_limit(a_raw=-4.0, a_value_last=0.0, jerk_u=1.0, jerk_l=5.0)

  assert value == pytest.approx(-0.1)


def test_canfd_accel_value_uses_upper_jerk_while_releasing_deceleration():
  value = apply_accel_jerk_limit(a_raw=0.0, a_value_last=-2.0, jerk_u=1.0, jerk_l=5.0)

  assert value == pytest.approx(-1.98)


def test_canfd_accel_value_reaches_raw_without_overshoot():
  value = 0.0
  for _ in range(50):
    value = apply_accel_jerk_limit(a_raw=-4.0, a_value_last=value, jerk_u=1.0, jerk_l=5.0)

  assert value == pytest.approx(-4.0)


def test_camera_scc_accel_value_keeps_ramping_from_previous_value():
  class FakePacker:
    @staticmethod
    def make_can_msg(name, bus, values):
      return name, bus, values.copy()

  CAN = SimpleNamespace(ECAN=0)
  CS = SimpleNamespace(
    scc_control={"ACC_ObjRelSpd": 0.0, "InfoDisplay": 0},
    softHoldActive=0,
    paddle_button_prev=0,
    out=SimpleNamespace(aEgo=0.0, vEgo=20.0, brakeHoldActive=False, parkingBrake=False,
                        cruiseState=SimpleNamespace(available=True)),
  )
  hud_control = SimpleNamespace(leadDistanceBars=2, leadVisible=False)
  jerk = SimpleNamespace(carrot_cruise=0, jerk_u=1.0, jerk_l=5.0)

  first_msg, first_value = create_acc_control_scc2(
    FakePacker(), CAN, True, 0.0, -4.0, False, False, 100.0, hud_control, jerk, CS,
  )
  second_msg, second_value = create_acc_control_scc2(
    FakePacker(), CAN, True, first_value, -4.0, False, False, 100.0, hud_control, jerk, CS,
  )

  assert first_msg[2]["aReqRaw"] == pytest.approx(-4.0)
  assert first_msg[2]["aReqValue"] == pytest.approx(-0.1)
  assert second_msg[2]["aReqValue"] == pytest.approx(-0.2)
  assert second_value == pytest.approx(-0.2)


@pytest.mark.parametrize(("paddle", "hold_frames", "acc_mode"), [(0, 0, 1), (1, 30, 0), (0, 12, 0)])
def test_held_paddle_keeps_scc_off_through_its_signal_dropouts(paddle, hold_frames, acc_mode):
  class FakePacker:
    @staticmethod
    def make_can_msg(name, bus, values):
      return name, bus, values.copy()

  CS = SimpleNamespace(
    scc_control={"ACC_ObjRelSpd": 0.0, "InfoDisplay": 0}, softHoldActive=0,
    paddle_button_prev=paddle, paddle_hold_frames=hold_frames,
    out=SimpleNamespace(aEgo=0.0, vEgo=0.0, brakeHoldActive=False, parkingBrake=False,
                        cruiseState=SimpleNamespace(available=True)),
  )
  msg, _ = create_acc_control_scc2(FakePacker(), SimpleNamespace(ECAN=0), True, 0.0, 0.0, False, False, 30.0,
                                   SimpleNamespace(leadDistanceBars=2, leadVisible=False),
                                   SimpleNamespace(carrot_cruise=0, jerk_u=1.0, jerk_l=5.0), CS)
  assert msg[2]["ACCMode"] == acc_mode


@pytest.mark.parametrize("camera_scc", [False, True])
@pytest.mark.parametrize(("brake_hold_active", "parking_brake"), [(True, False), (False, True)])
def test_canfd_hold_interlock_blocks_acc_control(camera_scc, brake_hold_active, parking_brake):
  class FakePacker:
    @staticmethod
    def make_can_msg(name, bus, values):
      return name, bus, values.copy()

  CAN = SimpleNamespace(ECAN=0)
  CS = SimpleNamespace(
    scc_control={"ACC_ObjRelSpd": 0.0, "InfoDisplay": 0},
    softHoldActive=2,
    paddle_button_prev=0,
    out=SimpleNamespace(aEgo=0.0, vEgo=0.0, brakeHoldActive=brake_hold_active, parkingBrake=parking_brake,
                        cruiseState=SimpleNamespace(available=True, standstill=True)),
  )
  hud_control = SimpleNamespace(leadDistanceBars=2, leadVisible=False)

  if camera_scc:
    jerk = SimpleNamespace(carrot_cruise=0, jerk_u=1.0, jerk_l=5.0)
    msg, accel_value = create_acc_control_scc2(
      FakePacker(), CAN, True, -0.5, 1.0, True, False, 30.0, hud_control, jerk, CS,
    )
    assert accel_value == 0
  else:
    msg, _ = create_acc_control(
      FakePacker(), CAN, True, -0.5, 1.0, True, False, 30.0, hud_control, 1.0, 5.0, CS,
    )

  assert msg[2]["ACCMode"] == 0
  assert msg[2]["StopReq"] == 0
  assert msg[2]["aReqValue"] == 0
  assert msg[2]["aReqRaw"] == 0
  assert msg[2]["InfoDisplay"] == 0


@pytest.mark.parametrize("camera_scc", [False, True])
def test_canfd_cruise_unavailable_blocks_soft_hold_acc_control(camera_scc):
  class FakePacker:
    @staticmethod
    def make_can_msg(name, bus, values):
      return name, bus, values.copy()

  CAN = SimpleNamespace(ECAN=0)
  CS = SimpleNamespace(
    scc_control={"ACC_ObjRelSpd": 0.0, "InfoDisplay": 0},
    softHoldActive=2,
    paddle_button_prev=0,
    out=SimpleNamespace(aEgo=0.0, vEgo=0.0, brakeHoldActive=False, parkingBrake=False,
                        cruiseState=SimpleNamespace(available=False)),
  )
  hud_control = SimpleNamespace(leadDistanceBars=2, leadVisible=False)

  if camera_scc:
    jerk = SimpleNamespace(carrot_cruise=0, jerk_u=1.0, jerk_l=5.0)
    msg, accel_value = create_acc_control_scc2(
      FakePacker(), CAN, False, -0.5, 0.0, False, False, 30.0, hud_control, jerk, CS,
    )
    assert accel_value == 0
  else:
    msg, _ = create_acc_control(
      FakePacker(), CAN, False, -0.5, 0.0, False, False, 30.0, hud_control, 1.0, 5.0, CS,
    )

  assert msg[2]["ACCMode"] == 0
  assert msg[2]["StopReq"] == 0
  assert msg[2]["aReqValue"] == 0
  assert msg[2]["aReqRaw"] == 0


@pytest.mark.parametrize("brake_hold_active", [False, True])
def test_canfd_tcs_braking_signals_remain_blocked_during_auto_hold(brake_hold_active):
  class FakePacker:
    @staticmethod
    def make_can_msg(name, bus, values, *, rx_counter=None):
      return name, bus, values.copy()

  CAN = SimpleNamespace(CAM=2)
  CS = SimpleNamespace(
    tcs={
      "DriverBraking": 1,
      "DriverBrakingLowSens": 1,
      "NEW_SIGNAL_20": 1,
      "NEW_SIGNAL_11": 1,
      "NEW_SIGNAL_1": 0,
      "ACC_REQ": 0,
    },
    out=SimpleNamespace(brakeHoldActive=brake_hold_active),
  )

  values = create_tcs_messages(FakePacker(), CAN, CS)[0][2]
  assert values["DriverBraking"] == 0
  assert values["DriverBrakingLowSens"] == 0
  assert values["NEW_SIGNAL_20"] == 0
  assert values["NEW_SIGNAL_11"] == 0


def test_canfd_sustained_tracking_error_adds_trim():
  controller = build_jerk_controller()
  CP = SimpleNamespace(flags=HyundaiFlags.CANFD)
  CS = SimpleNamespace(out=SimpleNamespace(aEgo=-1.4, brakePressed=False, gasPressed=False))
  actuators = SimpleNamespace(longControlState=LongCtrlState.pid, jerk=0.0)

  for _ in range(100):
    controller.make_jerk(CP, CS, accel=-2.0, actuators=actuators, hud_control=None)

  assert controller.jerk_l == pytest.approx(2.4)


def test_canfd_tracking_assist_releases_on_overshoot():
  controller = build_jerk_controller()
  CP = SimpleNamespace(flags=HyundaiFlags.CANFD)
  CS = SimpleNamespace(out=SimpleNamespace(aEgo=-1.0, brakePressed=False, gasPressed=False))
  actuators = SimpleNamespace(longControlState=LongCtrlState.pid, jerk=0.0)

  for _ in range(100):
    controller.make_jerk(CP, CS, accel=-2.0, actuators=actuators, hud_control=None)
  assert controller.jerk_l > 1.0

  CS.out.aEgo = -2.5
  controller.make_jerk(CP, CS, accel=-2.0, actuators=actuators, hud_control=None)

  assert controller.jerk_l == pytest.approx(1.0)


def test_canfd_tracking_assist_does_not_chatter_near_deadband():
  controller = build_jerk_controller()
  CP = SimpleNamespace(flags=HyundaiFlags.CANFD)
  CS = SimpleNamespace(out=SimpleNamespace(aEgo=-1.0, brakePressed=False, gasPressed=False))
  actuators = SimpleNamespace(longControlState=LongCtrlState.pid, jerk=0.0)

  for _ in range(100):
    controller.make_jerk(CP, CS, accel=-2.0, actuators=actuators, hud_control=None)
  assisted_lower = controller.jerk_l

  CS.out.aEgo = -1.8
  for _ in range(20):
    controller.make_jerk(CP, CS, accel=-2.0, actuators=actuators, hud_control=None)

  assert controller.jerk_l > 1.0
  assert controller.jerk_l < assisted_lower


def test_canfd_tracking_assist_releases_when_plan_unwinds():
  controller = build_jerk_controller()
  CP = SimpleNamespace(flags=HyundaiFlags.CANFD)
  CS = SimpleNamespace(out=SimpleNamespace(aEgo=-1.0, brakePressed=False, gasPressed=False))
  actuators = SimpleNamespace(longControlState=LongCtrlState.pid, jerk=0.0)

  for _ in range(100):
    controller.make_jerk(CP, CS, accel=-2.0, actuators=actuators, hud_control=None)
  assert controller.jerk_l > 1.0

  actuators.jerk = 0.2
  controller.make_jerk(CP, CS, accel=-2.0, actuators=actuators, hud_control=None)

  assert controller.jerk_l == pytest.approx(1.0)


def test_classic_can_jerk_limits_are_unchanged():
  controller = build_jerk_controller()
  CP = SimpleNamespace(flags=0)
  CS = SimpleNamespace(out=SimpleNamespace(aEgo=-1.4, brakePressed=False, gasPressed=False))
  actuators = SimpleNamespace(longControlState=LongCtrlState.pid, jerk=0.0)

  controller.make_jerk(CP, CS, accel=-2.0, actuators=actuators, hud_control=None)

  assert controller.jerk_u == pytest.approx(0.5)
  assert controller.jerk_l == pytest.approx(1.0)


def test_carrot_cruise_fixed_decel_only_yields_to_active_parallax():
  jerk = HyundaiJerk.__new__(HyundaiJerk)
  jerk.params = SimpleNamespace(get_float=lambda key: 50.)
  jerk.carrot_cruise_accel = 0.
  cs = SimpleNamespace(out=SimpleNamespace(carrotCruise=1, vEgo=15., aEgo=0.), softHoldActive=0)
  cc = SimpleNamespace(cruiseControl=SimpleNamespace(override=False), longActive=True,
                       actuators=SimpleNamespace(parallaxActive=False))
  for active, long_active, expected in [(False, True, 2), (True, True, 0), (True, False, 2), (False, True, 2)]:
    cc.actuators.parallaxActive = active
    cc.longActive = long_active
    jerk.check_carrot_cruise(cc, cs, SimpleNamespace(atcDistance=0), False, .3, .3)
    assert jerk.carrot_cruise == expected
