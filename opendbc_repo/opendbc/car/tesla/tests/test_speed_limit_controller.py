from types import SimpleNamespace

import pytest

from opendbc.car.tesla.speed_limit_controller import TeslaSpeedLimitController, create_speed_wheel_frame
from opendbc.car.tesla.values import TeslaFlags


IDLE_TEMPLATE = bytes.fromhex("2955000000000080")


def fake_state(current_speed=20.0, target_speed=25.0, template_time=2_000_000_000):
  return SimpleNamespace(
    out=SimpleNamespace(cruiseState=SimpleNamespace(enabled=True, speedCluster=current_speed), brakePressed=False,
                        vehicleSensorsInvalid=False, canValid=True),
    tesla_speed_limit_target=target_speed,
    tesla_speed_limit_target_nanos=template_time,
    tesla_speed_limit_target_valid=True,
    tesla_speed_button_template=IDLE_TEMPLATE,
    tesla_speed_button_template_nanos=template_time,
    tesla_speed_units="KPH",
    tesla_manual_speed_adjustment_counter=0,
    tesla_speed_auto_resume_gesture_counter=0,
  )


def fake_control(active_carrot=0):
  return SimpleNamespace(
    enabled=True,
    cruiseControl=SimpleNamespace(cancel=False),
    hudControl=SimpleNamespace(activeCarrot=active_carrot),
  )


def test_speed_wheel_frame_only_changes_signed_tick():
  assert create_speed_wheel_frame(IDLE_TEMPLATE, 1) == bytes.fromhex("2955000100000080")
  assert create_speed_wheel_frame(IDLE_TEMPLATE, -1) == bytes.fromhex("2955003f00000080")


def test_controller_waits_for_stable_target_and_feedback():
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  state = fake_state()

  assert controller.update(fake_control(), state, 2_000_000_000) == []
  sends = controller.update(fake_control(), state, 2_500_000_000)
  assert len(sends) == 1
  assert sends[0].address == 0x3C2
  assert sends[0].src == 1
  assert sends[0].dat == bytes.fromhex("2955000100000080")
  state.tesla_speed_limit_target_nanos = 2_900_000_000
  assert controller.update(fake_control(), state, 2_900_000_000) == []

  state.out.cruiseState.speedCluster += 1.0 / 3.6
  state.tesla_speed_limit_target_nanos = 3_100_000_000
  assert len(controller.update(fake_control(), state, 3_100_000_000)) == 1


@pytest.mark.parametrize("active_carrot", [0, 1])
def test_controller_runs_when_carrot_speed_control_is_inactive(active_carrot):
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  state = fake_state()

  assert controller.update(fake_control(active_carrot), state, 2_000_000_000) == []
  assert len(controller.update(fake_control(active_carrot), state, 2_500_000_000)) == 1


@pytest.mark.parametrize("active_carrot", [0, 1, 2, 3, 4, 5, 6])
def test_controller_runs_regardless_of_carrot_navigation_state(active_carrot):
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  state = fake_state()

  assert controller.update(fake_control(active_carrot), state, 2_000_000_000) == []
  state.tesla_speed_limit_target_nanos = 2_500_000_000
  state.tesla_speed_button_template_nanos = 2_500_000_000
  assert len(controller.update(fake_control(active_carrot), state, 2_500_000_000)) == 1


@pytest.mark.parametrize("gate", ["sensors", "can", "future_target", "zero_target", "future_template", "zero_template"])
@pytest.mark.parametrize("active_carrot", [0, 3])
def test_invalid_measurements_and_untrusted_timestamps_never_produce_speed_ticks(gate, active_carrot):
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  state = fake_state()
  assert controller.update(fake_control(), state, 2_000_000_000) == []
  state.tesla_speed_limit_target_nanos = 2_500_000_000
  state.out.vehicleSensorsInvalid = gate == "sensors"
  state.out.canValid = gate != "can"
  if gate == "future_target":
    state.tesla_speed_limit_target_nanos += 1
  elif gate == "zero_target":
    state.tesla_speed_limit_target_nanos = 0
  elif gate == "future_template":
    state.tesla_speed_button_template_nanos = 2_500_000_001
  elif gate == "zero_template":
    state.tesla_speed_button_template_nanos = 0
  assert controller.update(fake_control(active_carrot), state, 2_500_000_000) == []
  assert controller.pending_direction == 0


def test_navigation_transitions_preserve_feedback_timeout_and_manual_pause():
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  state = fake_state()
  assert controller.update(fake_control(), state, 2_000_000_000) == []
  assert len(controller.update(fake_control(), state, 2_500_000_000)) == 1

  # Changing navigation state must not cause another tick without vehicle feedback.
  for now, active_carrot in [(2_600_000_000, 3), (3_100_000_000, 0),
                             (3_800_000_000, 3), (4_400_000_000, 0)]:
    state.tesla_speed_limit_target_nanos = now
    state.tesla_speed_button_template_nanos = now
    assert controller.update(fake_control(active_carrot), state, now) == []

  state.tesla_manual_speed_adjustment_counter += 1
  state.tesla_speed_limit_target = 27.0
  for now, active_carrot in [(4_500_000_000, 3), (5_000_000_000, 0), (5_500_000_000, 3)]:
    state.tesla_speed_limit_target_nanos = now
    state.tesla_speed_button_template_nanos = now
    assert controller.update(fake_control(active_carrot), state, now) == []
    assert controller.manual_override_active


@pytest.mark.parametrize("gate", ["off", "disabled", "cancel", "cruise_off", "brake", "stale_target", "stale_template"])
def test_navigation_does_not_bypass_activation_and_freshness_gates(gate):
  flags = 0 if gate == "off" else TeslaFlags.AUTO_SPEED_LIMIT
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=flags))
  state = fake_state()
  control = fake_control(3)
  assert controller.update(control, state, 2_000_000_000) == []
  control.enabled = gate != "disabled"
  control.cruiseControl.cancel = gate == "cancel"
  state.out.cruiseState.enabled = gate != "cruise_off"
  state.out.brakePressed = gate == "brake"
  state.tesla_speed_limit_target_nanos = 1 if gate == "stale_target" else 2_500_000_000
  state.tesla_speed_button_template_nanos = 1 if gate == "stale_template" else 2_500_000_000
  assert controller.update(control, state, 2_500_000_000) == []


def test_manual_adjustment_pauses_until_opposite_direction_gesture():
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  state = fake_state(current_speed=25.0, target_speed=25.0)
  assert controller.update(fake_control(), state, 2_000_000_000) == []
  assert controller.update(fake_control(), state, 2_500_000_000) == []

  state.out.cruiseState.speedCluster = 26.0
  state.tesla_manual_speed_adjustment_counter = 1
  state.tesla_speed_limit_target_nanos = 2_600_000_000
  assert controller.update(fake_control(), state, 2_600_000_000) == []
  assert controller.manual_override_active

  state.tesla_speed_limit_target_valid = False
  assert controller.update(fake_control(), state, 2_650_000_000) == []
  state.tesla_speed_limit_target_valid = True
  state.tesla_speed_limit_target = 24.0
  state.tesla_speed_limit_target_nanos = 2_675_000_000
  assert controller.update(fake_control(), state, 2_675_000_000) == []
  assert controller.manual_override_active

  state.tesla_manual_speed_adjustment_counter = 2
  state.tesla_speed_auto_resume_gesture_counter = 1
  state.tesla_speed_limit_target_nanos = 3_175_000_000
  assert len(controller.update(fake_control(), state, 3_175_000_000)) == 1
  assert not controller.manual_override_active


def test_controller_quantizes_in_vehicle_display_units():
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  mph = 0.44704
  state = fake_state(current_speed=60.0 * mph, target_speed=60.4 * mph)
  state.tesla_speed_units = "MPH"
  assert controller.update(fake_control(), state, 2_000_000_000) == []
  assert controller.update(fake_control(), state, 2_500_000_000) == []

  state.tesla_speed_limit_target = 60.6 * mph
  state.tesla_speed_limit_target_nanos = 2_600_000_000
  assert controller.update(fake_control(), state, 2_600_000_000) == []
  assert len(controller.update(fake_control(), state, 3_100_000_000)) == 1


@pytest.mark.parametrize("unavailable", ["invalid", "stale", "brake", "navigation"])
def test_manual_adjustment_is_remembered_while_automatic_control_waits(unavailable):
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  state = fake_state()
  assert controller.update(fake_control(), state, 2_000_000_000) == []

  state.tesla_manual_speed_adjustment_counter = 1
  state.tesla_speed_limit_target_valid = unavailable != "invalid"
  state.tesla_speed_limit_target_nanos = 0 if unavailable == "stale" else 2_100_000_000
  state.out.brakePressed = unavailable == "brake"
  assert controller.update(fake_control(3 if unavailable == "navigation" else 0), state, 2_100_000_000) == []

  state.tesla_speed_limit_target_valid = True
  state.out.brakePressed = False
  for now in (2_200_000_000, 2_700_000_000):
    state.tesla_speed_limit_target_nanos = now
    assert controller.update(fake_control(), state, now) == []
  assert controller.manual_override_active


@pytest.mark.parametrize("unavailable", ["invalid", "navigation"])
def test_resume_gesture_is_remembered_while_speed_limit_is_unavailable(unavailable):
  controller = TeslaSpeedLimitController(SimpleNamespace(flags=TeslaFlags.AUTO_SPEED_LIMIT))
  state = fake_state()
  assert controller.update(fake_control(), state, 2_000_000_000) == []
  state.tesla_manual_speed_adjustment_counter = 1
  assert controller.update(fake_control(), state, 2_100_000_000) == []
  assert controller.manual_override_active

  state.tesla_speed_limit_target_valid = unavailable != "invalid"
  state.tesla_manual_speed_adjustment_counter = 2
  state.tesla_speed_auto_resume_gesture_counter = 1
  assert controller.update(fake_control(3 if unavailable == "navigation" else 0), state, 2_200_000_000) == []

  state.tesla_speed_limit_target_valid = True
  state.tesla_speed_limit_target_nanos = 2_300_000_000
  assert controller.update(fake_control(), state, 2_300_000_000) == []
  state.tesla_speed_limit_target_nanos = 2_800_000_000
  assert len(controller.update(fake_control(), state, 2_800_000_000)) == 1
