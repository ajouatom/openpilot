import time
from types import SimpleNamespace

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.car.cruise import ButtonType, VCruiseCarrot, is_hold_interlock_active
from openpilot.selfdrive.carrot.cruise_gap import cruise_gap_levels
from openpilot.selfdrive.carrot.bluetooth.model import BLUETOOTH_CANCEL
from openpilot.common.constants import CV


@pytest.mark.parametrize('metric', [True, False])
@pytest.mark.parametrize('speed,button,target', [
  (63, ButtonType.accelCruise, 70), (63, ButtonType.decelCruise, 60),
  (60, ButtonType.accelCruise, 70), (60, ButtonType.decelCruise, 50),
])
def test_long_press_snaps_in_selected_unit_without_conversion_drift(metric, speed, button, target):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.is_metric = metric
  factor = 1 if metric else CV.MPH_TO_KPH
  assert helper._long_button_speed(speed * factor, button) == pytest.approx(target * factor)


def make_cruise_helper(button_kph, cruise_button_mode, carrot_cruise_active, cruise_enabled,
                       cruise_speed_initialized=True, cruise_speed_at_brake=0):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.bluetooth_commands = SimpleNamespace(read=lambda **kwargs: None)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (button_kph, ButtonType.accelCruise, False)
  helper._carrot_command = lambda v_cruise_kph, button_type, long_pressed: (v_cruise_kph, button_type, long_pressed)
  helper._update_cruise_state = lambda CS, CC, v_cruise_kph: v_cruise_kph
  helper._add_log = lambda log: None

  helper._paddle_decel_active = False
  helper._activate_cruise = 0
  helper._cancel_timer = 0
  helper.autoCruiseControl = 1
  helper.button_cnt = 0
  helper.autoCruiseControl_cancel_timer = 0
  helper._cruise_cancel_state = False
  helper._lat_enabled = False
  helper._pause_auto_speed_up = True
  helper._soft_hold_active = 0
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_ready = False
  helper._v_cruise_kph_at_brake = cruise_speed_at_brake
  helper._cruise_speed_initialized = cruise_speed_initialized
  helper._cruise_button_mode = cruise_button_mode
  helper._carrot_cruise_mode = 0
  helper._cruise_speed_unit = 10
  helper._cruise_speed_min = 5
  helper._paddle_mode = 0
  helper.v_ego_kph_set = 70
  helper.carrot_cruise_active = carrot_cruise_active
  helper.autoRoadSpeedOnEngage = False
  helper.nRoadLimitSpeed = 0
  helper._road_limit_live = True
  helper._last_engaged_kph = 0
  helper._paddle_highway = False

  CS = car.CarState(cruiseState={"standstill": False})
  CC = car.CarControl(enabled=cruise_enabled)
  return helper, CS, CC


@pytest.mark.parametrize("cruise_button_mode, button_kph", [(0, 81), (2, 81)])
def test_accel_exits_carrot_cruise_without_increasing_speed(cruise_button_mode, button_kph):
  helper, CS, CC = make_cruise_helper(
    button_kph,
    cruise_button_mode,
    carrot_cruise_active=True,
    cruise_enabled=True,
    cruise_speed_initialized=False,
    cruise_speed_at_brake=90,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert not helper.carrot_cruise_active
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("cruise_button_mode, expected_speed", [(0, 81), (2, 90)])
@pytest.mark.parametrize("helper_state", ["resume_speed", "uninitialized"])
def test_accel_always_increases_speed_while_cruise_is_on(cruise_button_mode, expected_speed, helper_state):
  helper, CS, CC = make_cruise_helper(
    81,
    cruise_button_mode,
    carrot_cruise_active=False,
    cruise_enabled=True,
    cruise_speed_initialized=helper_state != "uninitialized",
    cruise_speed_at_brake=95 if helper_state == "resume_speed" else 0,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == expected_speed
  assert helper._cruise_speed_initialized
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("cruise_speed_at_brake, expected_speed", [(75, 80), (90, 90)])
def test_accel_restores_at_least_brake_speed_while_cruise_is_off(cruise_speed_at_brake, expected_speed):
  helper, CS, CC = make_cruise_helper(
    81,
    cruise_button_mode=0,
    carrot_cruise_active=False,
    cruise_enabled=False,
    cruise_speed_at_brake=cruise_speed_at_brake,
  )

  assert helper._update_cruise_buttons(CS, CC, 80) == expected_speed
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("enabled_option, road_limit, initialized, expected", [
  (True, 50, False, 50),    # first engage from a stop: current speed 5 -> road limit
  (True, 50, True, 80),     # resuming a higher set speed is kept
  (True, 0, False, 5),      # unknown limit: current speed as before
  (False, 50, False, 5),    # option off
])
def test_resume_engage_starts_at_the_road_limit(enabled_option, road_limit, initialized, expected):
  helper, CS, CC = make_cruise_helper(81, 0, carrot_cruise_active=False, cruise_enabled=False, cruise_speed_initialized=initialized)
  helper.v_ego_kph_set = 0
  helper.autoRoadSpeedOnEngage, helper.nRoadLimitSpeed = enabled_option, road_limit
  assert helper._update_cruise_buttons(CS, CC, 80) == expected


@pytest.mark.parametrize("cruise_button_mode", [0, 2])
def test_accel_keeps_initialized_speed_without_brake_snapshot_while_cruise_is_off(cruise_button_mode):
  helper, CS, CC = make_cruise_helper(81, cruise_button_mode, carrot_cruise_active=False, cruise_enabled=False)

  assert helper._update_cruise_buttons(CS, CC, 80) == 80


@pytest.mark.parametrize(('action', 'expected'), [('accelCruise', 81), ('decelCruise', 79)])
def test_bluetooth_uses_cruise_button_steps(action, expected):
  helper, CS, CC = make_cruise_helper(81, 0, False, True)
  helper._prepare_buttons = VCruiseCarrot._prepare_buttons.__get__(helper)
  helper.button_cnt = 0
  helper.button_long_time = 50
  helper.long_pressed = False
  helper._cruise_speed_unit_basic = 1
  helper._cruise_button_long_delay = 50
  helper.is_metric = True
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: action if allowed else None)
  CS.canValid = True
  CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  CS.cruiseSpeedBigStep = True  # A physical stalk's big-step bit must not affect HID.
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper.button_cnt == 0
  assert len(CS.buttonEvents) == 0  # No fake CAN/CarState events.


@pytest.mark.parametrize('block', ['can', 'available', 'gear', 'button', 'held'])
def test_bluetooth_does_not_override_vehicle_button_or_gate(block):
  helper, CS, CC = make_cruise_helper(81, 0, False, True)
  helper.button_cnt = int(block == 'held')
  CS.canValid = block != 'can'
  CS.cruiseState.available = block != 'available'
  CS.gearShifter = 'park' if block == 'gear' else 'drive'
  if block == 'button':
    CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  allowed_values = []
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: allowed_values.append(allowed))
  helper._update_cruise_buttons(CS, CC, 80)
  assert allowed_values == [False]


def test_bluetooth_paddle_decel_uses_ready_path_independent_of_physical_paddle_mode():
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, 0, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'paddleDecel' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  calls = []
  helper._cruise_control = lambda *args: calls.append(args[:2])
  helper._update_cruise_buttons(CS, CC, 80)
  assert calls == [(-2, -1)]
  assert helper._paddle_decel_active
  assert helper._paddle_mode == 0


def test_bluetooth_gap_cycles_even_with_pcm_gap():
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, ButtonType.gapAdjustCruise, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'gapAdjustCruise' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  CS.pcmCruiseGap = 4
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=True)
  values = {'LongitudinalPersonalityMax': 4, 'CruiseGapLevels': 4, 'LongitudinalPersonality': 3}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  helper._update_cruise_buttons(CS, CC, 80)
  assert values['LongitudinalPersonality'] != 3


@pytest.mark.parametrize('initial', [False, True])
def test_bluetooth_carrot_cruise_enters_existing_mode_without_toggling_or_speed_change(initial):
  helper, CS, CC = make_cruise_helper(80, 0, initial, True)
  helper.button_cnt = 0
  helper._prepare_buttons = lambda *args: (80, 0, False)
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'carrotCruise' if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  calls = []
  helper._cruise_control = lambda *args: calls.append(args)
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper.carrot_cruise_active
  assert not helper._paddle_decel_active
  assert calls == []


def make_remote_helper(action, enabled=False):
  helper, CS, CC = make_cruise_helper(80, 0, False, enabled)
  helper._prepare_buttons = VCruiseCarrot._prepare_buttons.__get__(helper)
  helper.button_long_time = helper._cruise_button_long_delay = 50
  helper.long_pressed = False
  helper._cruise_speed_unit_basic = 1
  helper.is_metric = True
  helper._cancel_button_mode = 0
  helper._lfa_button_mode = 0
  helper.useLaneLineSpeed = 50
  helper.useLaneLineSpeedApply = 0
  helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: action if allowed else None)
  CS.canValid = CS.cruiseState.available = True
  CS.gearShifter = 'drive'
  return helper, CS, CC


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise', 'accelCruise', 'decelCruise'])
@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('mode', [0, 2])
@pytest.mark.parametrize('long_press', [False, True])
def test_vw_set_resume_are_distinct_from_speed_adjustment(physical, enabled, mode, long_press):
  from opendbc.car.volkswagen.carstate import CarState
  from opendbc.car.volkswagen.values import CAR

  candidate = CAR.VOLKSWAGEN_ID4_MK1
  vw = CarState(car.CarParams(carFingerprint=candidate, flags=int(candidate.config.flags), transmissionType='direct'))
  buttons = vw.CCP.BUTTONS
  cp = SimpleNamespace(vl={})
  for button in buttons:
    cp.vl.setdefault(button.can_addr, {})[button.can_msg] = 0
  source = next(button for button in buttons if button.event_type == getattr(ButtonType, physical))
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper._cruise_button_mode = mode
  helper._v_cruise_kph_at_brake = 95
  helper._cruise_speed_initialized = False
  helper._cruise_cancel_state = True
  helper.autoCruiseControl_cancel_timer = 100
  speed = 80

  for pressed in [True] * (52 if long_press else 3) + [False]:
    cp.vl[source.can_addr][source.can_msg] = source.values[0] if pressed else 0
    CS.buttonEvents = vw.create_button_events(cp, buttons)
    speed = helper._update_cruise_buttons(CS, CC, speed)

  increase = physical in ('resumeCruise', 'accelCruise')
  if physical == 'setCruise':
    expected = 70
  elif physical == 'resumeCruise':
    expected = 95
  elif long_press:
    expected = 90 if increase else 70
  elif not enabled:
    expected = 95 if increase else 70
  elif mode == 0:
    expected = 81 if increase else 79
  else:
    expected = 90 if increase else 70
  assert speed == expected
  assert helper._v_cruise_kph_at_brake == 0
  assert not helper._cruise_cancel_state
  assert helper.autoCruiseControl_cancel_timer == 0
  assert helper.button_cnt == 0
  if not long_press or physical in ('setCruise', 'resumeCruise'):
    assert helper._lat_enabled
    assert helper._cruise_speed_initialized
  assert vw.update_button_enable(CS.buttonEvents) is (physical in ('setCruise', 'resumeCruise'))

  # The real release must not add another short-press speed step after a hold.
  CS.buttonEvents = vw.create_button_events(cp, buttons)
  assert helper._update_cruise_buttons(CS, CC, speed) == speed
  assert not vw.update_button_enable(CS.buttonEvents)


@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('initialized,saved,expected', [(True, 0, 80), (True, 60, 60), (True, 95, 95), (False, 0, 70)])
def test_dedicated_resume_restores_saved_speed_without_increment(enabled, initialized, saved, expected):
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper._cruise_speed_initialized = initialized
  helper._v_cruise_kph_at_brake = saved
  CS.buttonEvents = [{'type': 'resumeCruise', 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper._cruise_speed_initialized
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise'])
def test_dedicated_set_resume_hold_is_one_action_on_release(physical):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._v_cruise_kph_at_brake = 95
  CS.cruiseSpeedBigStep = True
  CS.buttonEvents = [{'type': physical, 'pressed': True}]
  speed = helper._update_cruise_buttons(CS, CC, 80)
  assert speed == 80
  CS.buttonEvents = []
  for _ in range(200):
    assert helper._update_cruise_buttons(CS, CC, speed) == 80
  CS.buttonEvents = [{'type': physical, 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, speed) == (70 if physical == 'setCruise' else 95)
  assert helper.button_cnt == 0


@pytest.mark.parametrize('physical', ['setCruise', 'resumeCruise'])
def test_dedicated_buttons_leave_hold_ready_and_carrot_modes(physical):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._soft_hold_active = 2
  helper._cruise_ready = helper._paddle_decel_active = helper.carrot_cruise_active = True
  CS.buttonEvents = [{'type': physical, 'pressed': False}]
  assert helper._update_cruise_buttons(CS, CC, 80) == (70 if physical == 'setCruise' else 80)
  assert helper._soft_hold_active == 0
  assert not helper._cruise_ready
  assert not helper._paddle_decel_active
  assert not helper.carrot_cruise_active
  assert helper._lat_enabled


@pytest.mark.parametrize('physical,expected', [('setCruise', 70), ('resumeCruise', 95)])
def test_explicit_set_resume_speed_wins_over_same_frame_automatic_speed(physical, expected):
  helper, CS, CC = make_remote_helper(None, enabled=False)
  helper._v_cruise_kph_at_brake = 95
  CS.buttonEvents = [{'type': physical, 'pressed': False}]

  def automatic_update(CS, CC, speed):
    helper._activate_cruise = -1
    return 40

  helper._update_cruise_state = automatic_update
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper._activate_cruise == -1


@pytest.mark.parametrize('action', ['accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong'])
@pytest.mark.parametrize('auto_cruise', [0, 1])
def test_remote_cruise_buttons_request_engagement_independently_of_auto_cruise(action, auto_cruise):
  helper, CS, CC = make_remote_helper(action)
  helper.autoCruiseControl = auto_cruise
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == 1
  assert helper._lat_enabled
  assert helper.button_cnt == 0
  assert not CS.buttonEvents


@pytest.mark.parametrize('block', ['brake', 'gas', 'hold', 'steering', 'gear', 'can', 'unavailable', 'physical_cancel', 'negative_request'])
@pytest.mark.parametrize('action', ['accelCruise', 'decelCruiseLong'])
def test_remote_engagement_preserves_interlocks_and_physical_priority(block, action):
  helper, CS, CC = make_remote_helper(action)
  CS.brakePressed = block == 'brake'
  CS.gasPressed = block == 'gas'
  helper._hold_interlock_active = block == 'hold'
  helper._steering_interlock_active = block == 'steering'
  if block == 'gear':
    CS.gearShifter = 'park'
  if block == 'can':
    CS.canValid = False
  if block == 'unavailable':
    CS.cruiseState.available = helper._cruise_available = False
  if block == 'physical_cancel':
    CS.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  if block == 'negative_request':
    helper._activate_cruise = -1
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise <= 0


@pytest.mark.parametrize('block', [None, 'doorOpen', 'seatbeltUnlatched', 'accFaulted'])
def test_remote_engagement_reaches_existing_state_machine_without_bypassing_no_entry(block):
  from openpilot.selfdrive.car.car_specific import CarSpecificEvents
  from openpilot.selfdrive.selfdrived.state import StateMachine
  helper, CS, CC = make_remote_helper('accelCruise')
  helper.autoCruiseControl = 0
  if block:
    setattr(CS, block, True)
  helper._update_cruise_buttons(CS, CC, 80)
  CS.activateCruise = helper._activate_cruise  # card.py publishes this existing field.
  car_events = CarSpecificEvents(SimpleNamespace(pcmCruise=False, openpilotLongitudinalControl=True))
  events = car_events.create_common_events(CS, car.CarState(), pcm_enable=False)
  enabled, _ = StateMachine().update(events)
  assert enabled is (block is None)


@pytest.mark.parametrize('action,expected', [('accelCruiseLong', 90), ('decelCruiseLong', 80)])
def test_remote_long_speed_action_is_one_native_step_without_held_state(action, expected):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  assert helper._update_cruise_buttons(CS, CC, 83) == expected
  assert helper.button_cnt == 0
  assert not helper.long_pressed
  assert helper._activate_cruise == 0
  helper.bluetooth_commands = SimpleNamespace(read=lambda **_: None)
  assert helper._update_cruise_buttons(CS, CC, expected) == expected


@pytest.mark.parametrize('action', ['accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong'])
def test_remote_repeat_cannot_reengage_disabled_cruise(action):
  helper, CS, CC = make_remote_helper(action, enabled=False)
  helper.bluetooth_commands.is_repeat = True
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper._activate_cruise == 0
  assert not helper._lat_enabled


def test_remote_gap_long_cycles_driving_mode_without_changing_gap():
  helper, CS, CC = make_remote_helper('gapAdjustCruiseLong', enabled=True)
  values = {'MyDrivingMode': 4, 'LongitudinalPersonality': 2}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert values == {'MyDrivingMode': 1, 'LongitudinalPersonality': 2}


@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('enabled', [False, True])
def test_lfa_carrot_short_press_toggles_only_in_parallax_modes(mode, enabled):
  helper, CS, CC = make_remote_helper(None, enabled=enabled)
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = mode
  for expected in (True, mode == 0, True):
    before = helper.carrot_cruise_active
    for pressed in (True, None, False, False):
      CS.buttonEvents = [] if pressed is None else [{'type': 'lfaButton', 'pressed': pressed}]
      assert helper._update_cruise_buttons(CS, CC, 80) == 80
      assert helper.carrot_cruise_active == (expected if pressed is False else before)
      assert helper._activate_cruise == 0
      assert not helper._lat_enabled


@pytest.mark.parametrize('mode', [1, 2])
def test_parallax_lfa_toggle_around_speed_adjustments(mode):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = mode
  speed = 80
  for button, target, active in [
    ('lfaButton', 80, True), ('accelCruise', 81, True), ('decelCruise', 80, True),
    ('lfaButton', 80, False), ('accelCruise', 81, False), ('decelCruise', 80, False),
  ]:
    for pressed in (True, False):
      CS.buttonEvents = [{'type': button, 'pressed': pressed}]
      speed = helper._update_cruise_buttons(CS, CC, speed)
    assert (speed, helper.carrot_cruise_active) == (target, active)
    assert helper._activate_cruise == 0


@pytest.mark.parametrize('mode', [1, 2])
def test_lfa_long_release_keeps_parallax_selection(mode):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = mode
  helper.carrot_cruise_active = True
  for pressed in [True] + [None] * 85 + [False]:
    CS.buttonEvents = [] if pressed is None else [{'type': 'lfaButton', 'pressed': pressed}]
    assert helper._update_cruise_buttons(CS, CC, 80) == 80
    assert helper.carrot_cruise_active
  assert helper.useLaneLineSpeedApply == 50


@pytest.mark.parametrize('button_mode', [2, 3])
def test_legacy_carrot_down_selects_and_up_exits_at_current_speed(button_mode):
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper._lfa_button_mode = 2
  helper._cruise_button_mode = button_mode
  for button, expected in [('decelCruise', True), ('accelCruise', False)]:
    for pressed in (True, False):
      CS.buttonEvents = [{'type': button, 'pressed': pressed}]
      assert helper._update_cruise_buttons(CS, CC, 70) == 70
    assert helper.carrot_cruise_active == expected


def test_lfa_auto_mode_pauses_and_resumes_without_engagement_or_fixed_deceleration():
  from openpilot.selfdrive.car.parallax_auto import ParallaxAuto
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper.parallax_auto = ParallaxAuto()
  helper._lfa_button_mode = helper._cruise_button_mode = 2
  helper._carrot_cruise_mode = 3
  speed = 70
  assert helper.parallax_auto.paused
  for button, target, paused in [('lfaButton', 70, False), ('decelCruise', 60, False),
                                 ('accelCruise', 70, False), ('lfaButton', 70, True)]:
    for pressed in (True, False):
      CS.buttonEvents = [{'type': button, 'pressed': pressed}]
      speed = helper._update_cruise_buttons(CS, CC, speed)
    assert (speed, helper.parallax_auto.paused) == (target, paused)
    assert not helper.carrot_cruise_active and not helper._activate_cruise


def test_remote_lfa_short_and_long_follow_existing_distinct_handlers():
  helper, CS, CC = make_remote_helper('lfaButton', enabled=True)
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._lat_enabled
  helper.bluetooth_commands = SimpleNamespace(read=lambda **_: 'lfaButtonLong')
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper.useLaneLineSpeedApply == 50
  assert helper._lat_enabled


@pytest.mark.parametrize('action,lat_enabled', [('cancel', True), ('cancelLong', False)])
def test_remote_cancel_actions_disengage_even_with_auto_cruise_disabled(action, lat_enabled):
  helper, CS, CC = make_remote_helper(action, enabled=True)
  helper._lat_enabled = True
  helper.autoCruiseControl = 0
  helper.autoCruiseControl_cancel_timer = 2000
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == BLUETOOTH_CANCEL
  assert helper._lat_enabled is lat_enabled
  assert helper._cruise_cancel_state


def test_remote_set_keeps_soft_hold_cancel_behavior():
  helper, CS, CC = make_remote_helper('decelCruise')
  helper._soft_hold_active = 2
  helper._update_cruise_buttons(CS, CC, 80)
  assert helper._activate_cruise == -1


@pytest.mark.parametrize('pcm', [False, True])
def test_remote_cancel_reaches_existing_disengagement_state_machine(pcm):
  from openpilot.cereal import log
  from openpilot.selfdrive.car.car_specific import CarSpecificEvents
  from openpilot.selfdrive.selfdrived.state import StateMachine
  helper, CS, CC = make_remote_helper('cancelLong', enabled=True)
  helper._update_cruise_buttons(CS, CC, 80)
  CS.activateCruise = helper._activate_cruise
  CS.cruiseState.enabled = pcm
  previous = car.CarState(cruiseState={'enabled': pcm})
  car_events = CarSpecificEvents(SimpleNamespace(pcmCruise=pcm, openpilotLongitudinalControl=not pcm))
  events = car_events.create_common_events(CS, previous, pcm_enable=pcm)
  state = StateMachine()
  state.state = log.SelfdriveState.OpenpilotState.enabled
  enabled, _ = state.update(events)
  assert not enabled


def test_auto_hold_blocks_automatic_cruise_activation():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = True
  helper._hold_interlock_active = True
  helper._steering_interlock_active = False
  helper._activate_cruise = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (test)")

  assert helper._activate_cruise == 0


def test_large_steering_angle_blocks_automatic_cruise_activation():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = True
  helper._activate_cruise = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (speed)")

  assert helper._activate_cruise == 0


@pytest.mark.parametrize(("cruise_available", "expected_activate"), [(False, 0), (True, 1)])
def test_cruise_availability_gates_automatic_activation(cruise_available, expected_activate):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = cruise_available
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = False
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_active = 0
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper._add_log = lambda log: None

  helper._cruise_control(1, -1, "Cruise on (test)")

  assert helper._activate_cruise == expected_activate


def test_soft_hold_does_not_arm_when_cruise_is_unavailable():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = False
  helper._cruise_cancel_state = False
  helper.autoCruiseControl_cancel_timer = 0

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=False),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == 0
  assert helper._soft_hold_active == 0


@pytest.mark.parametrize(("cancel_timer", "expected_count", "expected_active"), [
  (1, 0, 0),
  (0, 61, 1),
])
def test_post_shift_cancel_timer_gates_soft_hold(cancel_timer, expected_count, expected_active):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = False
  helper._cruise_cancel_state = False
  helper.autoCruiseControl_cancel_timer = cancel_timer

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == expected_count
  assert helper._soft_hold_active == expected_active


@pytest.mark.parametrize(("soft_hold_on_cancel", "expected_count", "expected_active"), [
  (False, 0, 0),
  (True, 61, 1),
])
def test_cancel_state_soft_hold_policy(soft_hold_on_cancel, expected_count, expected_active):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper.CP = SimpleNamespace(pcmCruise=False)
  helper.autoCruiseControl = 1
  helper.enabled_last = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = 60
  helper._soft_hold_count = 60
  helper._soft_hold_active = 0
  helper.soft_hold_on_cancel = soft_hold_on_cancel
  helper._cruise_cancel_state = True
  helper.autoCruiseControl_cancel_timer = 0

  CS = SimpleNamespace(
    gasPressed=False,
    brakePressed=True,
    vEgo=0.0,
    gearShifter=car.CarState.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  helper._prepare_brake_gas(CS, car.CarControl(enabled=False))

  assert helper._soft_hold_count == expected_count
  assert helper._soft_hold_active == expected_active


def test_soft_hold_on_cancel_keeps_cancel_state_while_engaging():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = True
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_active = 1
  helper.soft_hold_on_cancel = True
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper._add_log = lambda log: None

  helper._engage_soft_hold()

  assert helper._soft_hold_active == 2
  assert helper._cruise_cancel_state
  assert helper._activate_cruise == 1


@pytest.mark.parametrize(("cancel_state", "expected_activate"), [
  (False, 0),
  (True, -1),
])
def test_gas_releases_cancel_soft_hold_to_cruise_off(cancel_state, expected_activate):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._cruise_available = True
  helper._hold_interlock_active = False
  helper._steering_interlock_active = False
  helper._cruise_cancel_state = cancel_state
  helper._cancel_timer = 0
  helper._activate_cruise = 0
  helper._soft_hold_count = 0
  helper._soft_hold_active = 2
  helper.autoCruiseControl = 1
  helper.autoCruiseControl_cancel_timer = 0
  helper.disengage_on_accelerator = False
  helper._cruise_ready = False
  helper._paddle_decel_active = False
  helper.carrot_cruise_active = False
  helper._gas_pressed_count = -1
  helper._gas_pressed_count_last = 0
  helper._gas_pressed_value = 0
  helper._gas_tok_timer = 40
  helper._gas_tok = False
  helper._brake_pressed_count = -1
  helper._add_log = lambda log: None

  CS = SimpleNamespace(gasPressed=True, gas=0.2, brakePressed=False)
  helper._prepare_brake_gas(CS, car.CarControl(enabled=True))

  assert helper._soft_hold_active == 0
  assert helper._cruise_cancel_state is cancel_state
  assert helper._activate_cruise == expected_activate


@pytest.mark.parametrize(("brake_hold_active", "parking_brake", "active"), [
  (False, False, False),
  (True, False, True),
  (False, True, True),
  (True, True, True),
])
def test_cruise_hold_interlock_sources(brake_hold_active, parking_brake, active):
  CS = car.CarState(brakeHoldActive=brake_hold_active, parkingBrake=parking_brake)

  assert is_hold_interlock_active(CS) is active


@pytest.mark.parametrize("maximum,requested,expected", [
  (4, 4, 4), (3, 4, 3), (4, 2, 2), (3, 2, 2), (4, 3, 3),
  (3, 0, 3), (4, 0, 4), (0, 4, 3), (4, 99, 4), (3, 1, 2),
])
def test_gap_cycle_limits(maximum, requested, expected):
  assert cruise_gap_levels(requested, maximum) == expected


@pytest.mark.parametrize("maximum,requested,pcm_gap,expected", [
  (4, 2, 0, [1, 0, 1, 0]),
  (4, 2, 4, [1, 0, 1, 0]),
  (4, 3, 4, [2, 1, 0, 2]),
  (3, 2, 3, [1, 0, 1, 0]),
  (4, 4, 0, [3, 2, 1, 0]),
  (3, 4, 0, [2, 1, 0, 2]),
])
def test_gap_button_cycles_selected_levels(maximum, requested, pcm_gap, expected):
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, False)
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=True)
  values = {"LongitudinalPersonalityMax": maximum, "CruiseGapLevels": requested, "LongitudinalPersonality": 0}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  CS.pcmCruiseGap = pcm_gap
  for personality in expected:
    assert helper._update_cruise_buttons(CS, CC, 80) == 80
    assert values["LongitudinalPersonality"] == personality
  assert values["CruiseGapLevels"] == requested


@pytest.mark.parametrize("openpilot_long,requested,pcm_gap,current,expected", [
  (True, 2, 4, 3, 1),  # Reducing from TF4 enters TF2 on the next press.
  (True, 4, 3, 0, 3),  # openpilot long cycles its own gap: the camera's gap is still old on the release frame (12-12).
  (True, 4, 4, 3, 2),  # pressed at TF4 with the camera still at 4: one step down, not lost.
  (False, 2, 4, 0, 3),  # Stock ACC owns its gap cycle.
  (False, 2, 0, 0, 3),
  (True, 4, 9, 0, 3),  # Invalid OEM values cannot create an invalid enum.
])
def test_gap_button_reduction_and_oem_gap(openpilot_long, requested, pcm_gap, current, expected):
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, False)
  helper.CP = SimpleNamespace(openpilotLongitudinalControl=openpilot_long)
  values = {"LongitudinalPersonalityMax": 4, "CruiseGapLevels": requested, "LongitudinalPersonality": current}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  CS.pcmCruiseGap = pcm_gap
  helper._update_cruise_buttons(CS, CC, 80)
  assert values["LongitudinalPersonality"] == expected


def test_gap_long_press_still_changes_driving_mode():
  helper, CS, CC = make_cruise_helper(80, 0, False, True)
  helper._prepare_buttons = lambda CS, speed, remote=None: (speed, ButtonType.gapAdjustCruise, True)
  values = {"MyDrivingMode": 4, "LongitudinalPersonality": 1}
  helper.params = SimpleNamespace(get_int=values.__getitem__, put_int_nonblocking=values.__setitem__)
  helper._update_cruise_buttons(CS, CC, 80)
  assert values == {"MyDrivingMode": 1, "LongitudinalPersonality": 1}


def make_paddle_stop_helper(v_ego, x_state=2, d_rel=0., v_rel=0., resume=0):
  helper, CS, CC = make_cruise_helper(30, 0, False, True)
  del helper._update_cruise_state  # the real one, not the button-test stub
  helper._paddle_decel_active = resume == 0
  helper._paddle_resume_kph, helper._paddle_resume_cnt = resume, 0
  helper._brake_pressed_count = helper._gas_pressed_count = -2
  helper._gas_tok, helper._gas_tok_timer, helper.disengage_on_accelerator = False, 100, False
  helper.xState, helper.d_rel, helper.v_rel = x_state, d_rel, v_rel
  helper.v_ego_kph_set = round(v_ego * 3.6)
  helper._auto_speed_up = lambda v_cruise_kph: v_cruise_kph
  CS.vEgo = v_ego
  return helper, CS, CC


@pytest.mark.parametrize("v_ego, x_state, d_rel, v_rel, active, speed, resume", [
  (0.3, 5, 0., 0., False, 30, 0),       # stopped at the light: keep the set speed (11-02 19:22 went to 5 km/h)
  (0.3, 2, 8., -0.3, False, 30, 0),     # stopped behind a stopped lead
  (0.3, 2, 0., 0., True, 30, 0),        # nothing to hand off to: stay stopped by the paddle
  (8.0, 3, 0., 0., False, 29, 30),      # slowing for the light: hold current speed, restore once stopped
  (8.0, 2, 30., 0., True, 30, 0),       # a moving lead does not cancel the stop request
])
def test_paddle_stop_hands_off_and_keeps_set_speed(v_ego, x_state, d_rel, v_rel, active, speed, resume):
  helper, CS, CC = make_paddle_stop_helper(v_ego, x_state, d_rel, v_rel)
  assert helper._update_cruise_state(CS, CC, 30) == speed
  assert (helper._paddle_decel_active, helper._paddle_resume_kph) == (active, resume)


def test_paddle_stop_hand_off_keeps_plain_python_types_for_carstate():
  # IONIQ 9 11-16: a numpy set speed (np.clip) made paddleStopActive a numpy.bool and capnp killed card
  import numpy as np
  helper, CS, CC = make_paddle_stop_helper(8.0, x_state=3)
  helper._update_cruise_state(CS, CC, np.float64(30.))
  assert type(helper._paddle_resume_kph) is float and helper._paddle_resume_kph == 30.
  car.CarState.new_message().paddleStopActive = bool(helper._paddle_decel_active or helper._paddle_resume_kph > 0)


def test_paddle_stop_restores_set_speed_once_stopped():
  helper, CS, CC = make_paddle_stop_helper(0.0, x_state=5, resume=30)
  assert helper._update_cruise_state(CS, CC, 5) == 30
  assert helper._paddle_resume_kph == 0


def test_paddle_stop_restores_set_speed_when_the_light_turns_green_before_stopping():
  helper, CS, CC = make_paddle_stop_helper(8.0, x_state=3, resume=60)
  assert helper._update_cruise_state(CS, CC, 29) == 29  # still asked to stop: hold
  helper.xState = 2
  speeds = [helper._update_cruise_state(CS, CC, 29) for _ in range(101)]
  assert speeds[:100] == [29] * 100 and speeds[100] == 60 and helper._paddle_resume_kph == 0


@pytest.mark.parametrize("last, road_limit, expected", [
  (64, 60, 64),   # RES+ returns to the set speed last used while engaged (11-05: a SET- at a stop had left 5)
  (40, 60, 40),   # even below the road limit
  (0, 50, 50),    # nothing used yet this drive: the road limit as before
])
def test_resume_engage_returns_to_last_engaged_speed(last, road_limit, expected):
  helper, CS, CC = make_cruise_helper(81, 0, carrot_cruise_active=False, cruise_enabled=False, cruise_speed_initialized=False)
  helper.v_ego_kph_set = 0
  helper.autoRoadSpeedOnEngage, helper.nRoadLimitSpeed, helper._last_engaged_kph = True, road_limit, last
  assert helper._update_cruise_buttons(CS, CC, 5) == expected


@pytest.mark.parametrize("v_ego, road_limit, expected", [
  (0, 60, 60),    # at a stop SET- used to give 5 km/h
  (80, 60, 60),   # SET- takes the road limit, not the current speed
  (0, 0, 5),      # unknown limit: current speed as before
  (45, 0, 45),
])
def test_set_engage_starts_at_the_road_limit(v_ego, road_limit, expected):
  helper, CS, CC = make_cruise_helper(81, 0, carrot_cruise_active=False, cruise_enabled=False)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, ButtonType.decelCruise, False)
  helper.v_ego_kph_set, helper.nRoadLimitSpeed, helper._last_engaged_kph = v_ego, road_limit, 64
  helper.autoRoadSpeedOnEngage = True
  assert helper._update_cruise_buttons(CS, CC, 64) == expected


@pytest.mark.parametrize("v_ego, expected", [(80, 80), (0, 5)])
def test_set_engage_without_the_option_starts_at_the_current_speed(v_ego, expected):
  # AutoRoadSpeedOnEngage off (default): SET- engages at the current speed like carrot-wip, a known limit or not
  helper, CS, CC = make_cruise_helper(81, 0, carrot_cruise_active=False, cruise_enabled=False)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, ButtonType.decelCruise, False)
  helper.v_ego_kph_set, helper.nRoadLimitSpeed, helper._last_engaged_kph = v_ego, 60, 64
  assert helper._update_cruise_buttons(CS, CC, 64) == expected


@pytest.mark.parametrize("frame, cancel_latched, requested", [(50, False, True), (51, False, False), (50, True, False)])
def test_stock_cruise_adopt_engages_at_the_stock_set_speed(frame, cancel_latched, requested):
  helper, CS, CC = make_cruise_helper(70, 0, carrot_cruise_active=False, cruise_enabled=False)
  helper.autoCruiseControl = 0  # restart hand-over does not depend on automatic engage settings
  helper._cruise_cancel_state = cancel_latched  # a cancel given since the restart blocks the hand-over
  helper.frame, helper.stock_adopt_kph = frame, 87.
  assert helper._adopt_stock_cruise(CC, 70) == 87.
  assert helper._activate_cruise == (1 if requested else 0)


def test_stock_cruise_adopt_respects_interlocks_and_stops_once_engaged():
  helper, CS, CC = make_cruise_helper(70, 0, carrot_cruise_active=False, cruise_enabled=False)
  helper.frame, helper.stock_adopt_kph = 50, 87.
  helper._steering_interlock_active = True
  helper._adopt_stock_cruise(CC, 70)
  assert helper._activate_cruise == 0
  CC = car.CarControl(enabled=True)
  helper._steering_interlock_active = False
  assert helper._adopt_stock_cruise(CC, 70) == 70 and helper._activate_cruise == 0


def paddle_helper(cruise_enabled=True, highway=False):
  helper, CS, CC = make_cruise_helper(70, 0, carrot_cruise_active=False, cruise_enabled=cruise_enabled)
  helper._paddle_mode, helper._paddle_highway, helper._paddle_resume_kph = 2, highway, 0
  return helper, CS, CC


def press(helper, CS, CC, button):
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, button, False)
  helper._activate_cruise = 0
  return helper._update_cruise_buttons(CS, CC, 70)


def test_minus_paddle_requests_a_stop_and_plus_cancels_it():
  helper, CS, CC = paddle_helper()
  press(helper, CS, CC, ButtonType.paddleLeft)
  assert helper._paddle_decel_active and helper._activate_cruise == -2
  press(helper, CS, CC, ButtonType.paddleRight)
  assert not helper._paddle_decel_active and helper._paddle_resume_kph == 0


def test_plus_paddle_after_hand_off_restores_the_set_speed_and_reengages():
  helper, CS, CC = paddle_helper(cruise_enabled=False)
  helper._paddle_resume_kph = 80
  assert press(helper, CS, CC, ButtonType.paddleRight) == 80
  assert helper._paddle_resume_kph == 0 and helper._activate_cruise == 1


def test_plus_paddle_without_a_stop_does_nothing():
  helper, CS, CC = paddle_helper()
  assert press(helper, CS, CC, ButtonType.paddleRight) == 70
  assert not helper._paddle_decel_active and helper._activate_cruise == 0


def test_paddle_stop_is_ignored_on_a_motorway():
  helper, CS, CC = paddle_helper(highway=True)
  press(helper, CS, CC, ButtonType.paddleLeft)
  assert not helper._paddle_decel_active and helper._activate_cruise == 0


class CardSM(dict):  # card's SubMaster: carrotNavi but no carState (card publishes it)
  def __init__(self, category):
    now, known = time.monotonic(), category is not None
    lane = SimpleNamespace(meta=SimpleNamespace(present=known, receivedMonoTimeNanos=int(now * 1e9)),
                           roadCategory=category or 0, roadCategoryValid=known)
    super().__init__(carControl=car.CarControl(), carrotNavi=SimpleNamespace(
      schemaVersion=1, connected=True, sessionId='test', navigationStatus=SimpleNamespace(meta=SimpleNamespace(present=False)),
      laneCurrent=lane))
    self.seen = self.valid = self.alive = {'carrotNavi': known, 'carControl': False}
    self.recv_time = {'carrotNavi': now}


@pytest.mark.parametrize('category,hda,ignored', [(None, True, True), (None, False, False), (8, True, False)])
def test_paddle_motorway_falls_back_to_hda_only_when_carrot_navi_cannot_say(category, hda, ignored):
  helper, _, CC = paddle_helper()
  CS = car.CarState(cruiseState={"standstill": False}, gearShifter="drive", naviMotorway=hda, canValid=True)
  helper.v_cruise_kph, helper.frame = 70, 0
  helper.update_params = lambda is_metric: None
  helper._update_carrot_man = lambda sm: None
  with pytest.raises(KeyError, match='longitudinalPlan'):  # stop right after the motorway test in update_v_cruise
    helper.update_v_cruise(CS, CardSM(category), True)
  assert helper._paddle_highway is ignored
  press(helper, CS, CC, ButtonType.paddleLeft)
  assert helper._paddle_decel_active is (not ignored)
  assert helper._activate_cruise == (0 if ignored else -2)


def make_auto_speed_helper(upto, adjust, last, limit):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._add_log = lambda log: None
  helper._pause_auto_speed_up, helper.applyModelSpeed = False, 0.
  helper.autoSpeedUptoRoadSpeedLimit, helper.autoRoadSpeedAdjust = upto, adjust
  helper.autoRoadSpeedLimitOffset, helper.autoNaviSpeedSafetyFactor = -1, 1.
  helper.v_lead_kph, helper.d_rel = 0, 0
  helper.nRoadLimitSpeed_last, helper.nRoadLimitSpeed = last, limit
  return helper


@pytest.mark.parametrize('upto', [0., 1.])
def test_road_speed_adjust_lowers_cruise_without_auto_speed_up(upto):
  helper = make_auto_speed_helper(upto, .39, 100, 60)
  assert helper._auto_speed_up(110) == pytest.approx(90.5)  # 60*.39 + 110*.61
  assert helper.nRoadLimitSpeed_last == 60


def test_road_speed_follow_mode_stays_off_without_auto_speed_up():
  helper = make_auto_speed_helper(0., -1, 60, 100)
  assert helper._auto_speed_up(60) == 60


@pytest.mark.parametrize("live, car_limit, expected", [
  (True, 0, 60),    # navigation app / KISA live: its limit
  (False, 60, 60),  # the car reports a limit this cycle
  (False, 0, 100),  # every source quiet: the kept 60 is stale, so the current speed (was 60 from 100 km/h)
])
def test_set_engage_ignores_a_stale_road_limit(live, car_limit, expected):
  helper, CS, CC = make_cruise_helper(81, 0, carrot_cruise_active=False, cruise_enabled=False)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, ButtonType.decelCruise, False)
  helper.v_ego_kph_set, helper.nRoadLimitSpeed, helper._road_limit_live = 100, 60, live
  helper.autoRoadSpeedOnEngage = True
  CS.speedLimit = car_limit
  assert helper._update_cruise_buttons(CS, CC, 64) == expected


@pytest.mark.parametrize("live, expected", [(True, 50), (False, 5)])
def test_resume_engage_ignores_a_stale_road_limit(live, expected):
  helper, CS, CC = make_cruise_helper(81, 0, carrot_cruise_active=False, cruise_enabled=False, cruise_speed_initialized=False)
  helper.v_ego_kph_set = 0
  helper.autoRoadSpeedOnEngage, helper.nRoadLimitSpeed, helper._road_limit_live = True, 50, live
  assert helper._update_cruise_buttons(CS, CC, 80) == expected


@pytest.mark.parametrize("cluster, expected", [(50, 50), (0, 5)])
def test_resume_engage_falls_back_to_the_cluster_sign(cluster, expected):
  # 12-14 R37: no live navi/car limit at a stop, the cluster sign had shown 50 -> first RES+ starts at 50
  helper, CS, CC = make_cruise_helper(81, 0, carrot_cruise_active=False, cruise_enabled=False, cruise_speed_initialized=False)
  helper.v_ego_kph_set = 0
  helper.autoRoadSpeedOnEngage, helper.nRoadLimitSpeed, helper._road_limit_live = True, 50, False
  helper._cluster_limit_kph = cluster
  assert helper._update_cruise_buttons(CS, CC, 80) == expected


@pytest.mark.parametrize("live, car_limit, expected", [
  (False, 0, 50),   # no live source: the cluster sign
  (False, 60, 60),  # the car reports a limit this cycle: it stays first
  (True, 0, 60),    # navigation app / KISA live: it stays first
])
def test_set_engage_prefers_live_limits_over_the_cluster_sign(live, car_limit, expected):
  helper, CS, CC = make_cruise_helper(81, 0, carrot_cruise_active=False, cruise_enabled=False)
  helper._prepare_buttons = lambda CS, v_cruise_kph, remote=None: (v_cruise_kph, ButtonType.decelCruise, False)
  helper.v_ego_kph_set, helper.nRoadLimitSpeed, helper._road_limit_live = 100, 60, live
  helper.autoRoadSpeedOnEngage, helper._cluster_limit_kph = True, 50
  CS.speedLimit = car_limit
  assert helper._update_cruise_buttons(CS, CC, 64) == expected


def test_cluster_sign_is_held_150_m_after_it_blanks_and_not_by_time():
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._update_cluster_limit(car.CarState(clusterSpeedLimit=50., vEgo=10.))
  assert helper._cluster_limit_kph == 50

  blank_moving, blank_stopped = car.CarState(clusterSpeedLimit=0., vEgo=10.), car.CarState(clusterSpeedLimit=0., vEgo=0.)
  for _ in range(1000):  # 1000 cycles stopped: a stop never expires the sign
    helper._update_cluster_limit(blank_stopped)
  assert helper._cluster_limit_kph == 50
  for _ in range(1490):  # 149 m at 10 m/s, 100 Hz
    helper._update_cluster_limit(blank_moving)
  assert helper._cluster_limit_kph == 50
  for _ in range(20):    # past 150 m
    helper._update_cluster_limit(blank_moving)
  assert helper._cluster_limit_kph == 0

  helper._update_cluster_limit(car.CarState(clusterSpeedLimit=40., vEgo=10.))  # a new sign replaces it at once
  assert helper._cluster_limit_kph == 40


@pytest.mark.parametrize("active, external, live", [
  (0, False, False), (1, False, True), (2, False, True),  # navigation app (1, 2 with SDI) / KISA (2)
  (3, False, False), (4, False, False), (5, False, False), (6, False, False),  # stock-navi events keep an old value
  (5, True, True),  # an external route owns the limit even while a bump event is shown
])
def test_only_navigation_or_kisa_make_carrot_road_limit_live(monkeypatch, active, external, live):
  import openpilot.selfdrive.car.cruise as cruise
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  monkeypatch.setattr(cruise, "get_carrot_man", lambda sm: SimpleNamespace(
    nRoadLimitSpeed=30, activeCarrot=active, externalRouteActive=external, desiredSpeed=250,
    carrotCmdIndex=0, carrotCmd="", carrotArg=""))
  helper._update_carrot_man(None)
  assert helper._road_limit_live is live


@pytest.mark.parametrize("road, sign, live, expected", [
  (30, 50, False, 55),  # 505 seg 2: bump event kept boot 30, the sign shows 50 -> 50 * 1.1 (was 33)
  (60, 30, False, 33),  # 505 seg 25: an old 60 on a 30 road -> 33 (was 66)
  (60, 0, False, 20),   # nothing else known: a stale carrot_serv value no longer raises (carrot-wip 8ab916ca7)
  (40, 60, True, 44),   # a live navi/car limit stays first
])
def test_model_speed_cap_uses_the_live_limit_or_the_cluster_sign(road, sign, live, expected):
  helper = make_auto_speed_helper(0., 0., road, road)
  helper.applyModelSpeed, helper.model_v_kph = 1.1, 100.
  helper._road_limit_live, helper._cluster_limit_kph = live, sign
  helper._speed_up_limit = helper._live_road_limit(car.CarState())
  assert helper._auto_speed_up(20) == pytest.approx(expected)


@pytest.mark.parametrize("mode", [1, 2])
@pytest.mark.parametrize("button_mode,button,step,target", [
  (0, ButtonType.accelCruise, 81, 81), (2, ButtonType.accelCruise, 81, 90),
  (0, ButtonType.decelCruise, 79, 79), (2, ButtonType.decelCruise, 70, 70),
  (2, ButtonType.resumeCruise, 80, 95), (2, ButtonType.setCruise, 80, 70),
])
def test_parallax_speed_adjustment_keeps_carrot(mode, button_mode, button, step, target):
  helper, CS, CC = make_cruise_helper(step, button_mode, True, True, cruise_speed_at_brake=95)
  helper._carrot_cruise_mode = mode
  helper._prepare_buttons = lambda *args: (step, button, False)
  helper.is_metric = True
  assert helper._update_cruise_buttons(CS, CC, 80) == target
  assert helper.carrot_cruise_active
  assert helper._v_cruise_kph_at_brake == 0


@pytest.mark.parametrize("mode", [1, 2])
@pytest.mark.parametrize("enabled,active,standstill,expected", [
  (False, True, False, 80), (True, False, False, 81), (True, True, True, 80),
])
def test_parallax_plus_does_not_engage_or_skip_standstill(mode, enabled, active, standstill, expected):
  helper, CS, CC = make_cruise_helper(81, 0, active, enabled)
  helper._carrot_cruise_mode = mode
  CS.cruiseState.standstill = standstill
  assert helper._update_cruise_buttons(CS, CC, 80) == expected
  assert helper.carrot_cruise_active == (active and enabled)


def make_live_limit_helper(limit):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._add_log = lambda log: None
  helper._pause_auto_speed_up = False
  helper.autoSpeedUptoRoadSpeedLimit, helper.autoRoadSpeedAdjust = 0., 0.
  helper.autoRoadSpeedLimitOffset, helper.autoNaviSpeedSafetyFactor = -1, 1.
  helper.v_lead_kph, helper.d_rel = 0, 0
  helper.nRoadLimitSpeed_last = helper.nRoadLimitSpeed = limit
  return helper


@pytest.mark.parametrize("active, external, live", [
  (0, False, False), (1, False, True), (2, False, True),  # navigation app (1, 2 with SDI) / KISA (2)
  (3, False, False), (4, False, False), (5, False, False), (6, False, False),  # stock-navi events keep an old value
  (5, True, True),  # an external route owns the limit even while a bump event is shown
])
def test_only_navigation_or_kisa_make_carrot_road_limit_live(monkeypatch, active, external, live):
  import openpilot.selfdrive.car.cruise as cruise
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  monkeypatch.setattr(cruise, "get_carrot_man", lambda sm: SimpleNamespace(
    nRoadLimitSpeed=30, activeCarrot=active, externalRouteActive=external, desiredSpeed=250,
    carrotCmdIndex=0, carrotCmd="", carrotArg=""))
  helper._update_carrot_man(None)
  assert helper._road_limit_live is live


@pytest.mark.parametrize("road, live, car_limit, model_speed, expected", [
  (30, False, 0, 1.1, 20),   # 505 seg 2: a stale boot 30 no longer raises the cruise (was 33)
  (60, False, 0, 1.1, 20),   # 505 seg 25: a stale 60 on a 30 road no longer raises to 66
  (60, False, 30, 1.1, 33),  # stock limit fell before carrotMan refreshed
  (30, False, 60, 1.1, 33),  # no premature increase while waiting for confirmation
  (40, True, 0, 1.1, 44),    # live navigation / KISA limit: unchanged
  (40, False, 40, 1.1, 44),  # the car reports a limit this cycle: unchanged
  (60, False, 0, -1.1, 66),  # model-lowers mode keeps carrot_serv's value as before
])
def test_model_speed_up_raises_only_to_a_live_limit(road, live, car_limit, model_speed, expected):
  helper = make_live_limit_helper(road)
  helper.applyModelSpeed, helper.model_v_kph = model_speed, 100.
  helper._road_limit_live = live
  helper._speed_up_limit = helper._live_road_limit(car.CarState(speedLimit=car_limit))
  assert helper._auto_speed_up(20) == pytest.approx(expected)


def test_trial_lfa_auto_mode_double_tap_without_engagement_or_fixed_deceleration(monkeypatch):
  from openpilot.selfdrive.car.parallax_trial import ParallaxAuto
  clock = SimpleNamespace(monotonic=lambda: 10., monotonic_ns=lambda: 0, thread_time_ns=lambda: 0)
  monkeypatch.setattr('openpilot.selfdrive.car.cruise.time', clock)
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper.parallax_auto = ParallaxAuto()
  helper._lfa_button_mode = helper._cruise_button_mode = 2
  helper._carrot_cruise_mode = 3
  speed = 70
  assert helper.parallax_auto.paused
  for button, target, paused in [('lfaButton', 70, False), ('decelCruise', 60, False),
                                 ('accelCruise', 70, False), ('lfaButton', 70, True)]:
    for pressed in (True, False):
      CS.buttonEvents = [{'type': button, 'pressed': pressed}]
      speed = helper._update_cruise_buttons(CS, CC, speed)
    assert (speed, helper.parallax_auto.paused) == (target, paused)
    assert not helper.carrot_cruise_active and not helper._activate_cruise


def test_trial_physical_lfa_ready_manual_ready_double_off(monkeypatch):
  from openpilot.selfdrive.car.tests.test_parallax_trial import Scene
  from openpilot.selfdrive.car.parallax_trial import OFF, READY, SECTION, ParallaxAuto
  from openpilot.selfdrive.carrot.cruise_display import ACTIVE, WAITING, carrot_cruise_color
  from openpilot.selfdrive.modeld.parallax.policy import engaged, wire_mode
  sm = Scene()
  clock = SimpleNamespace(monotonic=lambda: sm.now, monotonic_ns=lambda: 0, thread_time_ns=lambda: 0)
  monkeypatch.setattr('openpilot.selfdrive.car.cruise.time', clock)
  helper, cs, _ = make_remote_helper(None, enabled=True)
  sm['carState'] = cs
  cs.vEgo = 15.
  cc = sm['carControl']
  helper.parallax_auto = ParallaxAuto(1)
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = 3

  def frame(pressed=None):
    sm.now += .01
    sm.logMonoTime = dict.fromkeys(sm, int(sm.now * 1e9))
    cs.buttonEvents = [] if pressed is None else [{'type': 'lfaButton', 'pressed': pressed}]
    assert helper._update_cruise_buttons(cs, cc, 80) == 80
    assert not helper._activate_cruise and not helper.carrot_cruise_active
    cs.parallaxAutoState = helper.parallax_auto.state(cs, sm, sm.now, True)
    return cs.parallaxAutoState

  assert frame(True) == OFF and frame(False) == READY
  assert all(frame() == READY for _ in range(45))
  assert frame(True) == frame(False) == READY
  assert all(frame() == READY for _ in range(34))
  frame()
  assert frame() == SECTION and engaged(cs, 3) and wire_mode(cs, 3) == 2
  assert carrot_cruise_color(sm) == WAITING
  cc.actuators.parallaxActive = True
  assert carrot_cruise_color(sm) == ACTIVE
  assert frame(True) == SECTION and frame(False) == READY
  assert not engaged(cs, 3) and carrot_cruise_color(sm) == WAITING
  assert all(frame() == READY for _ in range(45))
  assert frame(True) == frame(False) == READY
  assert all(frame() == READY for _ in range(25))
  assert frame(True) == READY
  assert all(frame() == READY for _ in range(15))
  assert frame(False) == OFF and not engaged(cs, 3)
  assert carrot_cruise_color(sm) is None and cc.enabled and cc.longActive


@pytest.mark.parametrize('state', ['off', 'ready', 'auto', 'continuous'])
@pytest.mark.parametrize('button,start,expected', [('accelCruise', 83, 110), ('accelCruise', 51.5, 80),
                                                    ('decelCruise', 83, 73), ('decelCruise', 73, 63),
                                                    ('decelCruise', 10, 5)])
def test_trial_mode3_speed_buttons(state, button, start, expected):
  from openpilot.selfdrive.car.parallax_trial import ParallaxAuto
  helper, cs, cc = make_remote_helper(None, enabled=True)
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = helper._cruise_button_mode = 3
  helper._cruise_speed_table = [30, 50, 80, 110, 130]
  helper.parallax_auto = gate = ParallaxAuto(1)
  if state != 'off':
    gate.toggle_pause()
  gate.manual = state == 'continuous'
  gate.requested = state in ('auto', 'continuous')
  helper.v_ego_kph_set = start - 2
  speed = start
  for pressed in (True, False):
    cs.buttonEvents = [{'type': button, 'pressed': pressed}]
    speed = helper._update_cruise_buttons(cs, cc, speed)
  assert speed == (start - 2 if button == 'decelCruise' and state == 'off' else expected)
  assert not helper._activate_cruise and not helper.carrot_cruise_active
  assert gate.paused == (state == 'off') and gate.manual == (state == 'continuous')


def test_trial_lfa_auto_delayed_second_release_and_long_press(monkeypatch):
  from openpilot.selfdrive.car.parallax_trial import ParallaxAuto
  clock = SimpleNamespace(monotonic=lambda: now, monotonic_ns=lambda: 0, thread_time_ns=lambda: 0)
  monkeypatch.setattr('openpilot.selfdrive.car.cruise.time', clock)
  helper, CS, CC = make_remote_helper(None, enabled=True)
  helper.parallax_auto = ParallaxAuto()
  helper._lfa_button_mode = 2
  helper._carrot_cruise_mode = 3
  for now, pressed in [(10., True), (10.1, False), (10.4, True), (10.6, False)]:
    CS.buttonEvents = [{'type': 'lfaButton', 'pressed': pressed}]
    assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper.parallax_auto.paused
  helper.parallax_auto.toggle_pause()
  helper.parallax_auto.tap(11.)
  for i, pressed in enumerate([True] + [None] * 100 + [False]):
    now = 11.2 + i * .01
    CS.buttonEvents = [] if pressed is None else [{'type': 'lfaButton', 'pressed': pressed}]
    assert helper._update_cruise_buttons(CS, CC, 80) == 80
  assert helper.useLaneLineSpeedApply == 50
  assert not helper.parallax_auto.paused and not helper.parallax_auto.pending_manual
  assert helper.parallax_auto.tap_time is None
