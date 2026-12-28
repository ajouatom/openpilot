import math
import time
import numpy as np

from openpilot.cereal import car
from openpilot.common.constants import CV
from openpilot.selfdrive.carrot.lead_entry import LeadEntryPreview, fresh as entry_fresh, preview_vehicle
from openpilot.selfdrive.carrot.carrot_man_input import get_carrot_man
from openpilot.selfdrive.carrot.cruise_gap import cruise_gap_levels, next_gap_personality, supported_gap_levels
from openpilot.selfdrive.carrot.bluetooth.model import BLUETOOTH_CANCEL, CommandReader, REMOTE_BUTTONS
from openpilot.selfdrive.carrot.assistant_speed import AssistantSpeed
from openpilot.selfdrive.car.toyota_pcm_speed import ToyotaPcmSetSpeedSync
from openpilot.selfdrive.carrot.signal_road_policy import signal_detection_suspended
from openpilot.selfdrive.car.parallax_auto import ParallaxAuto, trial_enabled
from openpilot.selfdrive.car.parallax_trial import ParallaxAuto as TrialAuto

from opendbc.car import structs
GearShifter = structs.CarState.GearShifter


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
V_CRUISE_INITIAL_EXPERIMENTAL_MODE = 105
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
# Keep automatic re-engagement out of parking/full-lock turns. Hyundai EPS
# fault avoidance begins at 85 degrees, so leave margin below that boundary.
AUTO_CRUISE_MAX_STEERING_ANGLE = 70.0
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


def is_hold_interlock_active(CS) -> bool:
  return CS.brakeHoldActive or CS.parkingBrake


class VCruiseHelper:
  def __init__(self, CP):
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric):
    self.v_cruise_kph_last = self.v_cruise_kph

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, enabled, is_metric)
        self.v_cruise_cluster_kph = self.v_cruise_kph
        self.update_button_timers(CS, enabled)
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = np.clip(round(self.v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX)

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, experimental_mode: bool) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    initial = V_CRUISE_INITIAL_EXPERIMENTAL_MODE if experimental_mode else V_CRUISE_INITIAL

    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(np.clip(CS.vEgo * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph



from openpilot.common.params import Params
#from openpilot.selfdrive.selfdrived.events import Events
#EventName = log.OnroadEvent.EventName

CLUSTER_SIGN_HOLD_M = 150.  # the cluster blanks its limit sign at pull-outs/junctions (12-14 R37: 40 m before RES+)


class VCruiseCarrot:
  # Class defaults keep VCruiseCarrot.__new__ test helpers working; update_v_cruise sets them per instance.
  _cluster_limit_kph = 0
  _cluster_limit_hold_m = 0.
  _road_limit_live = False
  _speed_up_limit = 0
  lead_entry = None
  _preview_accel = None

  def __init__(self, CP):
    self.CP = CP
    self.bluetooth_commands = CommandReader('cruise')
    self.tesla_sync = self.tesla_action = None
    self.assistant_speed = AssistantSpeed()
    self.assistant_speed_valid = False
    self.runtime_timing = {}
    self.command_timing = {}
    self.frame = 0
    self.params_memory = Params("/dev/shm/params")
    self.params = Params()
    self.v_cruise_kph = 20 #V_CRUISE_UNSET
    self.v_cruise_cluster_kph = 20 #V_CRUISE_UNSET
    self.v_cruise_kph_last = 20
    self._cruise_speed_initialized = False
    self.toyota_pcm_speed_sync = ToyotaPcmSetSpeedSync(V_CRUISE_MAX)

    self.enabled_last = False

    self.long_pressed = False
    self.button_cnt = 0
    self.button_prev = ButtonType.unknown
    self.button_long_time = 40
    self.button_big_step = False  # VW stage-2 (swipe) press -> immediate +10 (round) on release

    self.is_metric = True

    self.v_ego_kph_set = 0
    self._cruise_speed_min, self._cruise_speed_max = 5, 161
    self._cruise_speed_unit = 10
    self._cruise_speed_unit_basic = 1
    self.lead_entry = LeadEntryPreview() if preview_vehicle(CP) and not CP.pcmCruise else None
    self._cruise_button_mode = 2
    self._carrot_cruise_mode = 0
    self._trial = trial_enabled()
    self.parallax_auto = TrialAuto() if getattr(self, "_trial", False) else ParallaxAuto()
    self._cancel_button_mode = 0
    self._lfa_button_mode = 0
    self.parallax_curves = False
    self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")

    self._gas_pressed_count = 0
    self._gas_pressed_count_last = 0
    self._gas_pressed_value = 0
    self._gas_tok_timer = int(0.4 / 0.01) # 0.4 sec
    self._gas_tok = False
    self.speedcam_gas_tok_consumed = False  # set by card when carstate spent this tap on a camera skip
    self._brake_pressed_count = 0
    self._soft_hold_count = 0
    self._soft_hold_active = 0
    self.soft_hold_on_cancel = self.params.get_bool("SoftHoldOnCancel")
    self._cruise_ready = False
    self._cruise_cancel_state = False
    self._pause_auto_speed_up = False
    self._activate_cruise = 0
    self._cruise_available = False
    self._hold_interlock_active = False
    self._steering_interlock_active = False
    self._lat_enabled = self.params.get_int("AutoEngage") > 0
    self._v_cruise_kph_at_brake = 0
    self._last_engaged_kph = 0  # set speed last used while engaged; RES+ engage returns to it
    self.stock_adopt_kph = 0.  # card: stock SCC set speed while a restart hand-over waits (StockCruiseAdopt)
    self._paddle_highway = False  # navigation says motorway: paddle stop requests are ignored
    self.cruise_state_available_last = False

    self._paddle_decel_active = False
    self._paddle_resume_kph = 0
    self._paddle_resume_cnt = 0
    self.carrot_cruise_active = False

    #self.events = []
    self.xState = 0
    self.trafficState = 0
    self.aTarget = 0
    self.nRoadLimitSpeed = 30
    self._road_limit_live = False  # carrot_serv keeps the last limit (boot 30) after its source goes quiet
    self.desiredSpeed = 250
    self.road_limit_kph = 30
    self.nRoadLimitSpeed_last = 30

    self.carrot_cmd_index_last = 0
    self.carrot_cmd_index = 0
    self.carrot_cmd = ""
    self.carrot_arg = ""


    self._cancel_timer = 0
    self.d_rel = 0
    self.v_rel = 0
    self.v_lead_kph = 0
    self.model_v_kph = 0

    self._log_timer = 0
    self._log_timeout = int(3/0.01)
    self.log = ""

    self.autoCruiseControl = 0
    self.autoCruiseControl_cancel_timer = 0
    self.AutoSpeedUptoRoadSpeedLimit = 0.0
    self.autoGasCancelSpeed = 30

    self.useLaneLineSpeed = self.params.get_int("UseLaneLineSpeed")
    self.useLaneLineSpeedApply = self.useLaneLineSpeed


  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def _add_log(self, log):
    if len(log) == 0:
      self._log_timer = max(0, self._log_timer - 1)
      if self._log_timer <= 0:
        self.log = ""
        #self.event = -1
    else:
      self.log = log
      #self.event = event
      self._log_timer = self._log_timeout

  def _current_speed_for_initial_resume(self):
    return max(self.v_ego_kph_set, self._cruise_speed_min)

  def update_params(self, is_metric):
    unit_factor = 1.0 if is_metric else CV.MPH_TO_KPH
    if self.frame % 10 == 0:
      self.autoCruiseControl = self.params.get_int("AutoCruiseControl")  # mode index, independent of speed units
      self.soft_hold_on_cancel = self.params.get_bool("SoftHoldOnCancel")
      self.autoGasTokSpeed = self.params.get_int("AutoGasTokSpeed") * unit_factor
      self.autoGasCancelSpeed = self.params.get_int("AutoGasCancelSpeed") * unit_factor
      self.autoGasSyncSpeed = self.params.get_int("AutoGasSyncSpeed")
      self.applyModelSpeed = self.params.get_float("ApplyModelSpeed") * 0.01
      self.autoSpeedUptoRoadSpeedLimit = self.params.get_float("AutoSpeedUptoRoadSpeedLimit") * 0.01
      self.autoRoadSpeedAdjust = self.params.get_float("AutoRoadSpeedAdjust") * 0.01

      useLaneLineSpeed = self.params.get_int("UseLaneLineSpeed") * unit_factor
      if self.useLaneLineSpeed != useLaneLineSpeed:
        self.useLaneLineSpeedApply = useLaneLineSpeed
      self.useLaneLineSpeed = useLaneLineSpeed

      self.speed_from_pcm = self.params.get_int("SpeedFromPCM")
      self._cruise_speed_unit = self.params.get_int("CruiseSpeedUnit")
      self._cruise_button_long_delay = self.params.get_int("CruiseButtonLongDelay")
      self._cruise_speed_unit_basic = self.params.get_int("CruiseSpeedUnitBasic")
      self._paddle_mode = self.params.get_int("PaddleMode")
      self._cruise_button_mode = self.params.get_int("CruiseButtonMode")
      mode = self.params.get_int("CarrotCruiseMode")
      steering = self.params.get_int("CarrotCruiseSteeringMode") if mode == 3 and getattr(self, "_trial", False) else 0
      # Changing permissions must not add steering to an already armed session.
      if ((mode != self._carrot_cruise_mode and 3 in (mode, self._carrot_cruise_mode))
          or steering != getattr(self.parallax_auto, "steering_mode", 0)):
        self.parallax_auto = TrialAuto(steering) if getattr(self, "_trial", False) else ParallaxAuto()
        self.carrot_cruise_active = False
      self._carrot_cruise_mode = mode
      self._cancel_button_mode = self.params.get_int("CancelButtonMode")
      self._lfa_button_mode = self.params.get_int("LfaButtonMode")
      if mode == 3 and self._lfa_button_mode != 2 and not self.parallax_auto.paused:
        self.parallax_auto = TrialAuto(steering) if getattr(self, "_trial", False) else ParallaxAuto()
      self.parallax_curves = mode == 3 and self.params.get_int("TurnSpeedControlMode") in (1, 2)
      self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
      self.autoRoadSpeedLimitOffset = self.params.get_int("AutoRoadSpeedLimitOffset")
      self.autoRoadSpeedOnEngage = self.params.get_bool("AutoRoadSpeedOnEngage")
      self.autoNaviSpeedSafetyFactor = self.params.get_float("AutoNaviSpeedSafetyFactor") * 0.01
      self.cruiseOnDist = self.params.get_float("CruiseOnDist") * 0.01
      cruiseSpeed1 = self.params.get_float("CruiseSpeed1") * unit_factor
      cruiseSpeed2 = self.params.get_float("CruiseSpeed2") * unit_factor
      cruiseSpeed3 = self.params.get_float("CruiseSpeed3") * unit_factor
      cruiseSpeed4 = self.params.get_float("CruiseSpeed4") * unit_factor
      cruiseSpeed5 = self.params.get_float("CruiseSpeed5") * unit_factor
      if cruiseSpeed1 <= 0:
        if self.autoRoadSpeedLimitOffset < 0:
          cruiseSpeed1 = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor
        else:
          cruiseSpeed1 = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset
      self._cruise_speed_table = [cruiseSpeed1, cruiseSpeed2, cruiseSpeed3, cruiseSpeed4, cruiseSpeed5]

  def _update_carrot_man(self, sm):
    carrot_man = get_carrot_man(sm)
    if carrot_man is not None:
      self.nRoadLimitSpeed = carrot_man.nRoadLimitSpeed
      # Navigation app (1, 2 with SDI) or KISA (2) keeps the limit fresh. 3-6 are stock-navi events (decel, section, bump,
      # limit) that leave carrot_serv's last value in place: tester route 505 (12-15) seg 2 held boot 30 under a bump
      # event while the sign showed 50, seg 25 held an old 60 on a 30 road.
      self._road_limit_live = carrot_man.activeCarrot in (1, 2) or carrot_man.externalRouteActive
      self.desiredSpeed = carrot_man.desiredSpeed
      self.carrot_cmd_index = carrot_man.carrotCmdIndex
      self.carrot_cmd = carrot_man.carrotCmd
      self.carrot_arg = carrot_man.carrotArg
    else:
      self.nRoadLimitSpeed = 0
      self._road_limit_live = False
      self.desiredSpeed = 250
      self.carrot_cmd = ""
      self.carrot_arg = ""

  def update_v_cruise(self, CS, sm, is_metric):
    cruise_start, cruise_cpu_start = time.monotonic_ns(), time.thread_time_ns()
    self.command_timing = {}
    prior_cruise_kph = self.v_cruise_kph
    self._add_log("")
    params_start, params_cpu_start = time.monotonic_ns(), time.thread_time_ns()
    self.update_params(is_metric)
    params_end, params_cpu_end = time.monotonic_ns(), time.thread_time_ns()
    self.frame += 1
    self._update_cluster_limit(CS)
    if CS.gearShifter != GearShifter.drive:
      self.autoCruiseControl_cancel_timer = 20 * 100  # 20 sec
    else:
      self.autoCruiseControl_cancel_timer = max(0, self.autoCruiseControl_cancel_timer - 1)

    CC = sm['carControl']
    self.assistant_speed_valid = bool(getattr(sm, 'valid', {}).get('carControl', False) and sm.alive['carControl'] and
                                     0 <= time.monotonic() - getattr(sm, 'recv_time', {}).get('carControl', 0) < .35)
    self._update_carrot_man(sm)
    self._speed_up_limit = self._live_road_limit(CS)  # 0 = no live limit and no cluster sign: no model speed-up raise
    self._paddle_highway = signal_detection_suspended(sm, car_state=CS)  # card's sm has no carState: pass the HDA road class
    if sm.alive['longitudinalPlan']:
      lp = sm['longitudinalPlan']
      self.xState = lp.xState
      self.trafficState = lp.trafficState
      self.aTarget = lp.aTarget
    if sm.alive['radarState']:
      lead = sm['radarState'].leadOne
      self.d_rel = lead.dRel if lead.status else 0
      self.v_rel = lead.vRel if lead.status else 0
      self.v_lead_kph = lead.vLeadK * CV.MS_TO_KPH if lead.status else 0
    if sm.alive['drivingModelData']:
      self.model_v_kph = sm['drivingModelData'].action.desiredVelocity * CV.MS_TO_KPH

    self.v_cruise_kph_last = self.v_cruise_kph
    self.is_metric = is_metric

    self._cancel_timer = max(0, self._cancel_timer - 1)

    #self.events = []
    self.v_ego_kph_set = int(CS.vEgoCluster * CV.MS_TO_KPH + 0.5)
    self._activate_cruise = 0
    self._cruise_available = CS.cruiseState.available
    if not self._cruise_available:
      self._cruise_ready = False
      self._paddle_decel_active = False
      self._soft_hold_count = 0
      self._soft_hold_active = 0
    self._hold_interlock_active = is_hold_interlock_active(CS)
    self._steering_interlock_active = abs(CS.steeringAngleDeg) >= AUTO_CRUISE_MAX_STEERING_ANGLE
    if self._hold_interlock_active:
      # Drop queued automatic engagement state while AVH or the parking brake
      # owns longitudinal control.
      self._cruise_ready = False
      self._paddle_decel_active = False
      self._soft_hold_active = 0
    if self.lead_entry is not None:
      now = time.monotonic()
      allowed = (self.autoCruiseControl == 1 and not CC.enabled and not CC.longActive and CC.latActive
                 and self.cruiseOnDist > 0. and not self._cruise_cancel_state and not self._cancel_timer
                 and not self.autoCruiseControl_cancel_timer and not self._soft_hold_active and not self._paddle_decel_active
                 and not self.carrot_cruise_active and entry_fresh(sm, 'carControl', now))
      self._preview_accel = self.lead_entry.update(sm, CS, now, allowed)
    self._prepare_brake_gas(CS, CC)
    if CC.enabled:
      self._cruise_ready = False
    previous_lat_enabled = self._lat_enabled
    buttons_start, buttons_cpu_start = time.monotonic_ns(), time.thread_time_ns()
    v_cruise_kph = self._update_cruise_buttons(CS, CC, self.v_cruise_kph)
    buttons_end, buttons_cpu_end = time.monotonic_ns(), time.thread_time_ns()
    if self.assistant_speed.active:
      self._lat_enabled = previous_lat_enabled  # A speed request must not enable lateral control.
    pcm_speed = self.toyota_pcm_speed_sync.update(
      self.CP, self.speed_from_pcm, CS,
      local_changed=abs(v_cruise_kph - prior_cruise_kph) > 1e-3,
    )

    if self._activate_cruise > 0:
      #self.events.append(EventName.buttonEnable)
      self._cruise_ready = False
    elif self._activate_cruise < 0:
      #self.events.append(EventName.buttonCancel)
      self._cruise_ready = True if self._activate_cruise == -2 else False

    if CS.cruiseState.available:
      if not self.cruise_state_available_last:
        self._lat_enabled = True
        v_cruise_kph = self.v_ego_kph_set
      v_cruise_kph = self._adopt_stock_cruise(CC, v_cruise_kph)
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self.v_cruise_kph = np.clip(v_cruise_kph, self._cruise_speed_min, self._cruise_speed_max)
        self.v_cruise_cluster_kph = self.v_cruise_kph
      else:
        if getattr(self, "tesla_sync", None) is not None or self.speed_from_pcm == 1 or (self.speed_from_pcm == 3 and self.CP.brand == "toyota"):
          # Toyota reports RES/SET through the PCM set speed, not buttonEvents.
          # Its dedicated mode must not retain an unrelated Carrot set speed.
          self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
          self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        else:
          if pcm_speed is not None:
            v_cruise_kph = pcm_speed[0]
          self.v_cruise_kph = np.clip(v_cruise_kph, 30, self._cruise_speed_max)
          self.v_cruise_cluster_kph = (
            self.v_cruise_kph if pcm_speed is None else np.clip(pcm_speed[1], 30, self._cruise_speed_max)
          )
    else:
      self.v_cruise_kph = np.clip(v_cruise_kph, self._cruise_speed_min, self._cruise_speed_max) #max(20, self.v_ego_kph_set) #V_CRUISE_UNSET
      self.v_cruise_cluster_kph = self.v_cruise_kph #V_CRUISE_UNSET
      #if self.cruise_state_available_last: # 최초 한번이라도 cruiseState.available이 True였다면
      #  self._lat_enabled = False

    self.cruise_state_available_last = CS.cruiseState.available
    self.enabled_last = CC.enabled
    if CC.enabled and not self._paddle_decel_active:
      # A paddle stop holds a lower hand-off speed; its set speed is the one to come back to.
      self._last_engaged_kph = self._paddle_resume_kph if self._paddle_resume_kph > 0 else self.v_cruise_kph
    finish_start, finish_cpu_start = time.monotonic_ns(), time.thread_time_ns()
    try:
      self.assistant_speed.finish(self.v_cruise_kph, gap_current=lambda: self.params.get_int('LongitudinalPersonality') + 1)
    except (OSError, ValueError, TypeError):
      pass
    cruise_end, cruise_cpu_end = time.monotonic_ns(), time.thread_time_ns()
    # One frame of bounded measurements. Card includes these in its existing
    # aggregate and correlated slow-frame record; there is no per-frame logging.
    self.runtime_timing = {
      'cruise_total_ms': (cruise_end - cruise_start) / 1e6,
      'cruise_total_cpu_ms': (cruise_cpu_end - cruise_cpu_start) / 1e6,
      'cruise_params_ms': (params_end - params_start) / 1e6,
      'cruise_params_cpu_ms': (params_cpu_end - params_cpu_start) / 1e6,
      'cruise_buttons_ms': (buttons_end - buttons_start) / 1e6,
      'cruise_buttons_cpu_ms': (buttons_cpu_end - buttons_cpu_start) / 1e6,
      'cruise_finish_ms': (cruise_end - finish_start) / 1e6,
      'cruise_finish_cpu_ms': (cruise_cpu_end - finish_cpu_start) / 1e6,
      **self.command_timing,
    }

  def initialize_v_cruise(self, CS, experimental_mode: bool) -> None:
    return
    # initializing is handled by the PCM
    if self.CP.pcmCruise and self.speed_from_pcm == 1:
      return

    initial = V_CRUISE_INITIAL_EXPERIMENTAL_MODE if experimental_mode else CS.vEgoCluster * CV.MS_TO_KPH

    v_ego_kph = int(round(np.clip(CS.vEgoCluster * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))
    print(CS.buttonEvents)
    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents): # and self.v_cruise_initialized:
      self.v_cruise_kph = max(self._v_cruise_kph_at_brake, v_ego_kph) if self._v_cruise_kph_at_brake > 0 else self.v_cruise_kph_last
      self._add_log(f"{self.v_cruise_kph},{self._v_cruise_kph_at_brake} Cruise resume")
    else:
      self.v_cruise_kph = v_ego_kph
      self._add_log(f"{self.v_cruise_kph} Cruise Set")

    self.v_cruise_kph = np.clip(self.v_cruise_kph, self._cruise_speed_min, self._cruise_speed_max)
    self.v_cruise_cluster_kph = self.v_cruise_kph

  def _prepare_buttons(self, CS, v_cruise_kph, remote=None):
    button_kph = v_cruise_kph
    button_type = 0
    buttonEvents = CS.buttonEvents
    if remote and remote.endswith('Long') and remote[:-4] in REMOTE_BUTTONS:
      # A mapped long action represents one native long-press step, even when
      # assigned to a short HID gesture. Never leave a synthetic held button.
      button_type = getattr(ButtonType, remote[:-4])
      if button_type in (ButtonType.accelCruise, ButtonType.decelCruise):
        button_kph = self._long_button_speed(button_kph, button_type)
      return button_kph, button_type, True
    if remote in REMOTE_BUTTONS:
      buttonEvents = [ButtonEvent.new_message(type=remote, pressed=True), ButtonEvent.new_message(type=remote, pressed=False)]

    SPEED_UP_UNIT = self._cruise_speed_unit_basic
    SPEED_DOWN_UNIT = self._cruise_speed_unit if self._cruise_button_mode in [1, 2, 3] else self._cruise_speed_unit_basic
    is_metric = self.is_metric

    # long press tracking
    if self.button_cnt > 0:
      self.button_cnt += 1
      # VW 쓸어올리기(2단) 래치: GRA_Tip_Stufe_2는 2단으로 밀고 있는 동안만 1이고 뗄 때는 이미 0.
      # 뗄 때 샘플하면 항상 짧은누름으로 오인되므로, 누르고 있는 동안 한 번이라도 1이면 래치.
      if self.button_prev in [ButtonType.accelCruise, ButtonType.decelCruise] and CS.cruiseSpeedBigStep:
        self.button_big_step = True

    for b in buttonEvents:
      bt = b.type

      if bt in [ButtonType.paddleLeft, ButtonType.paddleRight] and b.pressed:
        # Paddle: 즉시 이벤트 발생
        button_type = bt
        self.long_pressed = False
        self.button_cnt = 0
        continue

      if b.pressed and self.button_cnt == 0 and bt in [
        ButtonType.accelCruise, ButtonType.decelCruise,
        ButtonType.gapAdjustCruise, ButtonType.cancel,
        ButtonType.lfaButton
      ]:
        self.button_cnt = 1
        self.button_prev = bt
        # VW 쓸어올리기(2단): 누르기 시작 시점의 GRA_Tip_Stufe_2 샘플 (이후 유지 중 래치로 보강)
        self.button_big_step = remote is None and bt in [ButtonType.accelCruise, ButtonType.decelCruise] and CS.cruiseSpeedBigStep
        self.button_long_time = self._cruise_button_long_delay if bt in [ButtonType.accelCruise, ButtonType.decelCruise] else self._cruise_button_long_delay + 30

      elif not b.pressed and self.button_cnt > 0 and bt == self.button_prev:
        # VW 쓸어올리기: 래치된 self.button_big_step 사용 (뗄 때 신호를 다시 읽으면 이미 0)
        if bt == ButtonType.cancel:
          button_type = bt
        elif self.button_big_step and not self.long_pressed and bt in [ButtonType.accelCruise, ButtonType.decelCruise]:
          # VW swipe (stage-2): jump to the next multiple of 10 like the stock stalk.
          button_kph = self._long_button_speed(button_kph, bt)
          button_type = bt
        elif not self.long_pressed:
          if bt == ButtonType.accelCruise:
            unit = SPEED_UP_UNIT if is_metric else SPEED_UP_UNIT * CV.MPH_TO_KPH
            button_kph = math.ceil((button_kph + 0.01) / unit) * unit
          elif bt == ButtonType.decelCruise:
            unit = SPEED_DOWN_UNIT if is_metric else SPEED_DOWN_UNIT * CV.MPH_TO_KPH
            button_kph = math.floor((button_kph - 0.01) / unit) * unit
          button_type = bt
        self.long_pressed = False
        self.button_cnt = 0
        self.button_big_step = False

    # Long press 처리
    if self.button_cnt > self.button_long_time:
      self.long_pressed = True
      bt = self.button_prev

      #if bt == ButtonType.cancel:
      #  button_type = bt
      #  self.button_cnt = 0
      if bt in [ButtonType.accelCruise, ButtonType.decelCruise]:
        button_kph = self._long_button_speed(button_kph, bt)
        button_type = bt
        self.button_cnt %= self.button_long_time
      else: #if bt in [ButtonType.gapAdjustCruise, ButtonType.lfaButton]:
        if self.button_cnt < self.button_long_time + 2:
          button_type = bt
        #self.button_cnt %= self.button_long_time

    # Dedicated SET/RES are one-shot actions on release, even after a long hold.
    # They do not borrow +/- timers or their speed-step/swipe behavior.
    if button_type != ButtonType.cancel:
      for b in buttonEvents:
        if not b.pressed and b.type in (ButtonType.setCruise, ButtonType.resumeCruise):
          return button_kph, b.type, False
    return button_kph, button_type, self.long_pressed

  def _long_button_speed(self, speed, button):
    # The stored/control speed stays km/h; snap in the driver's selected unit.
    factor = 1.0 if self.is_metric else CV.MPH_TO_KPH
    selected = round(speed / factor, 6)
    if button == ButtonType.accelCruise:
      return (math.floor(selected / 10) + 1) * 10 * factor
    return (math.ceil(selected / 10) - 1) * 10 * factor

  def _carrot_command(self, v_cruise_kph, button_type, long_pressed):
    if self.carrot_cmd_index_last != self.carrot_cmd_index:
      self.carrot_cmd_index_last = self.carrot_cmd_index
      print(f"Carrot command(cruise.py): {self.carrot_cmd} {self.carrot_arg}")
      if self.carrot_cmd == "CRUISE":
        if self.carrot_arg == "OFF":
          self._cruise_control(-2, -1, "Cruise off (carrot command)")
        elif self.carrot_arg == "ON":
          self._cruise_control(1, -1, "Cruise on (carrot command)")
        elif self.carrot_arg == "GO":
          if button_type == 0:
            button_type = ButtonType.accelCruise
            long_pressed = False
            self._add_log("Cruise accelCruise (carrot command)")
        elif self.carrot_arg == "STOP":
          v_cruise_kph = 5
          self._cruise_speed_initialized = False
          self._add_log("Cruise stop (carrot command)")

      elif self.carrot_cmd == "SPEED":
        if self.carrot_arg == "UP":
          v_cruise_kph = self._auto_speed_up(v_cruise_kph)
          self._add_log("Cruise speed up (carrot command)")
        elif self.carrot_arg == "DOWN":
          if v_cruise_kph > 20:
            v_cruise_kph -= 10
            self._add_log("Cruise speed downup (carrot command)")
        else:
          speed_kph = int(self.carrot_arg)
          if 0 < speed_kph < 200:
            v_cruise_kph = speed_kph
            self._add_log(f"Cruise speed set to {v_cruise_kph} (carrot command)")       
    
    return v_cruise_kph, button_type, long_pressed

  def _read_assistant_speed(self, CS, CC, v_cruise_kph, remote):
    if getattr(self, 'assistant_speed', None) is None:
      return None
    try:
      minimum = max(self._cruise_speed_min, 30 if self.CP.pcmCruise else self._cruise_speed_min)
      allowed = (self.assistant_speed_valid and CS.canValid and CC.enabled and getattr(CC, 'longActive', False) and
                 self.CP.openpilotLongitudinalControl and CS.cruiseState.available and CS.gearShifter == GearShifter.drive and
                 not (CS.brakePressed or CS.gasPressed or CS.buttonEvents or remote or self.button_cnt or self._hold_interlock_active) and
                 getattr(self, "tesla_sync", None) is None and
                 self._soft_hold_active == 0 and minimum <= v_cruise_kph <= self._cruise_speed_max and
                 not (self.CP.pcmCruise and (self.speed_from_pcm == 1 or (self.speed_from_pcm == 3 and self.CP.brand == 'toyota'))) and
                 self.carrot_cmd_index_last == self.carrot_cmd_index)
      voice_speed = self.assistant_speed.read(allowed=allowed, current=v_cruise_kph, minimum=minimum, maximum=self._cruise_speed_max,
                                             gap_state=lambda: (self.params.get_int('LongitudinalPersonality') + 1,
                                               cruise_gap_levels(self.params.get_int('CruiseGapLevels'), self.params.get_int('LongitudinalPersonalityMax'))))
      return voice_speed
    except (OSError, ValueError, TypeError):
      return None

  def _update_cluster_limit(self, CS):
    # Distance-only hold: the sign blanks at pull-outs while the road is the same; a stop must not expire it.
    sign = getattr(CS, 'clusterSpeedLimit', 0.)
    if sign > 0:
      self._cluster_limit_kph, self._cluster_limit_hold_m = int(round(sign)), CLUSTER_SIGN_HOLD_M
    elif self._cluster_limit_hold_m > 0:
      self._cluster_limit_hold_m -= max(CS.vEgo, 0.) * 0.01  # update_v_cruise runs at 100 Hz (DT_CTRL)
      if self._cluster_limit_hold_m <= 0:
        self._cluster_limit_kph = 0

  def _update_cruise_buttons(self, CS, CC, v_cruise_kph):
    command_start, command_cpu_start = time.monotonic_ns(), time.thread_time_ns()
    remote = self.bluetooth_commands.read(allowed=(CS.canValid and CS.cruiseState.available and
      CS.gearShifter == GearShifter.drive and not CS.buttonEvents and self.button_cnt == 0))
    bluetooth_end, bluetooth_cpu_end = time.monotonic_ns(), time.thread_time_ns()
    if getattr(self.bluetooth_commands, 'is_repeat', False) and not CC.enabled:
      remote = None  # Holding a remote must never re-engage after disengagement.
    if getattr(self, "tesla_action", None):
      remote = remote or self.tesla_action
      self.tesla_action = None
    if getattr(self, "tesla_sync", None) is not None and remote in ("accelCruise", "decelCruise", "accelCruiseLong", "decelCruiseLong"):
      if CC.enabled and CC.longActive and self.assistant_speed_valid and CS.cruiseState.enabled:
        self.tesla_sync.submit(remote, time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)),
                               self.is_metric, max(30, self._cruise_speed_min), self._cruise_speed_max)
      else:
        self.tesla_sync.report("longitudinal inactive/invalid", time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)))
      remote = None
    voice_speed = self._read_assistant_speed(CS, CC, v_cruise_kph, remote)
    assistant_end, assistant_cpu_end = time.monotonic_ns(), time.thread_time_ns()
    self.command_timing = {
      'cruise_bluetooth_ms': (bluetooth_end - command_start) / 1e6,
      'cruise_bluetooth_cpu_ms': (bluetooth_cpu_end - command_cpu_start) / 1e6,
      'cruise_assistant_ms': (assistant_end - bluetooth_end) / 1e6,
      'cruise_assistant_cpu_ms': (assistant_cpu_end - bluetooth_cpu_end) / 1e6,
    }
    if voice_speed and 'gap_target' in voice_speed:
      try:
        self.params.put_int_nonblocking('LongitudinalPersonality', voice_speed['gap_target'] - 1)
      except (OSError, ValueError, TypeError):
        self.assistant_speed.publish('unverified', 'gap_write_failed')
    if voice_speed and voice_speed['action'] == 'speed_up':
      remote = 'accelCruise'  # Same RES/+ handling, without driver-attention input.
    if (self._carrot_cruise_mode == 3 and self._lfa_button_mode == 2 and isinstance(self.parallax_auto, TrialAuto) and
        any(b.type == ButtonType.lfaButton and b.pressed for b in CS.buttonEvents)):
      self.parallax_auto.lfa_down(time.monotonic())
    button_kph, button_type, long_pressed = self._prepare_buttons(CS, v_cruise_kph, remote)
    remote_enable = remote in ('accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong') and not CC.enabled
    # SET during soft hold retains its existing cancel behavior.
    if remote == 'decelCruise' and self._soft_hold_active > 0:
      remote_enable = False

    v_cruise_kph, button_type, long_pressed = self._carrot_command(v_cruise_kph, button_type, long_pressed)
    if voice_speed and 'target' in voice_speed:
      v_cruise_kph = voice_speed['target']
      self._pause_auto_speed_up = True
      self._v_cruise_kph_at_brake = 0

    if button_type in [ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise]:
      self._paddle_decel_active = False
      self._paddle_resume_kph = 0
      if self.autoCruiseControl_cancel_timer > 0:
        self._add_log(f"AutoCruiseControl cancel timer RESET {button_type}")
        self.autoCruiseControl_cancel_timer = 0
      if self._cruise_cancel_state:
        self._add_log(f"Cruise Cancel state RESET {button_type}")
        self._cruise_cancel_state = False

    # A speed adjustment must never engage cruise or depend on transient model availability.
    keep_carrot = self.carrot_cruise_active and CC.enabled and self._carrot_cruise_mode in (1, 2)
    if not long_pressed:
      if button_type in (ButtonType.setCruise, ButtonType.resumeCruise):
        self._lat_enabled = True
        self._soft_hold_active = 0
        self._cruise_ready = False
        self.carrot_cruise_active = keep_carrot
        self._pause_auto_speed_up = button_type == ButtonType.setCruise
        if button_type == ButtonType.setCruise:
          v_cruise_kph = self._current_speed_for_initial_resume()
        elif self._v_cruise_kph_at_brake > 0:
          v_cruise_kph = self._v_cruise_kph_at_brake
        elif not self._cruise_speed_initialized:
          v_cruise_kph = self._current_speed_for_initial_resume()
        self._v_cruise_kph_at_brake = 0
        self._cruise_speed_initialized = True

      elif button_type == ButtonType.accelCruise:
        self._lat_enabled = True
        self._pause_auto_speed_up = False
        if self._soft_hold_active > 0:
          self._soft_hold_active = 0
        elif self.carrot_cruise_active and (not keep_carrot or self._cruise_ready or CS.cruiseState.standstill):
          self._v_cruise_kph_at_brake = 0
        elif not CC.enabled and self._last_engaged_kph > 0:
          # RES+ engage returns to the set speed last used while engaged, not a road limit (11-05 user)
          v_cruise_kph = self._last_engaged_kph
          self._v_cruise_kph_at_brake = 0
        elif self._cruise_ready or not CC.enabled or CS.cruiseState.standstill:
          if self._v_cruise_kph_at_brake > 0:
            v_cruise_kph = max(v_cruise_kph, self._v_cruise_kph_at_brake)
            self._v_cruise_kph_at_brake = 0
            self._cruise_speed_initialized = True
          elif not self._cruise_speed_initialized:
            v_cruise_kph = self._current_speed_for_initial_resume()
            self._cruise_speed_initialized = True
            self._add_log(f"{v_cruise_kph} Cruise resume from current speed")
          # Engaging with RES/+ below the road speed limit starts at the limit; afterwards it is not followed
          # (10-29: 14 of 31 city engages were raised by hand within ~1 s from the current speed)
          road_limit = self._live_road_limit(CS)
          if self.autoRoadSpeedOnEngage and not CC.enabled and road_limit > 0:
            v_cruise_kph = max(v_cruise_kph, road_limit)
        else:
          # Once cruise is already active, RES/+ is a speed adjustment. Stale resume or
          # initialization state must not consume the first press without changing speed.
          self._v_cruise_kph_at_brake = 0
          if self._cruise_button_mode == 0:
            v_cruise_kph = button_kph
          else:
            v_cruise_kph = self._v_cruise_desired(CS, v_cruise_kph)
        self._cruise_speed_initialized = True
        self.carrot_cruise_active = keep_carrot

      elif button_type == ButtonType.decelCruise:
        self._lat_enabled = True
        self._pause_auto_speed_up = True

        if self._soft_hold_active > 0:
          self._cruise_control(-1, -1, "Cruise off,softhold mode (decelCruise)")
        elif self._cruise_ready:
          self._paddle_decel_active = True
          pass
        elif not CC.enabled:
          # AutoRoadSpeedOnEngage: SET- engage starts at the road speed limit (at a stop the current speed gave 5 km/h,
          # 11-05 §46). Off: the current speed, as carrot-wip (Palisade owner 11-14 wanted that back)
          road_limit = self._live_road_limit(CS) if self.autoRoadSpeedOnEngage else 0
          v_cruise_kph = road_limit if road_limit > 0 else max(self.v_ego_kph_set, self._cruise_speed_min)
        elif self._carrot_cruise_mode == 3 and isinstance(self.parallax_auto, TrialAuto) and not self.parallax_auto.paused:
          v_cruise_kph = max(self._cruise_speed_min, v_cruise_kph - 10.)
        elif keep_carrot or (self._carrot_cruise_mode == 3 and not isinstance(self.parallax_auto, TrialAuto)):
          v_cruise_kph = button_kph
        elif self.v_ego_kph_set > v_cruise_kph + 2 and self._cruise_button_mode in [2, 3]:
          v_cruise_kph = max(self.v_ego_kph_set, self._cruise_speed_min)
        elif self._cruise_button_mode in [0, 1]:
          v_cruise_kph = button_kph
        elif self.v_ego_kph_set < 1.0:
          self.carrot_cruise_active = True
        elif self.v_ego_kph_set > self._cruise_speed_min and v_cruise_kph > self.v_ego_kph_set:
          v_cruise_kph = self.v_ego_kph_set
        else:
          #self._cruise_control(-2, -1, "Cruise off (decelCruise)")
          self.carrot_cruise_active = True
          #self.events.append(EventName.audioPrompt)
        self._v_cruise_kph_at_brake = 0
        self._cruise_speed_initialized = True

      elif button_type == ButtonType.gapAdjustCruise:
        longitudinalPersonalityMax = supported_gap_levels(self.params.get_int("LongitudinalPersonalityMax"))
        gap_levels = cruise_gap_levels(self.params.get_int("CruiseGapLevels"), longitudinalPersonalityMax)
        if not self.CP.openpilotLongitudinalControl:
          gap_levels = longitudinalPersonalityMax
        # openpilot long cycles its own gap (owner 12-12). Since 11-27 (PR #589) CAN-FD op long reports the camera's
        # stock SCC gap as pcmCruiseGap, but the camera changes it 64-90 ms AFTER the button release (Ioniq 5 PE,
        # 11-08/09 rlogs, 15/15 presses) while this runs on the release frame: it read the old gap, so the press was
        # lost and CameraGapSync then pulled the camera back. The camera follows our bars through CameraGapSync.
        # Stock ACC still follows the car's gap.
        if (self.CP.openpilotLongitudinalControl or remote == 'gapAdjustCruise' or CS.pcmCruiseGap == 0 or
            gap_levels < longitudinalPersonalityMax):
          personality = next_gap_personality(self.params.get_int('LongitudinalPersonality'), gap_levels)
        else:
          personality = int(np.clip(CS.pcmCruiseGap - 1, 0, longitudinalPersonalityMax - 1))
        self.params.put_int_nonblocking('LongitudinalPersonality', personality)
        #self.events.append(EventName.personalityChanged)
      elif button_type == ButtonType.lfaButton:
        if self._lfa_button_mode == 0:
          self._lat_enabled = not self._lat_enabled
          self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")
        elif self._lfa_button_mode == 2:
          # Let the driver deselect Parallax even while the model is unavailable.
          if self._carrot_cruise_mode == 3:
            if isinstance(self.parallax_auto, TrialAuto):
              self.parallax_auto.tap(time.monotonic())
            else:
              self.parallax_auto.toggle_pause()
          elif self._carrot_cruise_mode in (1, 2):
            self.carrot_cruise_active = not self.carrot_cruise_active
          else:
            self.carrot_cruise_active = True
        else:
          if False: #CC.enabled and self._paddle_decel_active:  # 수정필요...
            self._paddle_decel_active = False
          else:          
            self._paddle_decel_active = True
        print("lfaButton")
      elif button_type == ButtonType.cancel:
        self._paddle_decel_active = False
        if self._cancel_button_mode in [1]:
          self._lat_enabled = False
          self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")
        self._cruise_cancel_state = True
        #self._v_cruise_kph_at_brake = 0
    else:
      if button_type == ButtonType.accelCruise:
        v_cruise_kph = button_kph
        self._v_cruise_kph_at_brake = 0
      elif button_type == ButtonType.decelCruise:
        self._pause_auto_speed_up = True
        v_cruise_kph = button_kph
        self._v_cruise_kph_at_brake = 0
      elif button_type == ButtonType.gapAdjustCruise:
        self.params.put_int_nonblocking("MyDrivingMode", self.params.get_int("MyDrivingMode") % 4 + 1) # 1,2,3,4 (1:eco, 2:safe, 3:normal, 4:high speed)
      elif button_type == ButtonType.lfaButton:
        if self._carrot_cruise_mode == 3 and self._lfa_button_mode == 2 and isinstance(self.parallax_auto, TrialAuto):
          self.parallax_auto.cancel_tap()
        useLaneLineSpeed = max(1, self.useLaneLineSpeed)
        self.useLaneLineSpeedApply = useLaneLineSpeed if self.useLaneLineSpeedApply == 0 else 0

      elif button_type == ButtonType.cancel:
        self._cruise_cancel_state = True
        self._lat_enabled = False
        self._paddle_decel_active = False
        #self.params.put_bool_nonblocking("ExperimentalMode", not self.params.get_bool("ExperimentalMode"))
        self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")

    if remote == 'carrotCruise':
      # The dedicated Bluetooth command always selects Carrot Cruise.
      self.carrot_cruise_active = True
    elif remote == 'paddleDecel':
      if self._paddle_highway:
        self._add_log("Paddle stop ignored (highway)")
      else:
        self._cruise_control(-2, -1, "Cruise off & Ready (Bluetooth paddle)")
        self._paddle_decel_active = True
    elif self._paddle_mode > 0 and button_type in [ButtonType.paddleLeft, ButtonType.paddleRight]:  # paddle button
      if self._paddle_mode == 3:
        self.carrot_cruise_active = True
      elif self._paddle_mode == 2 and self._paddle_highway:
        self._add_log("Paddle stop ignored (highway)")  # stop requests are for city lights, not motorways
      elif self._paddle_mode == 2 and button_type == ButtonType.paddleRight:
        v_cruise_kph = self._cancel_paddle_stop(CC, v_cruise_kph)
      else:
        self._cruise_control(-2, -1, "Cruise off & Ready (paddle)")
        if self._paddle_mode == 2:
          self._paddle_decel_active = True
    elif self._paddle_decel_active:
      if not CC.enabled:
        self._cruise_control(1, -1, "Cruise on (paddle decel)")

    if self._carrot_cruise_mode == 3:
      # The legacy flag also selects fixed deceleration on some cars.
      self.carrot_cruise_active = False
    updated_speed = self._update_cruise_state(CS, CC, v_cruise_kph)
    # Keep automatic engagement/disengagement checks, but let an explicit SET/RES
    # own the speed selected on this frame (e.g. simultaneous pedal release).
    if button_type not in (ButtonType.setCruise, ButtonType.resumeCruise):
      v_cruise_kph = updated_speed
    if remote in ('cancel', 'cancelLong'):
      self._cruise_control(BLUETOOTH_CANCEL, -1, 'Cruise off (Bluetooth cancel)', allow_cancel_state=True, manual=True)
    elif remote_enable and not CS.brakePressed and not CS.gasPressed and self._activate_cruise >= 0:
      self._cruise_control(1, -1, 'Cruise on (Bluetooth button)', manual=True)
      if self._activate_cruise > 0:
        self._lat_enabled = True
    return v_cruise_kph

  ## desiredSpeed :
  #   leadCar_distance, leadCar_speed, leadCar_accel,
  #   v_ego, tbt_distance, tbt_speed,
  #   nRoadLimitSpeed, vTurnSpeed
  #   gasPressed, brakePressed, standstill
  def _v_cruise_desired(self, CS, v_cruise_kph):
    if self._cruise_button_mode == 3:
      for speed in self._cruise_speed_table:
        if v_cruise_kph < speed:
          v_cruise_kph = speed
          break
      else:
        v_cruise_kph = ((v_cruise_kph // self._cruise_speed_unit) + 1) * self._cruise_speed_unit

    elif v_cruise_kph < 30: #self.nRoadLimitSpeed:
      v_cruise_kph = 30 #self.nRoadLimitSpeed
    else:
      for speed in range (40, 160, self._cruise_speed_unit):
        if v_cruise_kph < speed:
          v_cruise_kph = speed
          break
    return v_cruise_kph

  def _live_road_limit(self, CS):
    # carrot_serv keeps its last limit (boot 30, or an old road's) when the stock navigation sends 0. Trust it only while
    # a source is live: the car reports a limit this cycle (carrot_serv copies CS.speedLimit), or the navigation app / KISA.
    if self.nRoadLimitSpeed > 0:
      if self._road_limit_live:
        return self.nRoadLimitSpeed
      # The stock CAN limit can change before the next carrotMan publication.
      stock = getattr(CS, 'speedLimit', 0)
      if stock > 0:
        return min(stock, self.nRoadLimitSpeed)
    # joongyu01 fallback: the sign the cluster shows. On LinkClass 0/5 roads the car reports no road limit, only cameras
    # (12-14 R37: nine engages at a stop gave 5-12 while the cluster had shown 50 until 40 m earlier).
    return self._cluster_limit_kph

  def _auto_speed_up(self, v_cruise_kph):
    #if self._pause_auto_speed_up:
    #  return v_cruise_kph
    if not self._pause_auto_speed_up and self.applyModelSpeed != 0.0:
      model_kph = self.model_v_kph * abs(self.applyModelSpeed)
      limit = self.nRoadLimitSpeed if self.applyModelSpeed < 0.0 else self._speed_up_limit
      apply_speed = min(model_kph, limit * 1.1)

      if self.applyModelSpeed < 0.0:  # model only lowers the cruise: unchanged
        v_cruise_kph = min(model_kph, apply_speed)
      elif self._speed_up_limit and v_cruise_kph < apply_speed:  # raise only up to a live limit, never a stale one
        v_cruise_kph = apply_speed

    road_limit_kph = self.nRoadLimitSpeed * self.autoSpeedUptoRoadSpeedLimit
    if self.nRoadLimitSpeed < 1.0:
      return v_cruise_kph

    # AutoSpeedUptoRoadSpeedLimit=0 keeps only the downward AutoRoadSpeedAdjust below
    if road_limit_kph >= 1.0 and self.autoRoadSpeedLimitOffset > 0:
      self._v_cruise_kph_at_brake = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset

    if not self._pause_auto_speed_up and self.v_lead_kph + 5 > v_cruise_kph and v_cruise_kph < road_limit_kph and self.d_rel < 60:
      v_cruise_kph = min(v_cruise_kph + 5, road_limit_kph)
    elif road_limit_kph >= 1.0 and self.autoRoadSpeedAdjust < 0 and self.nRoadLimitSpeed != self.nRoadLimitSpeed_last:  # 도로제한속도가 바뀌면, 바뀐속도로 속도를 바꿈.
      if self.autoRoadSpeedLimitOffset < 0:
        v_cruise_kph = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor
      else:
        v_cruise_kph = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset
    elif self.nRoadLimitSpeed < self.nRoadLimitSpeed_last and self.autoRoadSpeedAdjust > 0:
      new_road_limit_kph = self.nRoadLimitSpeed * self.autoRoadSpeedAdjust + v_cruise_kph * (1 - self.autoRoadSpeedAdjust)
      self._add_log(f"AutoSpeed change {v_cruise_kph} -> {new_road_limit_kph:.1f}")
      v_cruise_kph = min(v_cruise_kph, new_road_limit_kph)
    self.road_limit_kph = road_limit_kph
    self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
    return v_cruise_kph

  def _cancel_paddle_stop(self, CC, v_cruise_kph):
    # PaddleMode 2: + (right paddle) undoes the stop the - paddle just asked for; nothing pending, nothing happens.
    if not (self._paddle_decel_active or self._paddle_resume_kph > 0):
      return v_cruise_kph
    if self._paddle_resume_kph > 0:  # already handed to a light: back to the set speed held for after the stop
      v_cruise_kph = max(v_cruise_kph, self._paddle_resume_kph)
    self._paddle_decel_active = False
    self._paddle_resume_kph = 0
    if not CC.enabled:
      self._cruise_control(1, -1, "Cruise on (paddle cancel)", manual=True)
    self._add_log("Paddle stop canceled")
    return v_cruise_kph

  def _adopt_stock_cruise(self, CC, v_cruise_kph):
    # The device (re)started while the camera's stock SCC was cruising: take it over at the driver's stock set speed.
    # Interlocks and the cancel latch in _cruise_control still apply (the latch starts False after a restart, so it
    # only blocks a cancel the driver gave since). Re-request every 0.5 s: engage needs a rising edge, and an early one
    # can fall on a no-entry frame (e.g. still initializing). carstate ends the wait on any cancel / off request.
    if self.stock_adopt_kph <= 0 or CC.enabled:
      return v_cruise_kph
    if self.frame % 50 == 0:
      self._cruise_control(1, -1, "Cruise on (stock SCC)", manual=True)
    return self.stock_adopt_kph

  def _cruise_control(self, enable, cancel_timer, reason, allow_cancel_state=False, manual=False):
    # Explicit HID button requests bypass automatic-engage preferences only;
    # availability/interlocks below and selfdrived's normal no-entry checks remain.
    if enable > 0 and not self._cruise_available:
      self._activate_cruise = 0
      self._add_log(reason + " > Cruise unavailable")
      return
    if enable > 0 and self._steering_interlock_active:
      self._activate_cruise = 0
      self._add_log(reason + " > Steering angle interlock active")
      return
    if enable > 0 and self._hold_interlock_active:
      self._activate_cruise = 0
      self._add_log(reason + " > Brake hold interlock active")
      return
    if self._cruise_cancel_state and not allow_cancel_state:
      self._add_log(reason + " > Cancel state")
    elif enable > 0 and self._cancel_timer > 0 and cancel_timer >= 0:
      enable = 0
      self._add_log(reason + " > Canceled")
    else:
      if not manual and self.autoCruiseControl == 0 and enable != 0:
        enable = 0
        self._soft_hold_active = 0
        return
      if not manual and self.autoCruiseControl_cancel_timer > 0 and enable != 0:
        self._add_log(reason + " > timer Canceled")
        enable = 0
        self._soft_hold_active = 0
        return
      self._activate_cruise = enable
      self._cancel_timer = int(cancel_timer / 0.01)   # DT_CTRL: 0.01
      self._add_log(reason)

  def _check_safe_stop(self, CS, safe_distance = 3):
    v_ego = CS.vEgo
    decel_rate = 1.5
    d_stop_ego = (v_ego ** 2) / (2 * decel_rate)
    d_stop_rel = (self.v_rel ** 2) / (2 * decel_rate)

    d_final = self.d_rel - d_stop_ego - d_stop_rel

    if d_final >= safe_distance:
      return True, d_final
    else:
      return False, d_final

  def _engage_soft_hold(self):
    self._soft_hold_active = 2
    self._cruise_control(1, -1, "Cruise on (soft hold)", allow_cancel_state=self.soft_hold_on_cancel)

  def _update_cruise_state(self, CS, CC, v_cruise_kph):
    if not CC.enabled:
      self._paddle_resume_kph = 0
      #self._pause_auto_speed_up = False
      if self._brake_pressed_count == -1 and self._soft_hold_active > 0:
        #self.autoCruiseControl_cancel_timer = 0
        self._engage_soft_hold()
      # GM: autoResume
      elif self.params.get_bool("ActivateCruiseAfterBrake"):
        self.params.put_bool_nonblocking("ActivateCruiseAfterBrake", False)
        self._cruise_control(1, -1, "Cruise on (brake)")
      elif self.v_cruise_kph < self.v_ego_kph_set:
        self.v_cruise_kph = self.v_ego_kph_set

    if self._soft_hold_active > 0:
      #self.events.append(EventName.softHold)
      #self._cruise_cancel_state = False
      pass

    if not self.disengage_on_accelerator and self._gas_tok and self.v_ego_kph_set >= self.autoGasTokSpeed:
      if not CC.enabled:
        #self._cruise_cancel_state = False
        self._cruise_control(1, -1, "Cruise on (gas tok)")
        if self.v_ego_kph_set > v_cruise_kph:
          v_cruise_kph = self.v_ego_kph_set
      else:
        v_cruise_kph = self._v_cruise_desired(CS, v_cruise_kph)
    elif self._gas_pressed_count == -1:
      if 0 < self.d_rel < CS.vEgo * 0.8:
        if CS.vEgo < 1.0:
          self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (safe speed)")
        else:
          self._cruise_control(-1, 0, "Cruise off (lead car too close)")
      elif self.v_ego_kph_set < self.autoGasCancelSpeed:
        self._cruise_control(-1, 0, "Cruise off (gas speed)")
      elif self.xState == 3:
        v_cruise_kph = min(self.v_ego_kph_set, v_cruise_kph)
        self._cruise_control(-1, 3, "Cruise off (traffic sign)")
      elif CS.leftBlinker or CS.rightBlinker:
        pass
      elif not self.disengage_on_accelerator and self.v_ego_kph_set >= self.autoGasTokSpeed and not CC.enabled:
        v_cruise_kph = min(self.v_ego_kph_set, v_cruise_kph)
        self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (gas pressed)")
    elif self._brake_pressed_count == -1 and self._soft_hold_active == 0:
      if CS.leftBlinker or CS.rightBlinker:
        pass
      elif self.v_ego_kph_set > self.autoGasTokSpeed:
        v_cruise_kph = self.v_ego_kph_set
        self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (speed)")
      elif abs(CS.steeringAngleDeg) < 20:
        if self.xState in [3, 5]:
          if self.xState == 3:  # 감속중
            v_cruise_kph = self.v_ego_kph_set
          self._cruise_control(1, 0, "Cruise on (traffic sign)")
        elif 0 < self.d_rel < 20: 
          # v_cruise_kph = self.v_ego_kph_set # 전방에 차가 가까이 있을때, 기존속도 유지
          self._cruise_control(1, -1 if self.v_ego_kph_set < 1 else 0, "Cruise on (lead car)")

    elif self._brake_pressed_count < 0 and self._gas_pressed_count < 0:
      if not CC.enabled:
        if self.d_rel > 0 and CS.vEgo > 0.02:
          safe_state, safe_dist = self._check_safe_stop(CS, 4)
          if abs(CS.steeringAngleDeg) > 70:
            pass
          elif not safe_state:
            self._cruise_control(1, -1, "Cruise on (fcw)")
          elif self.d_rel < self.cruiseOnDist:
            self._cruise_control(1, 0, "Cruise on (fcw dist)")
          elif self._preview_accel is not None and not self._activate_cruise:
            self._cruise_control(1, 0, "Cruise on (lead preview)")
          else:
            self._add_log(f"leadCar d={self.d_rel:.1f},v={self.v_rel:.1f},{CS.vEgo:.1f}, {safe_dist:.1f}")
            #self.events.append(EventName.stopStop)
        if CS.leftBlinker or CS.rightBlinker:
          pass
        else:
          if self.desiredSpeed < self.v_ego_kph_set:
            self._cruise_control(1, -1, "Cruise on (desired speed)")
          if self._cruise_ready:
            if self.xState in [3]:
              self._cruise_control(1, 0, "Cruise on (traffic sign)")
            elif self.d_rel > 0:
              self._cruise_control(1, 0, "Cruise on (lead car)")
      elif self._paddle_decel_active:
        # Hand the stop to the traffic-light stop (3 slowing, 5 stopped) or a lead that is stopping;
        # a moving lead must not cancel the driver's stop request.
        if self.xState in [3, 5] or (self.d_rel > 0 and CS.vEgo + self.v_rel < 1.0):
          self._paddle_decel_active = False
          if CS.vEgo > 0.5:
            # Still rolling: hold the current speed into the stop; the set speed returns once stopped.
            # float: v_cruise_kph comes from np.clip, and a numpy scalar here made card's paddleStopActive a numpy.bool,
            # which capnp rejects -> card died mid hand-over (IONIQ 9 000004c0 seg12, 11-16)
            self._paddle_resume_kph = float(v_cruise_kph)
            self._paddle_resume_cnt = 0
            v_cruise_kph = self.v_ego_kph_set
      elif self._paddle_resume_kph > 0:
        # Give the set speed back once stopped, or when the light stops asking for a stop for 1 s
        # (green before we stopped); otherwise the speed at hand-off (e.g. 30 of 60) would stick.
        self._paddle_resume_cnt = self._paddle_resume_cnt + 1 if self.xState not in [3, 5] else 0
        if CS.vEgo < 0.1 or self._paddle_resume_cnt > int(1.0 / 0.01):
          v_cruise_kph = max(v_cruise_kph, self._paddle_resume_kph)
          self._paddle_resume_kph = 0
          

    if self._gas_pressed_count > self._gas_tok_timer:
      if CS.aEgo < -0.5:
        self._cruise_control(-1, 5.0, "Cruise off (gas pressed while braking)")
      if self.v_ego_kph_set > v_cruise_kph and self.autoGasSyncSpeed:
        v_cruise_kph = self.v_ego_kph_set

    if self._gas_pressed_count == 1 or CS.vEgo < 0.1:
      self._pause_auto_speed_up = False
      if self._gas_pressed_count == 1 and CS.vEgo < 0.1:
        self._cruise_control(-1, -1, "Cruise off (gasPressed)")
    elif self._brake_pressed_count > 0:
      self._pause_auto_speed_up = True

    return self._auto_speed_up(v_cruise_kph)

  def _prepare_brake_gas(self, CS, CC):
    if CS.gasPressed:
      gas_pressed_start = self._gas_pressed_count <= 0
      cancel_soft_hold = gas_pressed_start and self._soft_hold_active > 0 and self._cruise_cancel_state
      self._paddle_decel_active = False
      self._paddle_resume_kph = 0
      self._gas_pressed_count = max(1, self._gas_pressed_count + 1)
      self._gas_pressed_count_last = self._gas_pressed_count
      self._gas_pressed_value = max(CS.gas, self._gas_pressed_value) if self._gas_pressed_count > 1 else CS.gas
      self._gas_tok = False
      self._soft_hold_active = 0
      if cancel_soft_hold:
        self._cruise_ready = False
        self.carrot_cruise_active = False
        self._cruise_control(-1, -1, "Cruise off (cancel soft hold released)", allow_cancel_state=True)
      elif gas_pressed_start and self.disengage_on_accelerator:
        self._cruise_ready = False
        self.carrot_cruise_active = False
        self._cruise_control(-1, 0, "Cruise off (gas pressed)")
    else:
      self._gas_tok = True if 0 < self._gas_pressed_count < self._gas_tok_timer and not self.speedcam_gas_tok_consumed else False
      self._gas_pressed_count = min(-1, self._gas_pressed_count - 1)
      if self._gas_pressed_count < -1:
        self._gas_pressed_count_last = 0
        self._gas_tok = False

    if CS.brakePressed:
      self._cruise_ready = False
      self._paddle_decel_active = False
      self._paddle_resume_kph = 0
      self._brake_pressed_count = max(1, self._brake_pressed_count + 1)
      if self._brake_pressed_count == 1 and self.enabled_last:
        self._v_cruise_kph_at_brake = self.v_cruise_kph
        self._add_log(f"{self.v_cruise_kph} Cruise speed at brake")
      soft_hold_available = CS.cruiseState.available and self.autoCruiseControl != 0 and not self.CP.pcmCruise and \
                            self.autoCruiseControl_cancel_timer == 0 and \
                            (not self._cruise_cancel_state or self.soft_hold_on_cancel)
      self._soft_hold_count = self._soft_hold_count + 1 if soft_hold_available and CS.vEgo < 0.1 and CS.gearShifter == GearShifter.drive else 0
      if not soft_hold_available:
        self._soft_hold_active = 0
      else:
        self._soft_hold_active = 1 if self._soft_hold_count > 60 else 0
    else:
      self._soft_hold_count = 0
      self._brake_pressed_count = min(-1, self._brake_pressed_count - 1)
