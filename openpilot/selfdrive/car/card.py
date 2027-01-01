#!/usr/bin/env python3
import os
import time

import openpilot.cereal.messaging as messaging

from openpilot.cereal import car, log

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.runtime_diagnostics import PhaseTiming, RuntimeDiagnostics
from opendbc.can.native import BACKEND as CAN_BACKEND
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car
from opendbc.car.interfaces import CarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.alternative_experience import get_alternative_experience
from openpilot.selfdrive.car.card_diagnostics import invalid_can_messages, report_card_stages, should_log_card_diagnostics
from openpilot.selfdrive.car.cruise import VCruiseCarrot
from openpilot.selfdrive.monitoring.dm2_context import BlinkerCancel
from openpilot.selfdrive.car.car_specific import MockCarState
from openpilot.selfdrive.car.openpilot_toggle import CruiseMainOpenpilotToggle
from openpilot.selfdrive.car.tesla_turn_signals import TeslaTurnSignals
from opendbc.car.tesla.tesla_controls import STALK_KEYS, WHEEL_KEYS, TeslaControls
from opendbc.car.tesla.values import TeslaFlags
from openpilot.selfdrive.car.voice_indicator import NativeVoiceIndicator, native_indicator
from openpilot.selfdrive.car.tesla_lane_signals import TeslaLaneSignals
from openpilot.selfdrive.car.aprk_diag import AprkDiag, RESERVED as APRK_DIAG_RESERVED
from openpilot.system.hardware import HARDWARE
from openpilot.selfdrive.car.hyundai_kick import KickOutput
from openpilot.selfdrive.car.nav_turn import NavTurn
from openpilot.selfdrive.carrot.bluetooth.model import CommandReader
from openpilot.selfdrive.controls.lib.lateral_readiness import LateralStartupGate
from openpilot.selfdrive.controls.lib.desire_lib.tesla_turn import turn_signal_context
from openpilot.selfdrive.carrot.lane_type import marking as lane_marking
from openpilot.selfdrive.carrot.xiaoge.xiaoge_vision import (
  XiaogeVisionResult,
  apply_xiaoge_vision_result,
  read_vision,
  xiaoge_blindspot_vision,
)

REPLAY = "REPLAY" in os.environ
XIAOGE_SOURCE_HEARTBEAT_NS = 1_000_000_000

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


def card_submaster() -> messaging.SubMaster:
  # msgq checks for presence, even if the value is "0". Scope MAP_POPULATE to
  # these subscriptions during single-threaded startup, before ControlIO starts.
  inherited = "MSGQ_PREALLOC" in os.environ
  os.environ.setdefault("MSGQ_PREALLOC", "1")
  try:
    return messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents', 'carrotMan', 'longitudinalPlan',
                                'radarState', 'modelV2', 'drivingModelData', 'xiaogeVision', 'customReservedRawData2',
                                'liveParameters', 'livePose', 'selfdriveState', 'lateralPlan', 'carrotNavi'], inline_recv=True)
  finally:
    if not inherited:
      os.environ.pop("MSGQ_PREALLOC", None)


class Car:
  CI: CarInterfaceBase
  CP: car.CarParams

  def __init__(self, CI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = card_submaster()
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'customReservedRawData1', 'carrotNativeSignal'])

    self.can_rcv_cum_timeout_counter = 0

    # Touch pycapnp's reader type check and reader-to-builder copy before
    # the first controller call. Only scratch messages are used here.
    _ = isinstance(log.RadarState.new_message().as_reader(), log.RadarState.Reader)
    car.CarControl.Actuators.new_message().as_reader().as_builder()

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.initialized_prev = False
    self.lateral_startup = LateralStartupGate()
    self.cruise_main_toggle = CruiseMainOpenpilotToggle(ButtonType.mainCruise)

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = True #self.params.get_bool("IsReleaseBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")
      num_pandas = len(messaging.recv_one_retry(self.sm.sock['pandaStates']).pandaStates)

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, num_pandas, cached_params)
      self.CP = self.CI.CP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True)
    else:
      self.CI, self.CP = CI, CI.CP

    self.CP.alternativeExperience = get_alternative_experience(self.params.get_bool("DisengageOnAccelerator"))
    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    # Publish the final gap limit before entering the CAN loop. A synchronous
    # Params write in CI.init would block the first control frame on fsync.
    gap_limit = 4 if self.CP.brand == "hyundai" and not self.CP.passive else 3
    if self.params.get_int("LongitudinalPersonalityMax") != gap_limit:
      self.params.put_int("LongitudinalPersonalityMax", gap_limit)
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]
    self.tesla_signals = TeslaTurnSignals.from_car_params(self.CP, enabled=self.params.get_bool("TeslaAutoTurnSignals"))
    if self.CP.brand == "tesla":
      self.tesla_signals.lane_assistance = TeslaLaneSignals(
        manual=self.params.get_bool("TeslaManualLaneSignals"),
        desire=self.params.get_bool("TeslaModelDesireSignals"), path=self.params.get_bool("TeslaModelPathSignals"))
    self.tesla_signal_status = None if self.CP.brand == "tesla" else self.tesla_signals.status
    self.tesla_signal_log_ns = 0
    stock_signal = native_indicator(self.CP)
    self.native_voice_indicator = NativeVoiceIndicator(stock_signal, self.pm) if stock_signal else None
    self.kick_output = KickOutput(self.CP, self.params, event=cloudlog.event)
    # Bluetooth remote blinkerLeft/Right: Hyundai blinks it natively (carcontroller Kick path, any gear). The Jetson
    # USB2CAN path (tools/jetlink/blink_source.py) reads the same journal on its own; readers do not consume events.
    self.remote_blinker = CommandReader('blinker') if hasattr(self.CI.CC, 'remote_blinker') else None
    self.nav_turn = NavTurn() if hasattr(self.CI.CC, 'nav_turn') else None  # navigation turns for our Kick, 20 Hz
    self.nav_turn_frame = 0
    self.aprk_diag = AprkDiag(self.CP, self.params, HARDWARE.get_device_type(), cloudlog.event)

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes)
    self.params.put_nonblocking("CarParamsCache", cp_bytes)
    self.params.put_nonblocking("CarParamsPersistent", cp_bytes)

    self.mock_carstate = MockCarState()
    self.v_cruise_helper = VCruiseCarrot(self.CP) #VCruiseHelper(self.CP)
    self.blinker_cancel = BlinkerCancel() if self.CP.brand == 'hyundai' else None
    self.tesla_controls = None
    self.tesla_sync_info = ""
    if (self.CP.brand == "tesla" and not self.CP.passive and self.CP.flags & TeslaFlags.HAS_VEHICLE_BUS
        and self.CP.carFingerprint in ("TESLA_MODEL_3", "TESLA_MODEL_Y")):
      self.v_cruise_helper.tesla_sync = getattr(self.CI.CC, "speed_sync", None)
      wheel, stalk = self.params.get_int("TeslaWheelHoldAction"), self.params.get_int("TeslaStalkHoldAction")
      assignments = tuple(self.params.get_int(key) for key in WHEEL_KEYS + STALK_KEYS)
      if wheel or stalk or any(assignments):
        self.tesla_controls = TeslaControls(wheel, stalk, assignments)
        self.tesla_lane_event = 0
    if self.CP.brand == "tesla" and self.params.get_bool("TeslaSpeedSync"):
      vehicle_can = bool(self.CP.flags & TeslaFlags.HAS_VEHICLE_BUS)
      self.tesla_sync_info = ("Vehicle CAN missing" if not vehicle_can else
                              "Alpha Long required" if not self.CP.openpilotLongitudinalControl else
                              "CAN profile/control unavailable" if self.v_cruise_helper.tesla_sync is None else "Vehicle CAN + Long configured")
      self.tesla_sync_start = 0
      cloudlog.event("tesla_speed_sync", vehicle_can=vehicle_can, longitudinal=self.CP.openpilotLongitudinalControl,
                     configured=self.v_cruise_helper.tesla_sync is not None)

    self.is_metric = self.params.get_bool("IsMetric")
    self.experimental_mode = self.params.get_bool("ExperimentalMode")

    #self.t1 = time.monotonic()
    #self.t2 = self.t1
    #self.t3 = self.t2
    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)
    self.card_diag_recv_ns = 0
    self.card_diag_prev_recv_ns = 0
    self.report_stages = report_card_stages
    self.card_diag_frames = 0
    self.card_diag_loop_max_us = 0
    self.card_diag_process_max_us = 0
    self.card_diag_slow_loop = 0
    self.card_diag_slow_process = 0
    self.card_diag_can_timeouts = 0
    self.can_parser_result = ""
    self.xiaoge_vision_result: XiaogeVisionResult | None = None
    self.lane_marking = None  # latest lane marking packet (customReservedRawData2), parsed; cluster painting only here
    self.xiaoge_blindspot_sources = (False, False, False, False)
    self.xiaoge_blindspot_sources_published = None
    self.xiaoge_blindspot_sources_published_ns = 0
    self.card_diag_stage_names = ('decode', 'ci_update', 'sm_update', 'vision', 'state_tail',
                                  'state_total', 'publish', 'apply', 'sendcan', 'total')
    self.card_diag_stage_current = dict.fromkeys(self.card_diag_stage_names, 0)
    self.card_diag_stage_sum_us = dict.fromkeys(self.card_diag_stage_names, 0)
    self.card_diag_stage_max_us = dict.fromkeys(self.card_diag_stage_names, 0)
    self.apply_timing = PhaseTiming()
    self.apply_detail = {}
    self.runtime_diagnostics = RuntimeDiagnostics('card', cloudlog.event, peak_metric='state_tail_ms',
                                                  peak_metrics=('apply_ms',))

  def _tesla_gesture(self, CS, packets, now):
    if self.tesla_controls is None:
      return
    self.v_cruise_helper.tesla_action = None
    if (not CS.canValid or CS.canTimeout or CS.vehicleSensorsInvalid or CS.gearShifter != car.CarState.GearShifter.drive
        or CS.buttonEvents or not self.sm.alive["carControl"] or not self.sm.valid["carControl"]
        or not 0 <= now - self.sm.logMonoTime["carControl"] <= 200_000_000):
      self.tesla_lane_event = 0
      self.tesla_controls.reset()
      return
    action = self.tesla_controls.observe(packets, now, engaged=self.sm["carControl"].enabled and CS.cruiseState.enabled)
    if action in ("laneLeft", "laneRight") and self.sm["carControl"].latActive:
      self.tesla_lane_event = now if action == "laneRight" else -now
    if 0 <= now - abs(self.tesla_lane_event) < 100_000_000:
      CS.teslaWheelLaneEvent = self.tesla_lane_event
    if action == "AlwaysLateral" or (action == "ExperimentalMode" and self.CP.openpilotLongitudinalControl
                                     and self.params.get_bool("ExperimentalModeConfirmed")):
      self.params.put_bool_nonblocking(action, not self.params.get_bool(action))
    elif action in ("gapAdjustCruise", "carrotCruise") and self.sm["carControl"].enabled:
      self.v_cruise_helper.tesla_action = action

  def _log_tesla_signals(self, CS, now: int) -> None:
    changed = self.tesla_signals.status != self.tesla_signal_status
    if not changed and (self.tesla_signals.session is None or now - self.tesla_signal_log_ns < 1_000_000_000):
      return
    cloudlog.event("tesla_auto_turn_signal", **self.tesla_signals.diagnostics(now),
                   driver_valid=CS.turnSignalDriverValid, driver_direction=CS.turnSignalDriverDirection,
                   stalk_counts=(CS.leftBlinkerStalkCount, CS.rightBlinkerStalkCount))
    self.tesla_signal_status = self.tesla_signals.status
    self.tesla_signal_log_ns = now

  def remote_blinker_update(self, now):
    """Bluetooth remote -> Hyundai carcontroller. blinkerLeft/Right: remote_blinker 3 / 4 (one stock one-touch, any gear).
    hazard: toggles CanfdHazardTest, the Joongyu Lab hazard lights CAN test (0x1ea bit 104 where the camera sends 0x1ea, else SPAS2 BLINKER_CONTROL 1: carcontroller.aprk_blinkers).
    hazardFast: the same test as value 2, the request switched on/off by us (hyundaicanfd.hazard_request) for a fast flash.
    bvmLeft/Right (user 12-10): toggles CC.remote_bvm 1 / 2, the cluster blind-spot view (0x400) in CanfdBvmView
    terms. Runtime state, not the param: it must win over CanfdBvmReverse in R (seeing the other side while reversing is the
    point), while the menu CanfdBvmView keeps losing to it there (11-19). Same button again: off. Any gear and speed."""
    action = self.remote_blinker.read()
    if action in ('blinkerLeft', 'blinkerRight'):
      self.CI.CC.remote_blinker = 3 if action == 'blinkerLeft' else 4
    elif action in ('hazard', 'hazardFast'):
      mode = 1 if action == 'hazard' else 2
      self.params.put_int_nonblocking("CanfdHazardTest", 0 if self.params.get_int("CanfdHazardTest") == mode else mode)
    elif action in ('bvmLeft', 'bvmRight'):
      view = 1 if action == 'bvmLeft' else 2
      self.CI.CC.remote_bvm = 0 if getattr(self.CI.CC, 'remote_bvm', 0) == view else view

  def state_update(self) -> car.CarState:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    recv_ns = time.monotonic_ns()
    if self.card_diag_prev_recv_ns != 0:
      loop_us = (recv_ns - self.card_diag_prev_recv_ns) // 1000
      self.card_diag_loop_max_us = max(self.card_diag_loop_max_us, loop_us)
      self.card_diag_slow_loop += loop_us > 12000
    self.card_diag_prev_recv_ns = recv_ns
    self.card_diag_recv_ns = recv_ns
    can_list = can_capnp_to_list(can_strs)
    decode_done_ns = time.monotonic_ns()

    # Update carState from CAN
    # joongyu01/speedcam: camera skips and section unlock (+ / gas tap) apply only while engaged,
    # and a section unlocks only when the set speed is above its cap.
    self.CI.CS.speedcam_engaged = self.sm['carControl'].enabled
    self.CI.CS.speedcam_v_cruise = self.v_cruise_helper.v_cruise_kph
    CS = self.CI.update(can_list)
    self.kick_output.observe_driver(can_list, CS, time.monotonic())
    if self.aprk_diag.busy:
      self.aprk_diag.observe(can_list, time.clock_gettime(time.CLOCK_BOOTTIME))
    if self.CP.brand == 'mock':
      CS = self.mock_carstate.update(CS)
    ci_done_ns = time.monotonic_ns()
    # canError alert text2 (events.car_parser_result) names the timed-out messages
    can_result = "" if CS.canValid else invalid_can_messages(self.CI.can_parsers.values())
    if can_result != self.can_parser_result:
      self.can_parser_result = can_result
      self.params.put_nonblocking("CanParserResult", can_result)

    self.sm.update(0)
    sm_done_ns = time.monotonic_ns()
    if self.CP.brand == "tesla":
      signal_now = can_list[-1][0] if REPLAY and can_list else time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))
      self.tesla_signals.observe_driver(CS, signal_now)
      self.tesla_signals.observe(can_list, signal_now)
      urgent_sends = self.tesla_signals.take_sends(signal_now, cancel_only=True)
      if urgent_sends:
        self.can_callbacks[1](urgent_sends)
      CS.autoTurnSignalDirection = self.tesla_signals.owned_direction
      CS.autoTurnSignalReadyRequestId = self.tesla_signals.ready_request_id(signal_now)
      CS.autoTurnSignalStatus = self.tesla_signals.status if self.CP.brand == "tesla" else ""
      self._log_tesla_signals(CS, signal_now)
      self._tesla_gesture(CS, can_list, signal_now)
    if self.sm.updated['xiaogeVision']:
      self.xiaoge_vision_result = read_vision(self.sm['xiaogeVision']) if self.sm.valid['xiaogeVision'] else None
    if self.sm.updated['customReservedRawData2']:
      # Small JSON at <= 20 Hz; only the newest packet is kept. The CCNC sender checks its expiry.
      try:
        self.lane_marking = lane_marking.parse(bytes(self.sm['customReservedRawData2']), sm_done_ns)
      except (UnicodeDecodeError, ValueError, TypeError):
        self.lane_marking = None
    self.CI.CS.ccnc_lane_marking = self.lane_marking
    left_oem, right_oem = bool(CS.leftBlindspot), bool(CS.rightBlindspot)
    left_vision, right_vision = xiaoge_blindspot_vision(self.xiaoge_vision_result, sm_done_ns)
    self.xiaoge_blindspot_sources = (left_oem, right_oem, left_vision, right_vision)
    CS.leftBlindspotOem = left_oem
    CS.rightBlindspotOem = right_oem
    CS.leftBlindspotOnnx = left_vision
    CS.rightBlindspotOnnx = right_vision
    CS.blindspotSplitSourcesValid = True
    apply_xiaoge_vision_result(CS, self.xiaoge_vision_result, sm_done_ns)
    #self.t1 = time.monotonic()

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1
      self.card_diag_can_timeouts += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    # radarcan consumes the CAN stream independently. These bounds preserve the
    # old update_carrot(CS.vEgo, CS.aEgo, ..., can_list) association exactly.
    CS.radarInput.firstCanMonoTime = can_list[0][0] if can_list else 0
    CS.radarInput.lastCanMonoTime = can_list[-1][0] if can_list else 0
    CS.radarInput.canPacketCount = len(can_list)
    CS.radarInput.receiveMonoTime = self.can_log_mono_time if REPLAY and can_rcv_valid else recv_ns
    vision_done_ns = time.monotonic_ns()
    #self.t2 = time.monotonic()

    #self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    # A gas tap spent on a camera skip must not also raise the set speed by +10.
    self.v_cruise_helper.speedcam_gas_tok_consumed = getattr(self.CI.CS, "speedcam_gas_tok_consumed", False)
    self.v_cruise_helper.stock_adopt_kph = getattr(self.CI.CS, "stock_adopt_kph", 0.)
    self.v_cruise_helper.assistant_speed.poll()
    self.v_cruise_helper.update_v_cruise(CS, self.sm, self.is_metric)
    #self.t3 = time.monotonic()
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.experimental_mode)

    # TODO: mirror the carState.cruiseState struct?
    #self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.v_cruise_helper._paddle_decel_active:
      v_cruise_kph = v_cruise_cluster_kph = 0
    else:
      v_cruise_kph = self.v_cruise_helper.v_cruise_kph
      v_cruise_cluster_kph = self.v_cruise_helper.v_cruise_cluster_kph
    CS.logCarrot = self.v_cruise_helper.log or getattr(self.CI.CS, "vehicle_navi_preview", "")
    if self.tesla_sync_info:
      self.tesla_sync_start = self.tesla_sync_start or signal_now
      sync = self.v_cruise_helper.tesla_sync
      if sync and sync.status and 0 <= signal_now - sync.status_ns < 3_000_000_000:
        CS.logCarrot = f"Tesla sync: {sync.status}  {CS.logCarrot}".rstrip()
      elif 0 <= signal_now - self.tesla_sync_start < 8_000_000_000:
        CS.logCarrot = f"Tesla sync: {self.tesla_sync_info}  {CS.logCarrot}".rstrip()
    CS.vCruise = float(v_cruise_kph)
    CS.vCruiseCluster = float(v_cruise_cluster_kph)
    CS.softHoldActive = self.v_cruise_helper._soft_hold_active
    CS.cruiseCancelState = self.v_cruise_helper._cruise_cancel_state
    CS.activateCruise = self.v_cruise_helper._activate_cruise
    CS.latEnabled = self.v_cruise_helper._lat_enabled
    CS.useLaneLineSpeed = self.v_cruise_helper.useLaneLineSpeedApply
    CS.carrotCruise = 1 if self.v_cruise_helper.carrot_cruise_active else 0
    CS.paddleStopActive = bool(self.v_cruise_helper._paddle_decel_active or self.v_cruise_helper._paddle_resume_kph > 0)
    CS.parallaxAutoState = (self.v_cruise_helper.parallax_auto.state(CS, self.sm, time.monotonic(), self.v_cruise_helper.parallax_curves)
                            if self.v_cruise_helper._carrot_cruise_mode == 3 else 0)
    if hasattr(self.v_cruise_helper.parallax_auto, 'crossing_track'):
      CS.parallaxCrossingTrackId = self.v_cruise_helper.parallax_auto.crossing_track(CS.parallaxAutoState)

    self.CI.CS.softHoldActive = CS.softHoldActive
    state_done_ns = time.monotonic_ns()
    self.card_diag_stage_current = {
      'decode': (decode_done_ns - recv_ns) // 1000,
      'ci_update': (ci_done_ns - decode_done_ns) // 1000,
      'sm_update': (sm_done_ns - ci_done_ns) // 1000,
      'vision': (vision_done_ns - sm_done_ns) // 1000,
      'state_tail': (state_done_ns - vision_done_ns) // 1000,
      'state_total': (state_done_ns - recv_ns) // 1000,
      'publish': 0,
      'apply': 0,
      'sendcan': 0,
      'total': 0,
    }
    return CS

  def state_publish(self, CS: car.CarState):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    now_ns = time.monotonic_ns()
    sources = self.xiaoge_blindspot_sources
    if sources != self.xiaoge_blindspot_sources_published or \
       now_ns - self.xiaoge_blindspot_sources_published_ns >= XIAOGE_SOURCE_HEARTBEAT_NS:
      # Legacy UI wire format. Only primitive booleans and the timestamp vary.
      flag = (b'false', b'true')
      payload = (b'{"type":"xiaogeBlindspotSources","version":1,"receivedMonoTimeNanos":%d,'
                 b'"left":{"oem":%s,"vision":%s},"right":{"oem":%s,"vision":%s}}' %
                 (now_ns, flag[sources[0]], flag[sources[2]], flag[sources[1]], flag[sources[3]]))
      source_msg = messaging.new_message("customReservedRawData1", size=len(payload), valid=True)
      source_msg.customReservedRawData1 = payload
      self.pm.send("customReservedRawData1", source_msg)
      self.xiaoge_blindspot_sources_published = sources
      self.xiaoge_blindspot_sources_published_ns = now_ns

    # Publish source metadata before the merged carState so UI never sees a new warning with old source colors.
    cs_send = messaging.new_message('carState')
    if self.blinker_cancel is not None:
      now = (CS.radarInput.receiveMonoTime if REPLAY else cs_send.logMonoTime) / 1e9
      if not self.CP.openpilotLongitudinalControl and self.sm.updated['carControl']:
        self.blinker_cancel.echo.record(now, self.sm['carControl'].cruiseControl.cancel)
      CS.autoBlinkerPaused = self.blinker_cancel.update(now, [(str(b.type), b.pressed) for b in CS.buttonEvents], CS.canValid)
      CS.driverRecordingPaused = self.blinker_cancel.camera_paused
    else:
      CS.autoBlinkerPaused = CS.cruiseCancelState
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

  def controls_update(self, CS: car.CarState, CC: car.CarControl):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool_nonblocking("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # Guard the final application boundary, including a queued pre-reboot CC.
      impact_reboot = self.params.get_bool("ImpactDashcamReboot")
      if impact_reboot:
        CC = CC.as_builder()
        CC.enabled = CC.latActive = CC.longActive = False
        CC.actuators = car.CarControl.Actuators.new_message()
        CC.cruiseControl.resume = CC.cruiseControl.override = False
        CC.cruiseControl.cancel = CS.cruiseState.enabled
        CC = CC.as_reader()
      # Independently confirm startup once at the final application boundary.
      # Later input failures do not rearm this process-lifetime latch.
      lateral_ready = self.lateral_startup.update(self.sm, CS, 'carControl')
      if CC.latActive and not lateral_ready:
        CC = CC.as_builder()
        CC.latActive = False
        CC.actuators.torque = 0.0
        CC.actuators.steeringAngleDeg = CS.steeringAngleDeg
        CC.actuators.curvature = 0.0
        CC = CC.as_reader()
      # send car controls over can
      apply_start_ns = time.monotonic_ns()
      self.apply_timing.reset()
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      model_v2 = self.sm['modelV2'] if self.sm.valid['modelV2'] and self.sm.alive['modelV2'] else None
      radar_state = self.sm['radarState'] if self.sm.valid['radarState'] and self.sm.alive['radarState'] else None
      if self.aprk_diag.supported:
        self.CI.CC.aprk_diag_active = self.aprk_diag.busy
      native_cancelled = (CS.autoBlinkerPaused and (CC.leftBlinker or CC.rightBlinker)) or (
        CS.cruiseCancelState and CC.assistantLaneSignalId)
      if native_cancelled or (CC.assistantLaneSignalId and not (CC.latActive and model_v2 is not None and
          model_v2.meta.assistantLaneSignalRoute == 'native' and model_v2.meta.assistantLaneSignalId == CC.assistantLaneSignalId and
          all(self.sm.alive[k] and self.sm.valid[k] and 0 <= time.monotonic()-self.sm.recv_time[k] < .2 for k in ('carControl', 'modelV2')))):
        CC = CC.as_builder()
        CC.leftBlinker = CC.rightBlinker = False
        CC.assistantLaneSignalId = ''
        CC = CC.as_reader()
      self.apply_timing.mark('apply_context')
      if self.kick_output.configured:
        kick_valid = (CS.canValid and not impact_reboot and model_v2 is not None and
                      all(self.sm.valid[k] and self.sm.alive[k] and 0 <= time.monotonic()-self.sm.recv_time[k] < .2
                          for k in ('carControl', 'modelV2')))
        kick_now = time.monotonic()
        self.CI.CC.kick_output_ready = self.kick_output.update(kick_valid, kick_now)
        self.apply_timing.mark('apply_kick_update')
        self.CI.CC.kick_direction = self.kick_output.request(
          CS, kick_now, self.initialized_prev, self.CI.CC.kick_output_ready, clock=time.monotonic,
          model=model_v2 if kick_valid else None, lateral_active=CC.latActive)
        self.CI.CC.kick_request_id = self.kick_output.request_id
        self.apply_timing.mark('apply_kick_request')
      if self.remote_blinker is not None:
        self.remote_blinker_update(time.monotonic())
      if self.nav_turn is not None:
        self.nav_turn_frame += 1
        if self.nav_turn_frame % 5 == 0:
          self.CI.CC.nav_turn = self.nav_turn.update(self.sm, CS, time.monotonic(), self.CI.CC.blinker_control,
                                                     self.params.get_bool('AlwaysLateral'))
      self.last_actuators_output, can_sends = self.CI.apply(CC, now_nanos, model_v2, radar_state)
      if self.aprk_diag.busy:
        can_sends = [m for m in can_sends if m[0] not in APRK_DIAG_RESERVED]
      self.apply_timing.mark('apply_ci')
      can_sends = self.kick_output.isolate(can_sends, model_v2, time.monotonic())
      self.apply_timing.mark('apply_isolate')
      if self.tesla_signals.configured:
        fresh = all(self.sm.seen[s] and self.sm.alive[s] and self.sm.valid[s] and
                    0 <= time.monotonic() - self.sm.recv_time[s] <= 0.2 for s in ('carControl', 'modelV2'))
        signal_now = now_nanos if REPLAY else time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))
        turn_hold_allowed = False
        if lateral_ready and not impact_reboot and not CC.latActive:
          turn_hold_allowed, _ = turn_signal_context(self.sm, CS, time.monotonic(), signal_now, self.params.get_bool("AlwaysLateral"))
        lamp_intent = self.tesla_signals.lane_assistance.update(
          CS, CC, self.sm['modelV2'], self.xiaoge_vision_result, time.monotonic_ns(),
          allowed=fresh and lateral_ready and not impact_reboot and not CS.cruiseCancelState,
          busy=bool(self.sm['modelV2'].meta.autoTurnSignalDirection.raw) or
               (self.tesla_signals.session is not None and not self.tesla_signals.session.lamp_only))
        can_sends.extend(self.tesla_signals.update(CS, CC, self.sm['modelV2'].meta, fresh, signal_now,
                                                 turn_hold_allowed=turn_hold_allowed, lamp_intent=lamp_intent))
      apply_done_ns = time.monotonic_ns()
      self.apply_timing.mark('apply_signals')
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))
      sendcan_done_ns = time.monotonic_ns()
      self.apply_timing.mark('apply_sendcan')
      if self.kick_output.configured:
        self.kick_output.feedback(CS, sendcan_done_ns * 1e-9, can_sends)
      if self.native_voice_indicator is not None:
        self.native_voice_indicator.update(sendcan_done_ns * 1e-9, CC, CS, self.CI.CS, can_sends)
      self.apply_timing.mark('apply_feedback')
      self.apply_detail.update(self.apply_timing.metrics)
      controller_timing = getattr(self.CI.CC, 'runtime_timing', None)
      if isinstance(controller_timing, PhaseTiming):
        self.apply_detail.update(controller_timing.metrics)
      if self.kick_output.configured:
        self.apply_detail.update(self.kick_output.update_timing.metrics)

      process_us = (sendcan_done_ns - self.card_diag_recv_ns) // 1000
      self.card_diag_stage_current['apply'] = (apply_done_ns - apply_start_ns) // 1000
      self.card_diag_stage_current['sendcan'] = (sendcan_done_ns - apply_done_ns) // 1000
      self.card_diag_stage_current['total'] = process_us
      for name in self.card_diag_stage_names:
        stage_us = self.card_diag_stage_current[name]
        self.card_diag_stage_sum_us[name] += stage_us
        self.card_diag_stage_max_us[name] = max(self.card_diag_stage_max_us[name], stage_us)
      self.card_diag_process_max_us = max(self.card_diag_process_max_us, process_us)
      self.card_diag_slow_process += process_us > 5000
      self.card_diag_frames += 1
      if self.card_diag_frames >= 100:
        if should_log_card_diagnostics(self.card_diag_loop_max_us, self.card_diag_process_max_us, self.card_diag_can_timeouts):
          self.report_stages((self.card_diag_can_timeouts, self.card_diag_loop_max_us, self.card_diag_process_max_us,
                              self.card_diag_slow_loop, self.card_diag_slow_process, self.card_diag_frames,
                              self.card_diag_stage_sum_us, self.card_diag_stage_max_us))
        self.card_diag_frames = 0
        self.card_diag_loop_max_us = 0
        self.card_diag_process_max_us = 0
        self.card_diag_slow_loop = 0
        self.card_diag_slow_process = 0
        self.card_diag_can_timeouts = 0
        self.card_diag_stage_sum_us = dict.fromkeys(self.card_diag_stage_names, 0)
        self.card_diag_stage_max_us = dict.fromkeys(self.card_diag_stage_names, 0)

      self.CC_prev = CC

  def step(self):
    cpu_start = time.thread_time()
    self.apply_detail = {}
    CS = self.state_update()

    if self.cruise_main_toggle.update(CS.buttonEvents, self.sm['carControl'].enabled):
      if self.CI.CC is not None and not self.CP.dashcamOnly:
        openpilot_enabled = not self.params.get_bool("OpenpilotEnabledToggle")
        cloudlog.warning(f"Cruise MAIN long press: setting OpenpilotEnabledToggle to {openpilot_enabled}")
        self.params.put_bool("OpenpilotEnabledToggle", openpilot_enabled)
        self.params.put_bool("OnroadCycleRequested", True)
      else:
        cloudlog.warning("Cruise MAIN long press ignored: vehicle has no openpilot controller")

    publish_start_ns = time.monotonic_ns()
    self.state_publish(CS)
    self.card_diag_stage_current['publish'] = (time.monotonic_ns() - publish_start_ns) // 1000

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    diag_now = time.clock_gettime(time.CLOCK_BOOTTIME) if self.aprk_diag.supported else time.monotonic()
    diag_owner_busy = any(getattr(self.CI.CC, name, 0) for name in ('aprk_state', 'steer_angle_test', 'spas_steer_test'))
    diag_sends = self.aprk_diag.update(CS, self.sm, time.monotonic(), diag_now, initialized and self.initialized_prev,
                                     owner_busy=diag_owner_busy)
    if diag_sends:
      with log.Event.from_bytes(can_list_to_can_capnp(diag_sends, msgtype='sendcan', valid=CS.canValid)) as event:
        diag_msg = event.as_builder()
      diag_msg.logMonoTime = int(diag_now * 1e9)  # pandad uses BOOTTIME, including time spent suspended
      self.pm.send('sendcan', diag_msg)
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'])

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.runtime_diagnostics.record(
      context={'can_backend': CAN_BACKEND, 'cruise_frame': self.v_cruise_helper.frame,
               'cruise_params_refreshed': (self.v_cruise_helper.frame - 1) % 10 == 0,
               'state_receive_mono_ns': self.card_diag_recv_ns},
      work_ms=(time.monotonic_ns() - self.card_diag_recv_ns) / 1e6,
      thread_cpu_ms=(time.thread_time() - cpu_start) * 1000,
      **{f'{name}_ms': value / 1000 for name, value in self.card_diag_stage_current.items()},
      **self.v_cruise_helper.runtime_timing,
      **self.apply_detail,
    )

  def _refresh_params(self):
    self.is_metric = self.params.get_bool("IsMetric")
    self.experimental_mode = self.params.get_bool("ExperimentalMode") and self.CP.openpilotLongitudinalControl

  def _vehicle_tuning(self, io):
    from openpilot.common.control_io import Tuning

    brand = self.CP.brand
    if brand not in ('gm', 'hyundai', 'toyota', 'honda', 'mazda'):
      return None
    ints = ('CustomSteerMax', 'CustomSteerDeltaUp', 'CustomSteerDeltaDown')
    floats = bools = ()
    if brand == 'hyundai':
      ints += ('MaxAngleFrames', 'CustomSteerDeltaUpLC', 'CustomSteerDeltaDownLC', 'HDPuse', 'HapticFeedbackWhenSpeedCamera',
               'CruiseButtonTest1', 'CruiseButtonTest2', 'CruiseButtonTest3', 'CanfdDebug', 'VehicleSpeedCameraDistanceTime',
               'AutoNaviSpeedBumpSpeed', 'AutoNaviSpeedBumpTime', 'AutoNaviSpeedBumpEndDistance', 'AutoNaviSpeedDecelRate',
               'AutoNaviSpeedSafetyFactor', 'CruiseButtonLongDelay')
      floats = ('CarrotCruiseDecel', 'CarrotCruiseAtcDecel')
      ints += ('VehicleNaviCanControl', 'VehicleNaviCurveSpeedFactor', 'AutoCurveSpeedLowerLimit', 'VehicleNaviCurveCtrlEnd',
               'AutoNaviSpeedCtrlMode', 'EnableCornerRadar', 'CanfdBlinkerKickMode', 'HyundaiCameraSCC',
               'AutoCruiseControl', 'SpeedFromPCM', 'PaddleMode', 'LaneLineCheck', 'CcncLaneTypeDetection')
      bools = ('VehicleNaviSchoolZoneControl', 'VehicleNaviRampCurveControl', 'VehicleNaviDecelCancel', 'VehicleNaviDecelCancelBox',
               'VehicleNaviDecelCancelMobileZone', 'VehicleNaviDecelCancelBump', 'VehicleNaviDecelCancelUnknown',
               'VehicleNaviDecelCancelEarlyWarning', 'VehicleNaviSectionAvgControl')
    elif brand == 'gm':
      bools = ('LongPitch', 'EVTable', 'IsMetric')
    elif brand == 'mazda':
      ints = ('SpeedFromPCM',)
    vehicle = Tuning(io, self.params, ints=ints, floats=floats, bools=bools)
    self.CI.CS.control_params = vehicle
    if brand == 'hyundai':
      self.CI.CS.op_params = vehicle
      if self.CI.CC is not None:
        self.CI.CC.hyundai_jerk.params = vehicle
    return vehicle

  def card_thread(self):
    from openpilot.common.control_io import ControlIO, Tuning

    io = ControlIO(split=self.kick_output.configured)
    self.params = Tuning(io, self.params, live=('ImpactDashcamReboot', 'AlwaysLateral', 'IsOnroad', 'CanfdBlinkerKick'))
    self.kick_output.params = self.params
    if self.kick_output.configured:
      self.kick_output.bind_io(io)
    helper = self.v_cruise_helper
    # Gap requests read and verify persisted settings, independent of CAN ownership.
    helper.assistant_speed.bind_cereal(io.background, Params())
    helper.bluetooth_commands.bind_cereal()
    io.background.every(self._refresh_params, .1)
    helper.params = Tuning(io, helper.params, live=('SoftHoldOnCancel', 'DisengageOnAccelerator', 'ActivateCruiseAfterBrake'),
                           ints=('AutoGasTokSpeed', 'AutoGasCancelSpeed', 'AutoGasSyncSpeed', 'UseLaneLineSpeed',
                                 'CruiseSpeedUnit', 'CruiseButtonLongDelay', 'CruiseSpeedUnitBasic', 'AutoRoadSpeedLimitOffset',
                                 'AutoCruiseControl', 'SpeedFromPCM', 'PaddleMode', 'CruiseButtonMode', 'CarrotCruiseMode',
                                 'CarrotCruiseSteeringMode', 'CancelButtonMode', 'LfaButtonMode', 'TurnSpeedControlMode'),
                           floats=('ApplyModelSpeed', 'AutoSpeedUptoRoadSpeedLimit', 'AutoRoadSpeedAdjust', 'AutoNaviSpeedSafetyFactor',
                                   'CruiseOnDist', 'CruiseSpeed1', 'CruiseSpeed2', 'CruiseSpeed3', 'CruiseSpeed4', 'CruiseSpeed5'))
    vehicle = self._vehicle_tuning(io)
    self.report_stages = io.background.writer(report_card_stages)
    self.runtime_diagnostics.defer_reports(io.background)
    io.start()
    try:
      while True:
        if vehicle is not None:
          vehicle.begin_frame()
        helper.params.begin_frame()
        self.step()
        self.rk.monitor_time()
    finally:
      io.close()


def main():
  # Share core5 with lower-priority radard, leaving isolated core6 for camera work.
  config_realtime_process(5, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
