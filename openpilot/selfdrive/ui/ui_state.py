import pyray as rl
import numpy as np
import time
import threading
from collections.abc import Callable
from enum import Enum
from openpilot.cereal import messaging, car, log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.egpu_recovery_status import read_status as read_egpu_recovery, recovery_badge
from openpilot.selfdrive.modeld.helpers import active_usbgpu_compiled_path, usbgpu_compile_pending
from openpilot.selfdrive.modeld.big_model import model_cache_dir
from openpilot.selfdrive.modeld.big_model_status import delivery_badge, read_big_model_status
from openpilot.selfdrive.ui.carrot_param_cache import RealtimeUiParamSnapshot, TimedSnapshotCache, read_realtime_ui_params
from openpilot.selfdrive.ui.lib.prime_state import PrimeState
from openpilot.selfdrive.ui.renderer_select import ui_services
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.hardware import HARDWARE, PC

IS_MICI = HARDWARE.get_device_type() == "mici"
BACKLIGHT_OFFROAD = 65 if IS_MICI else 50
SCREEN_OFF_TOUCH_WAKE_S = 5.0


class UIStatus(Enum):
  DISENGAGED = "disengaged"
  ENGAGED = "engaged"
  OVERRIDE = "override"


class UIState:
  _instance: 'UIState | None' = None

  def __new__(cls):
    if cls._instance is None:
      cls._instance = super().__new__(cls)
      cls._instance._initialize()
    return cls._instance

  def _initialize(self):
    self.params = Params()
    self.params_memory = Params("/dev/shm/params")
    self.sm = messaging.SubMaster(
      ui_services([
        "modelV2",
        "controlsState",
        "onroadEvents",
        "liveCalibration",
        "radarState",
        "liveTracks",
        "deviceState",
        "pandaStates",
        "carParams",
        "driverMonitoringState",
        "driverEncodeIdx",
        "carState",
        "driverStateV2",
        "roadCameraState",
        "wideRoadCameraState",
        "managerState",
        "selfdriveState",
        "longitudinalPlan",
        "gpsLocationExternal",
        "carOutput",
        "carControl",
        "liveParameters",
        "rawAudioData",
        "carrotMan",
        "carrotNavi",
        "peripheralState",
        "liveDelay",
        "liveTorqueParameters",
        "lateralPlan",
        "customReservedRawData0",
        "customReservedRawData1",
        "obdData",
      ])
    )

    self.prime_state = PrimeState()

    # UI Status tracking
    self.status: UIStatus = UIStatus.DISENGAGED
    self.lat_active: bool = False
    self.started_frame: int = 0
    self.started_time: float = 0.0
    self._engaged_prev: bool = False
    self._started_prev: bool = False

    # Core state variables
    self._realtime_params = TimedSnapshotCache(
      RealtimeUiParamSnapshot(),
      lambda: read_realtime_ui_params(self.params),
    )
    realtime_params = self._realtime_params.refresh(time.monotonic())
    self.is_metric: bool = realtime_params.is_metric
    self.is_release = self.params.get_bool("IsReleaseBranch")
    self.always_on_dm: bool = realtime_params.always_on_dm
    self.dm_preview_always: bool = realtime_params.dm_preview_always
    self.dm_enabled: bool = realtime_params.dm_enabled
    self._record_audio_param: bool = realtime_params.record_audio
    self.started: bool = False
    self.ignition: bool = False
    self.recording_audio: bool = False
    self.panda_type: log.PandaState.PandaType = log.PandaState.PandaType.unknown
    self.personality: log.LongitudinalPersonality = log.LongitudinalPersonality.standard
    self.has_longitudinal_control: bool = False
    self.CP: car.CarParams | None = None
    self.light_sensor: float = -1.0
    self._param_update_time: float = 0.0

    # Callbacks
    self._offroad_transition_callbacks: list[Callable[[], None]] = []
    self._engaged_transition_callbacks: list[Callable[[], None]] = []

    # Brightness and UI options
    self.show_brightness_ratio: float = 1.0
    self.screen_off: bool = False
    self.show_model_view: int = 0
    self.share_data: bool = False
    self.show_camera_with_cluster: bool = False
    self.usbgpu_present: bool = False
    self.usbgpu_compiled: bool = False
    self.usbgpu_compile_pending: bool = False
    self.usbgpu_delivery_badge = None
    self.usbgpu_recovery_badge = None
    self.usbgpu_loading: bool = False
    self.usbgpu_active: bool = False
    self.usbgpu_startup_failed: bool = False
    self.jetlink_badge = None
    self.can_link = False  # Jetson USB CAN connected to this comma (openpilot.common.can_link)
    self.obd_ble_dongle: bool = False  # a BLE OBD dongle is picked (ObdBleAddress): mici side column (obdData)
    self.gps_speed_ratio: float = 0.0  # GpsSpeedCalib on: learned true/vEgo ratio for the mici "(true speed)" text
    self.gps_speed_calib: bool = False  # GpsSpeedCalib toggle (mici shows "(보정 중 N%)" until a ratio is learned)
    self.gps_speed_samples: float = 0.0  # GpsSpeedRatioWeight: samples stored so far (saved every 60 s)

    self.update_params()

  def add_offroad_transition_callback(self, callback: Callable[[], None]):
    self._offroad_transition_callbacks.append(callback)

  def add_engaged_transition_callback(self, callback: Callable[[], None]):
    self._engaged_transition_callbacks.append(callback)

  @property
  def engaged(self) -> bool:
    return self.started and self.sm["selfdriveState"].enabled

  def is_onroad(self) -> bool:
    return self.started

  def is_offroad(self) -> bool:
    return not self.started

  def update(self) -> None:
    self.prime_state.start()  # start thread after manager forks ui
    self.sm.update(0)
    self._update_state()
    self._update_status()
    if time.monotonic() - self._param_update_time > 5.0:
      self.update_params()
    device.update()

  def _update_state(self) -> None:
    # Handle panda states updates
    if self.sm.updated["pandaStates"]:
      panda_states = self.sm["pandaStates"]

      if len(panda_states) > 0:
        # Get panda type from first panda
        self.panda_type = panda_states[0].pandaType
        # Check ignition status across all pandas
        if self.panda_type != log.PandaState.PandaType.unknown:
          self.ignition = any(state.ignitionLine or state.ignitionCan for state in panda_states)
    elif self.sm.frame - self.sm.recv_frame["pandaStates"] > 5 * rl.get_fps():
      self.panda_type = log.PandaState.PandaType.unknown

    # Handle wide road camera state updates
    if self.sm.updated["wideRoadCameraState"]:
      cam_state = self.sm["wideRoadCameraState"]
      self.light_sensor = max(100.0 - cam_state.exposureValPercent, 0.0)
    elif not self.sm.alive["wideRoadCameraState"] or not self.sm.valid["wideRoadCameraState"]:
      self.light_sensor = -1

    # Update started state
    self.started = self.sm["deviceState"].started and self.ignition

    # Update recording audio state
    realtime_params = self._realtime_params.refresh(time.monotonic())
    self._record_audio_param = realtime_params.record_audio
    self.recording_audio = self._record_audio_param and self.started
    self.is_metric = realtime_params.is_metric
    self.always_on_dm = realtime_params.always_on_dm
    self.dm_preview_always = realtime_params.dm_preview_always
    self.dm_enabled = realtime_params.dm_enabled

  def _update_status(self) -> None:
    if self.started and self.sm.updated["selfdriveState"]:
      ss = self.sm["selfdriveState"]
      state = ss.state

      if state in (log.SelfdriveState.OpenpilotState.preEnabled, log.SelfdriveState.OpenpilotState.overriding):
        self.status = UIStatus.OVERRIDE
      else:
        self.status = UIStatus.ENGAGED if ss.enabled else UIStatus.DISENGAGED

      self.lat_active = self.sm["carControl"].latActive

    # Check for engagement state changes
    if self.engaged != self._engaged_prev:
      for callback in self._engaged_transition_callbacks:
        callback()
      self._engaged_prev = self.engaged

    # Handle onroad/offroad transition
    if self.started != self._started_prev or self.sm.frame == 1:
      if self.started:
        self.status = UIStatus.DISENGAGED
        self.started_frame = self.sm.frame
        self.started_time = time.monotonic()

      for callback in self._offroad_transition_callbacks:
        callback()

      self._started_prev = self.started

  def update_params(self) -> None:
    # For slower operations
    # Update longitudinal control state
    CP_bytes = self.params.get("CarParamsPersistent")
    if CP_bytes is not None:
      self.CP = messaging.log_from_bytes(CP_bytes, car.CarParams)
      if self.CP.alphaLongitudinalAvailable:
        self.has_longitudinal_control = self.params.get_bool("AlphaLongitudinalEnabled")
      else:
        self.has_longitudinal_control = self.CP.openpilotLongitudinalControl

    self.show_debug_ui = self.params.get_int("ShowDebugUI")
    self.show_date_time = self.params.get_int("ShowDateTime")
    self.show_radar_info = self.params.get_int("ShowRadarInfo")
    self.show_brightness_ratio: float = self.params.get_int("ShowCustomBrightness") / 100.0
    self.screen_off = IS_MICI and self.params.get("ScreenOn", return_default=True) is False  # unset key keeps the screen on
    self.show_model_view = self.params.get_int("ShowModelView")
    self.share_data = self.params.get_bool("ShareData")
    self.show_camera_with_cluster = self.params.get_int("ShowCameraWithCluster") == 1
    self.usbgpu_present = self.params.get_bool("UsbGpuPresent")
    # Runtime may temporarily fall back to the previous model's PKL. Keep the
    # UI completion state tied to the active model so that fallback use does
    # not look like the newly downloaded model was already compiled.
    self.usbgpu_compiled = active_usbgpu_compiled_path() is not None
    self.usbgpu_compile_pending = usbgpu_compile_pending()
    self.usbgpu_delivery_badge = delivery_badge(read_big_model_status(model_cache_dir()))
    self.usbgpu_loading = self.params.get_bool("UsbGpuLoading")
    self.usbgpu_active = self.params.get_bool("UsbGpuActive")
    self.usbgpu_startup_failed = self.params.get_bool("UsbGpuStartupFailed")
    self.usbgpu_recovery_badge = recovery_badge(read_egpu_recovery())
    from openpilot.common.jetlink_status import badge
    self.jetlink_badge = badge()
    from openpilot.common.can_link import connected
    self.can_link = connected()
    self.obd_ble_dongle = bool(self.params.get("ObdBleAddress"))
    self.gps_speed_calib = self.params.get_bool("GpsSpeedCalib")
    self.gps_speed_ratio = self.params.get_float("GpsSpeedRatio") if self.gps_speed_calib else 0.0
    self.gps_speed_samples = self.params.get_float("GpsSpeedRatioWeight") if self.gps_speed_calib else 0.0

    self._param_update_time = time.monotonic()


class Device:
  def __init__(self):
    self._ignition = False
    self._interaction_time: float = -1
    self._override_interactive_timeout: int | None = None
    self._interactive_timeout_callbacks: list[Callable] = []
    self._prev_timed_out = False
    self._awake: bool = True

    self._offroad_brightness: int = BACKLIGHT_OFFROAD
    self._last_brightness: int = 0
    self._brightness_filter = FirstOrderFilter(BACKLIGHT_OFFROAD, 2.00, 1 / gui_app.target_fps)
    self._brightness_thread: threading.Thread | None = None
    self._brightness_timer: int = 20
    self._screen_off_wake_until: float = 0.0

  @property
  def awake(self) -> bool:
    return self._awake

  def set_override_interactive_timeout(self, timeout: int | None) -> None:
    # Override the interactive timeout duration temporarily
    self._override_interactive_timeout = timeout
    self._reset_interactive_timeout()

  @property
  def interactive_timeout(self) -> int:
    if self._override_interactive_timeout is not None:
      return self._override_interactive_timeout

    ignition_timeout = 10 if gui_app.big_ui() else 5
    return ignition_timeout if ui_state.ignition else 30

  def _reset_interactive_timeout(self) -> None:
    self._interaction_time = time.monotonic() + self.interactive_timeout

  def add_interactive_timeout_callback(self, callback: Callable):
    self._interactive_timeout_callbacks.append(callback)

  def update(self):
    # do initial reset
    if self._interaction_time <= 0:
      self._reset_interactive_timeout()

    self._update_brightness()
    self._update_wakefulness()

  def set_offroad_brightness(self, brightness: int | None):
    if brightness is None:
      brightness = BACKLIGHT_OFFROAD
    self._offroad_brightness = min(max(brightness, 0), 100)

  def _update_brightness(self):
    clipped_brightness = self._offroad_brightness

    if ui_state.started and ui_state.light_sensor >= 0:
      clipped_brightness = ui_state.light_sensor

      # CIE 1931 - https://www.photonstophotos.net/GeneralTopics/Exposure/Psychometric_Lightness_and_Gamma.htm
      if clipped_brightness <= 8:
        clipped_brightness = clipped_brightness / 903.3
      else:
        clipped_brightness = ((clipped_brightness + 16.0) / 116.0) ** 3.0

      clipped_brightness = float(np.clip(100.0 * clipped_brightness, 10.0, 100.0))
      ratio = ui_state.show_brightness_ratio
      if ratio <= 0.0:
        try:
          exp_val = ui_state.sm['wideRoadCameraState'].exposureValPercent
          auto_ratio = float(np.interp(exp_val, [0.0, 15.0], [0.8, 0.3]))
          clipped_brightness *= auto_ratio
        except Exception:
          pass
      elif self._brightness_timer <= 0:
        clipped_brightness *= ratio
      else:
        self._brightness_timer -= 1

    else:
      self._brightness_timer = 20

    brightness = round(self._brightness_filter.update(clipped_brightness))
    if not self._awake:
      brightness = 0

    if brightness != self._last_brightness:
      if self._brightness_thread is None or not self._brightness_thread.is_alive():
        self._brightness_thread = threading.Thread(target=HARDWARE.set_screen_brightness, args=(brightness,))
        self._brightness_thread.start()
        self._last_brightness = brightness

  def _update_wakefulness(self):
    # Handle interactive timeout
    ignition_just_turned_off = not ui_state.ignition and self._ignition
    self._ignition = ui_state.ignition

    touched = any(ev.left_down for ev in gui_app.mouse_events)
    if ignition_just_turned_off or touched:
      self._reset_interactive_timeout()
      self._brightness_timer = 20

    interaction_timeout = time.monotonic() > self._interaction_time
    if interaction_timeout and not self._prev_timed_out:
      for callback in self._interactive_timeout_callbacks:
        callback()
    self._prev_timed_out = interaction_timeout

    if touched:
      self._screen_off_wake_until = time.monotonic() + SCREEN_OFF_TOUCH_WAKE_S
    screen_off = ui_state.screen_off and time.monotonic() > self._screen_off_wake_until and not self._alert_visible()
    self._set_awake((ui_state.ignition or not interaction_timeout or PC) and not screen_off)

  @staticmethod
  def _alert_visible() -> bool:
    if not ui_state.started:
      return False
    sm = ui_state.sm
    # a stale selfdriveState is drawn as a critical alert too. The dashcam-mode notice is up the whole drive (11-01 route
    # 57: 6000/6000 frames), so it must not keep ScreenOn=0 from turning the screen off
    ss = sm['selfdriveState']
    stale = time.monotonic() - sm.recv_time['selfdriveState'] > 1.0
    return stale or (ss.alertSize != 0 and not ss.alertType.startswith('dashcamMode/'))

  def _set_awake(self, on: bool):
    if on != self._awake:
      self._awake = on
      cloudlog.debug(f"setting display power {int(on)}")
      HARDWARE.set_display_power(on)
      gui_app.set_should_render(on)


# Global instance
ui_state = UIState()
device = Device()
