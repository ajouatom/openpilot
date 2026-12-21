import json
import math
import time
import numpy as np
import pyray as rl
from dataclasses import dataclass
from typing import Optional
from openpilot.selfdrive.carrot.speed_calib import MIN_SAMPLES as SPEED_CALIB_MIN_SAMPLES
from openpilot.common.constants import CV
from openpilot.selfdrive.carrot.deceleration_source import (
  deceleration_source_presentation,
  external_navigation_connected,
  format_vehicle_navi_junction,
  navigation_status_presentation,
)
# from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar # 아이콘에 토크 적용: 토크바 미사용
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH, blend_colors
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.hardware.usbgpu import usbgpu_badge_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.selfdrive.car.parallax_auto import OFF, READY, REQUESTS
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.text_draw import draw_text_ui_style
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.lib.overlay_cache import OverlayLayer
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.cereal import log
from openpilot.common.params import Params
from datetime import datetime
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY

EventName = log.OnroadEvent.EventName

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'

SET_SPEED_PERSISTENCE = 2.5  # seconds
DEFAULT_MAX_LAT_ACCEL = 3.0  # m/s^2
CRUISE_SPEED_ANIMATION_START = 120
CRUISE_SPEED_ANIMATION_MAX = 100
CRUISE_SPEED_ANIMATION_STEP = 12
CRUISE_SPEED_ANIMATION_START_SIZE = 96
CRUISE_SPEED_ANIMATION_TARGET_SIZE = 40

@dataclass(frozen=True)
class SetSpeedOverrideState:
  active: bool
  speed_kph: float
  label: str
  speed_color_mode: int # 0: white, 1: eco green, 2: orange, 3: vehicle-navigation blue, 4: external-navigation green
  force_persist: bool


class SetSpeedOverride:

  def compute(self, sm, set_speed_kph: float) -> SetSpeedOverrideState:
    # 1) eco (highest)
    cruise_target = None
    try:
      cruise_target = float(sm['longitudinalPlan'].cruiseTarget)
    except Exception:
      cruise_target = None

    if cruise_target is not None and cruise_target > (set_speed_kph + 0.5):
      return SetSpeedOverrideState(
        active=True,
        speed_kph=cruise_target,
        label="eco",
        speed_color_mode=1,
        force_persist=True,   # eco 조건 유지되는 동안 계속 표시
      )

    # 2) apply_speed (desiredSpeed/source)
    desired_speed = None
    desired_source = ""
    try:
      desired_speed = float(sm['carrotMan'].desiredSpeed)
      desired_source = str(sm['carrotMan'].desiredSource or "")
    except Exception:
      desired_speed = None
      desired_source = ""

    if desired_speed is not None and 0 < desired_speed < 200 and desired_speed < set_speed_kph:
      label, speed_color_mode = deceleration_source_presentation(desired_source)
      return SetSpeedOverrideState(
        active=True,
        speed_kph=desired_speed,
        label=label,
        speed_color_mode=speed_color_mode,
        force_persist=True,   # 조건 유지되는 동안 계속 표시
      )

    # 3) default
    return SetSpeedOverrideState(
      active=False,
      speed_kph=set_speed_kph,
      label=tr("MAX"),
      speed_color_mode=0,
      force_persist=False,
    )

@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 36
  set_speed: int = 112


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)


FONT_SIZES = FontSizes()
COLORS = Colors()

def true_speed_text(v_ego: float, ratio: float, is_metric: bool, shown: float) -> str:
  """GpsSpeedCalib: "95" = true speed (vEgo x learned GPS ratio, speed_calib.py), drawn centred under the big number.

  Owner 12-09: just "100" over the true speed; owner 12-11: no parentheses. The km / % gap is in Carrot Web > 설정 >
  기기 > 캘리브레이션 상태.
  "" while off or not learned. `shown` (the big number) is kept in the signature for the call site / tests.
  """
  if ratio <= 0:
    return ""
  true = max(0.0, v_ego) * ratio * (CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH)
  return f"{round(true)}"


def calibrating_text(enabled: bool, ratio: float, samples: float, min_samples: int = 300) -> str:
  """GpsSpeedCalib on but nothing learned yet: badge label "속도 보정 중 40%" (owner 12-09: Jetson-badge size).

  Progress = stored samples / MIN_SAMPLES (saved every 60 s), capped at 99 % until the ratio is published.
  """
  if not enabled or ratio > 0:
    return ""
  return f"속도 보정 중 {min(99, int(max(0.0, samples) * 100 / max(1, min_samples)))}%"


# CPU-core + GPU usage bars next to the CPU/SR debug lines (owner 12-12). Pure helpers so the layout is testable.
USAGE_PAD, USAGE_GAP, USAGE_SEP, USAGE_BAR_MAX = 3, 1, 4, 10  # px: box padding, gap between CPU bars, CPU|GPU gap, max bar


def usage_bar_layout(x, right, n_cpu):
  """Bars stretched to fill [x, right] (owner: as close to the CPU text and the Jetson badge as possible).

  Returns (bar x list: n CPU bars then the GPU bar, bar width, separator x, box width) or None when the space cannot
  hold 3 px bars. Bars never get wider than USAGE_BAR_MAX, so without a badge the box simply ends earlier.
  """
  bar_w = min(USAGE_BAR_MAX, (right - x - 2 * USAGE_PAD - (n_cpu - 1) * USAGE_GAP - USAGE_SEP) / (n_cpu + 1))
  if n_cpu < 1 or bar_w < 3:
    return None
  xs = [x + USAGE_PAD + i * (bar_w + USAGE_GAP) for i in range(n_cpu)]
  gpu_x = xs[-1] + bar_w + USAGE_SEP
  return xs + [gpu_x], bar_w, xs[-1] + bar_w + USAGE_SEP / 2, gpu_x + bar_w + USAGE_PAD - x


def usage_level(pct):
  """0 normal (translucent white), 1 busy >= 85 % (amber), 2 saturated >= 95 % (red)."""
  return 2 if pct >= 95 else 1 if pct >= 85 else 0


# OBD side column (BLE OBD dongle picked on the Carrot Web Bluetooth page -> obdData). Pure helper, testable on a host.
OBD_TIRE_STALE_NS = 30 * 10**9  # tiresMonoTime older than this shows "--"
OBD_TIRE_LOW_PSI = 31.0  # below this the column shows that tire in red
OBD_TIRE_NAMES = ("FL", "FR", "RL", "RR")
OBD_SIDE_LABEL_SEC = 5.0  # what-is-this labels after entering the driving screen or tapping the column
# Colours (owner 12-12, fixed): battery rows light green; power and the BMS limit turn orange while charging (regen).
OBD_BATT_RGB, OBD_CHARGE_RGB = (200, 255, 215), (255, 160, 60)


def obd_side_rows(tires, tires_mono_ns, now_ns, batt_temp, pack_voltage=math.nan, pack_power=math.nan,
                  limit_out=math.nan, limit_in=math.nan):
  """[(value, unit, label, kind, rgb)] top to bottom (owner 12-11: one number per item instead of the 2x2 tire grid).

  rgb: the battery group's colour (OBD_CHARGE_RGB for power and limit while charging, else OBD_BATT_RGB), None for the
  fixed tire colours.

  Owner 12-12 order: battery group (pack voltage, power kW + driving / - regen, BMS limit, battery temperature; EV
  only) then tire group (pressure, temperature; white, a low tire red). kind: "volt" | "power" | "limit" | "batt_temp"
  | "psi" | "low" | "tire_temp".
  - limit (one line, smaller font; owner 12-12): follows the power row's sign. Discharging -> available discharge
    power ("277", green), regen (power row shows a minus) -> available charge power with the same minus ("-147",
    orange like the regen power). Unit "max" and drawn translucent and smaller so it reads as a side value, not the
    current power (owner 12-12, over a box or a usage bar).
  - tire pressure: 4-tire average. An average hides one low tire (30 + 40 x 3 = 37.5), so when any read is below
    OBD_TIRE_LOW_PSI the lowest tire's psi and position show instead (kind "low", red).
  - tire temperature: 4-tire average.
  - battery temperature: BMS battTempMax; the caller passes NaN unless an EV profile is publishing, so the row only
    exists on EVs.
  NaN tires are left out of the averages. A row without a value is left out (owner 12-12: no "--"), so no fresh read
  gives no tire rows at all. tiresMonoTime and now_ns are both CLOCK_MONOTONIC.
  """
  fresh = len(tires) == 4 and tires_mono_ns > 0 and 0 <= now_ns - tires_mono_ns <= OBD_TIRE_STALE_NS
  psi = [(t.pressurePsi, name) for t, name in zip(tires, OBD_TIRE_NAMES) if fresh and math.isfinite(t.pressurePsi)]
  temp = [t.temperatureC for t in tires if fresh and math.isfinite(t.temperatureC)]
  lowest = min(psi, default=None)
  rows = []
  if math.isfinite(pack_voltage) and pack_voltage > 0:
    rows.append((f"{round(pack_voltage)}", "V", "pack voltage", "volt", OBD_BATT_RGB))
  regen = math.isfinite(pack_power) and round(pack_power) < 0  # same test as the "-5" the power row shows
  flow_rgb = OBD_CHARGE_RGB if regen else OBD_BATT_RGB
  if math.isfinite(pack_power):
    rows.append((f"{round(pack_power)}", "kW", "power", "power", flow_rgb))
  limit = limit_in if regen else limit_out
  if math.isfinite(limit) and limit > 0:
    rows.append((f"{'-' if regen else ''}{round(limit)}", "max", "max charge" if regen else "max discharge", "limit",
                 flow_rgb))
  if math.isfinite(batt_temp):
    rows.append((f"{round(batt_temp)}", "°C", "battery temperature", "batt_temp", OBD_BATT_RGB))
  if lowest is not None and lowest[0] < OBD_TIRE_LOW_PSI:
    rows.append((f"{lowest[0]:.1f}", lowest[1], "tire pressure", "low", None))  # position in the unit slot: "29.8RR"
  elif psi:
    rows.append((f"{sum(p for p, _ in psi) / len(psi):.1f}", "psi", "tire pressure", "psi", None))
  if temp:
    rows.append((f"{round(sum(temp) / len(temp))}", "°C", "tire temperature", "tire_temp", None))
  return rows


# OBD side column (BLE OBD dongle picked on the Carrot Web Bluetooth page -> obdData). Pure helper, testable on a host.
OBD_TIRE_STALE_NS = 30 * 10**9  # tiresMonoTime older than this shows "--"
OBD_TIRE_LOW_PSI = 31.0  # below this the column shows that tire in red
OBD_TIRE_NAMES = ("FL", "FR", "RL", "RR")
OBD_SIDE_LABEL_SEC = 5.0  # what-is-this labels after entering the driving screen or tapping the column
# Colours (owner 12-12, fixed): battery rows light green; power and the BMS limit turn orange while charging (regen).
OBD_BATT_RGB, OBD_CHARGE_RGB = (200, 255, 215), (255, 160, 60)


def obd_side_rows(tires, tires_mono_ns, now_ns, batt_temp, pack_voltage=math.nan, pack_power=math.nan,
                  limit_out=math.nan, limit_in=math.nan):
  """[(value, unit, label, kind, rgb)] top to bottom (owner 12-11: one number per item instead of the 2x2 tire grid).

  rgb: the battery group's colour (OBD_CHARGE_RGB for power and limit while charging, else OBD_BATT_RGB), None for the
  fixed tire colours.

  Owner 12-12 order: battery group (pack voltage, power kW + driving / - regen, BMS limit, battery temperature; EV
  only) then tire group (pressure, temperature; white, a low tire red). kind: "volt" | "power" | "limit" | "batt_temp"
  | "psi" | "low" | "tire_temp".
  - limit (one line, smaller font; owner 12-12): follows the power row's sign. Discharging -> available discharge
    power ("277", green), regen (power row shows a minus) -> available charge power with the same minus ("-147",
    orange like the regen power). Unit "max" and drawn translucent and smaller so it reads as a side value, not the
    current power (owner 12-12, over a box or a usage bar).
  - tire pressure: 4-tire average. An average hides one low tire (30 + 40 x 3 = 37.5), so when any read is below
    OBD_TIRE_LOW_PSI the lowest tire's psi and position show instead (kind "low", red).
  - tire temperature: 4-tire average.
  - battery temperature: BMS battTempMax; the caller passes NaN unless an EV profile is publishing, so the row only
    exists on EVs.
  NaN tires are left out of the averages. A row without a value is left out (owner 12-12: no "--"), so no fresh read
  gives no tire rows at all. tiresMonoTime and now_ns are both CLOCK_MONOTONIC.
  """
  fresh = len(tires) == 4 and tires_mono_ns > 0 and 0 <= now_ns - tires_mono_ns <= OBD_TIRE_STALE_NS
  psi = [(t.pressurePsi, name) for t, name in zip(tires, OBD_TIRE_NAMES) if fresh and math.isfinite(t.pressurePsi)]
  temp = [t.temperatureC for t in tires if fresh and math.isfinite(t.temperatureC)]
  lowest = min(psi, default=None)
  rows = []
  if math.isfinite(pack_voltage) and pack_voltage > 0:
    rows.append((f"{round(pack_voltage)}", "V", "pack voltage", "volt", OBD_BATT_RGB))
  regen = math.isfinite(pack_power) and round(pack_power) < 0  # same test as the "-5" the power row shows
  flow_rgb = OBD_CHARGE_RGB if regen else OBD_BATT_RGB
  if math.isfinite(pack_power):
    rows.append((f"{round(pack_power)}", "kW", "power", "power", flow_rgb))
  limit = limit_in if regen else limit_out
  if math.isfinite(limit) and limit > 0:
    rows.append((f"{'-' if regen else ''}{round(limit)}", "max", "max charge" if regen else "max discharge", "limit",
                 flow_rgb))
  if math.isfinite(batt_temp):
    rows.append((f"{round(batt_temp)}", "°C", "battery temperature", "batt_temp", OBD_BATT_RGB))
  if lowest is not None and lowest[0] < OBD_TIRE_LOW_PSI:
    rows.append((f"{lowest[0]:.1f}", lowest[1], "tire pressure", "low", None))  # position in the unit slot: "29.8RR"
  elif psi:
    rows.append((f"{sum(p for p, _ in psi) / len(psi):.1f}", "psi", "tire pressure", "psi", None))
  if temp:
    rows.append((f"{round(sum(temp) / len(temp))}", "°C", "tire temperature", "tire_temp", None))
  return rows


class TurnIntent(Widget):
  FADE_IN_ANGLE = 30  # degrees

  def __init__(self):
    super().__init__()
    self._pre = False
    self._turn_intent_direction: int = 0

    self._turn_intent_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._turn_intent_rotation_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._txt_turn_intent_left: rl.Texture = gui_app.texture('icons_mici/turn_intent_left.png', 50, 20)
    self._txt_turn_intent_right: rl.Texture = gui_app.texture('icons_mici/turn_intent_left.png', 50, 20, flip_x=True)

  def _render(self, _):
    if self._turn_intent_alpha_filter.x > 1e-2:
      turn_intent_texture = self._txt_turn_intent_right if self._turn_intent_direction == 1 else self._txt_turn_intent_left
      src_rect = rl.Rectangle(0, 0, turn_intent_texture.width, turn_intent_texture.height)
      dest_rect = rl.Rectangle(self._rect.x + self._rect.width / 2, self._rect.y + self._rect.height / 2,
                               turn_intent_texture.width, turn_intent_texture.height)

      origin = (turn_intent_texture.width / 2, self._rect.height / 2)
      color = rl.Color(255, 255, 255, int(255 * self._turn_intent_alpha_filter.x))
      rl.draw_texture_pro(turn_intent_texture, src_rect, dest_rect, origin, self._turn_intent_rotation_filter.x, color)

  def _update_state(self) -> None:
    sm = ui_state.sm

    left = any(e.name == EventName.preLaneChangeLeft for e in sm['onroadEvents'])
    right = any(e.name == EventName.preLaneChangeRight for e in sm['onroadEvents'])
    if left or right:
      # pre lane change
      if not self._pre:
        self._turn_intent_rotation_filter.x = self.FADE_IN_ANGLE if left else -self.FADE_IN_ANGLE

      self._pre = True
      self._turn_intent_direction = -1 if left else 1
      self._turn_intent_alpha_filter.update(1)
      self._turn_intent_rotation_filter.update(0)
    elif any(e.name == EventName.laneChange for e in sm['onroadEvents']):
      # fade out and rotate away
      self._pre = False
      self._turn_intent_alpha_filter.update(0)

      if self._turn_intent_direction == 0:
        # unknown. missed pre frame?
        self._turn_intent_rotation_filter.update(0)
      else:
        self._turn_intent_rotation_filter.update(self._turn_intent_direction * self.FADE_IN_ANGLE)
    else:
      # didn't complete lane change, just hide
      self._pre = False
      self._turn_intent_direction = 0
      self._turn_intent_alpha_filter.update(0)
      self._turn_intent_rotation_filter.update(0)


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._overlay = OverlayLayer(1)
    self._overlay_state = None
    self._traffic_light_info = None
    self._cruise_speed_animation_started = 0.0
    """Initialize the HUD renderer."""
    self._debug_speed_panel = False
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self._set_speed_changed_time: float = 0
    self.speed: float = 0.0
    self.v_ego: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self._engaged: bool = False

    self._can_draw_top_icons = True
    self._show_wheel_critical = False
    self._badges_bottom = 0.0  # lowest y of the eGPU/CAN badges in the last _paint; the calibration badge goes below
    # leftmost x of the right badges (eGPU/Jetson, CAN, calibration); the usage bars stop short of last frame's value
    self._badges_left = self._badges_left_prev = float('inf')
    self._side_labels_until = 0.0  # monotonic s until the side column names show (show_side_labels)

    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_display: rl.Font = gui_app.font(FontWeight.DISPLAY)

    self._turn_intent = TurnIntent()
    # self._torque_bar = TorqueBar() # 아이콘에 토크 적용: 토크바 미사용
    self._torque_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps) # 아이콘에 토크 적용: LowPassFilter

    # 휠 당근 휠로 변경
    self._txt_wheel: rl.Texture = gui_app.texture('icons_mici/carrot_wheel.png', 50, 50) # 당근 휠
    self._txt_wheel_critical: rl.Texture = gui_app.texture('icons_mici/carrot_wheel_critical.png', 50, 50) # 당근 휠 위험
    self._txt_wheel_lane: rl.Texture = gui_app.texture('icons_mici/carrot_wheel_lane.png', 100, 50) # 당근 레인모드
    self._txt_wheel_cap: rl.Texture = gui_app.texture('icons_mici/carrot_wheel_cap.png', 50, 50) # 당근 휠 중앙 당근맨

    self._txt_exclamation_point: rl.Texture = gui_app.texture('icons_mici/exclamation_point.png', 44, 44)

    # Bottom-left speed panel background
    self._txt_speed_bg: rl.Texture = gui_app.texture('images/speed_bg.png', 307, 115)

    self._wheel_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._wheel_y_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._set_speed_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

    self._set_speed_override = SetSpeedOverride()
    self._debug_traffic_light = False

    self._cruise_speed_text_last = ""
    self._cruise_speed_animation_text = ""
    self._cruise_speed_animation_time = -1

  def set_wheel_critical_icon(self, critical: bool):
    """Set the wheel icon to critical or normal state."""
    self._show_wheel_critical = critical

  def set_can_draw_top_icons(self, can_draw_top_icons: bool):
    """Set whether to draw the top part of the HUD."""
    self._can_draw_top_icons = can_draw_top_icons

  def drawing_top_icons(self) -> bool:
    # whether we're drawing any top icons currently
    return bool(self._set_speed_alpha_filter.x > 1e-2)

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    # Expiry/colour changes are evaluated on every UI frame, including reuse.
    self._traffic_light_info = self._get_traffic_light_info()
    self._wheel_alpha_filter.update(255 * 0.95)
    self._wheel_y_filter.update(0)
    sm = ui_state.sm
    if sm.recv_frame["carState"] < ui_state.started_frame:
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = self.v_ego = 0.0
      return

    controls_state = sm['controlsState']
    car_state = sm['carState']

    v_cruise_cluster = car_state.vCruiseCluster
    set_speed = (
      controls_state.deprecated.vCruise if v_cruise_cluster == 0.0 else v_cruise_cluster
    )
    engaged = sm['selfdriveState'].enabled
    if (set_speed != self.set_speed and engaged) or (engaged and not self._engaged):
      self._set_speed_changed_time = rl.get_time()
    self._engaged = engaged
    self.set_speed = set_speed
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    if self._engaged and self.is_cruise_set:
      display_set_speed = self.set_speed * (1.0 if ui_state.is_metric else KM_TO_MILE)
      cruise_text = str(int(round(display_set_speed)))
    else:
      cruise_text = "--"
    self._update_cruise_speed_animation(cruise_text)

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)
    self.v_ego = car_state.vEgo  # GpsSpeedCalib scales vEgo (not the cluster speed)

    # 토크 상태 계산 (휠 아이콘 크기 조절용) from TorqueBar()
    if controls_state.lateralControlState.which() == 'angleState':
      live_parameters = sm['liveParameters']
      car_control = sm['carControl']

      actual_lateral_accel = controls_state.curvature * car_state.vEgo ** 2
      desired_lateral_accel = controls_state.desiredCurvature * car_state.vEgo ** 2
      accel_diff = (desired_lateral_accel - actual_lateral_accel)

      roll_compensation = live_parameters.roll * ACCELERATION_DUE_TO_GRAVITY * np.interp(car_state.vEgo, [5, 15], [0.0, 1.0])
      lateral_acceleration = actual_lateral_accel - roll_compensation
      max_lateral_acceleration = ui_state.CP.maxLateralAccel if ui_state.CP else DEFAULT_MAX_LAT_ACCEL

      if car_control.latActive:
        self._torque_filter.update(float(np.clip((lateral_acceleration + accel_diff) / max_lateral_acceleration, -1.0, 1.0)))
      else:
        self._torque_filter.update(0.0)
    else:
      self._torque_filter.update(float(-sm['carOutput'].actuatorsOutput.torque))

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    state = self._overlay_state
    key = (state.key if state else None, self._traffic_light_info, self._can_draw_top_icons, self._show_wheel_critical)
    self._overlay.draw(rect, self._paint, key, enabled=state is not None and state.enabled,
                       urgent=state is not None and state.urgent)
    self._draw_cruise_speed_animation(rect)
    self._draw_cancel_arrows(rect)
    from openpilot.common.indicator_display import draw as draw_indicator
    badge_width = min(500, rect.width * .62)
    draw_indicator(rect.x + (rect.width-badge_width)/2, rect.y+rect.height*.16,
                   badge_width, self._font_display, 26 if rect.width > 1200 else 19)

  def _draw_cancel_arrows(self, rect):
    # Session preference, independent of actual lamp activity and lane availability.
    sm = ui_state.sm
    if not self._can_draw_top_icons or not (sm.alive['carState'] and sm.valid['carState']):
      return
    cancelled = sm['carState'].autoBlinkerPaused
    color = rl.Color(255, 110, 90, 255) if cancelled else rl.Color(90, 245, 170, 255)
    cx, y = rect.x + 18 + self._txt_wheel.width / 2, rect.y + 9
    for side in (-1, 1):
      tip = rl.Vector2(cx + side * 22, y)
      for width, ink in ((4, rl.Color(0, 0, 0, 180)), (2, color)):
        rl.draw_line_ex(tip, rl.Vector2(cx + side * 4, y), width, ink)
        for dy in (-5, 5):
          rl.draw_line_ex(tip, rl.Vector2(cx + side * 16, y + dy), width, ink)

  def _paint(self, rect: rl.Rectangle) -> None:

    # self._torque_bar.render(rect) # 아이콘에 토크 적용: 토크바 미사용

    # bottom-left panel (speed_bg)
    self._draw_set_speed(rect)

    self._draw_steering_wheel(rect)

    self._badges_bottom = rect.y
    self._badges_left_prev, self._badges_left = self._badges_left, float('inf')  # badges draw after the debug lines
    self._draw_egpu_badge(rect)
    self._draw_speed_calib_badge(rect)


  def _draw_egpu_badge(self, rect: rl.Rectangle) -> None:
    # Keep runtime state visible while the shared USB hub re-enumerates; a
    # transient missing sysfs sample must not hide loading or failure details.
    if not (getattr(ui_state, 'jetlink_badge', None) or getattr(ui_state, 'usbgpu_delivery_badge', None) or
            ui_state.usbgpu_present or ui_state.usbgpu_active or
            ui_state.usbgpu_loading or ui_state.usbgpu_startup_failed):
      self._draw_can_badge(rect, None)  # drawn here: it sits left of the eGPU badge when there is one
      return

    state = usbgpu_badge_state(ui_state.usbgpu_compiled, ui_state.usbgpu_loading,
                               ui_state.usbgpu_active, ui_state.usbgpu_startup_failed,
                               ui_state.usbgpu_compile_pending)
    text = "eGPU REBOOT" if state == "compile_pending" else "eGPU ERROR" if state == "error" else "eGPU"
    if (getattr(ui_state, "usbgpu_delivery_badge", None) and
        not (ui_state.usbgpu_active or ui_state.usbgpu_loading or ui_state.usbgpu_startup_failed)):
      text, state = ui_state.usbgpu_delivery_badge
    if getattr(ui_state, 'jetlink_badge', None) and not ui_state.usbgpu_active:
      text, state = ui_state.jetlink_badge
    if getattr(ui_state, 'usbgpu_recovery_badge', None) and not ui_state.usbgpu_active:
      text, state = ui_state.usbgpu_recovery_badge
    font = gui_app.font(FontWeight.DISPLAY) if not text.isascii() else self._font_semi_bold
    font_size = 22
    text_size = measure_text_cached(font, text, font_size)
    pad_x, pad_y = 10, 5
    badge_w = text_size.x + pad_x * 2
    badge = rl.Rectangle(
      rect.x + rect.width - badge_w - 24,
      rect.y + 12,
      badge_w,
      text_size.y + pad_y * 2,
    )
    color = {
      "active": rl.Color(0, 255, 0, 230),
      "loading": rl.Color(255, 255, 0, 230),
      "error": rl.Color(255, 0, 0, 230),
      "compile_pending": rl.Color(255, 165, 0, 230),
      "not_compiled": rl.Color(255, 165, 0, 230),
      "ready": rl.Color(255, 255, 255, 210),
    }[state]
    rl.draw_rectangle_rounded(badge, 0.35, 8, rl.Color(0, 0, 0, 150))
    rl.draw_rectangle_rounded_lines_ex(badge, 0.35, 8, 2, color)
    rl.draw_text_ex(
      font,
      text,
      rl.Vector2(badge.x + pad_x, badge.y + pad_y),
      font_size,
      0,
      color,
    )
    self._badges_bottom = badge.y + badge.height
    self._badges_left = min(self._badges_left, badge.x)
    self._draw_can_badge(rect, badge)

  def _draw_can_badge(self, rect: rl.Rectangle, egpu) -> None:  # egpu: the drawn eGPU badge or None (pyray Rectangle is a factory, no `| None`)
    # Small yellow "CAN" while the Jetson's USB CAN adapter is connected to this comma (ui_state.can_link)
    if not getattr(ui_state, 'can_link', False):
      return
    font_size, pad_x, pad_y = 18, 8, 4
    text_size = measure_text_cached(self._font_semi_bold, "CAN", font_size)
    width, height = text_size.x + pad_x * 2, text_size.y + pad_y * 2
    # stay inside the right column the side info leaves for the link badge (info_right): under the eGPU badge
    right = rect.x + rect.width - 24
    top = egpu.y + egpu.height + 6 if egpu is not None else rect.y + 12
    badge = rl.Rectangle(right - width, top, width, height)
    yellow = rl.Color(255, 255, 0, 230)
    rl.draw_rectangle_rounded(badge, 0.35, 8, rl.Color(0, 0, 0, 150))
    rl.draw_rectangle_rounded_lines_ex(badge, 0.35, 8, 2, yellow)
    rl.draw_text_ex(self._font_semi_bold, "CAN", rl.Vector2(badge.x + pad_x, badge.y + pad_y), font_size, 0, yellow)
    self._badges_bottom = badge.y + badge.height  # CAN is the lowest badge: alone at the top or under the eGPU badge
    self._badges_left = min(self._badges_left, badge.x)

  def _draw_speed_calib_badge(self, rect: rl.Rectangle) -> None:
    # "속도 보정 중" while GpsSpeedCalib is on and no ratio is learned yet: same badge look/size as the eGPU/Jetson badge,
    # right column, stacked under any badge above it.
    text = calibrating_text(ui_state.gps_speed_calib, ui_state.gps_speed_ratio, ui_state.gps_speed_samples, SPEED_CALIB_MIN_SAMPLES)
    if not (text and ui_state.started):
      return
    font = gui_app.font(FontWeight.DISPLAY)  # Hangul
    font_size, pad_x, pad_y = 22, 10, 5
    text_size = measure_text_cached(font, text, font_size)
    width, height = text_size.x + pad_x * 2, text_size.y + pad_y * 2
    top = self._badges_bottom + 6 if self._badges_bottom > rect.y else rect.y + 12
    badge = rl.Rectangle(rect.x + rect.width - 24 - width, top, width, height)
    yellow = rl.Color(255, 255, 0, 230)  # same as the eGPU "loading" state
    rl.draw_rectangle_rounded(badge, 0.35, 8, rl.Color(0, 0, 0, 150))
    rl.draw_rectangle_rounded_lines_ex(badge, 0.35, 8, 2, yellow)
    rl.draw_text_ex(font, text, rl.Vector2(badge.x + pad_x, badge.y + pad_y), font_size, 0, yellow)
    self._badges_bottom = badge.y + badge.height
    self._badges_left = min(self._badges_left, badge.x)

  def show_side_labels(self) -> bool:
    """Start the OBD_SIDE_LABEL_SEC labels. False when they are already up, so a tap then does its normal job."""
    now = time.monotonic()
    if now < self._side_labels_until:
      return False
    self._side_labels_until = now + OBD_SIDE_LABEL_SEC
    return True

  def draw_obd_tires_side(self, rect: rl.Rectangle) -> None:
    """OBD rows (obd_side_rows: battery group light green, tire group white), one line each in the black 60 px column.

    rect = the whole road view. Outside the HUD's scissor, so AugmentedRoadView calls it after end_scissor_mode. The
    traffic light and confidence ball are drawn after it (top of the column while engaged; a ball sliding down on low
    confidence covers the text). Owner 12-12: value 23 (the old grid's psi size, the smallest they read) with a tiny
    unit on the same line, right-aligned, decimals kept. "40.3" + "psi" is ~72 px, wider than the column (reaches x
    ~462). Display only. For OBD_SIDE_LABEL_SEC after show_side_labels() the English names show left of the rows.
    """
    if not (ui_state.started and ui_state.obd_ble_dongle):
      return
    sm = ui_state.sm
    obd = sm['obdData']
    ev = obd.profile == "ev" and sm.alive['obdData']
    rows = obd_side_rows(obd.tires, obd.tiresMonoTime, time.monotonic_ns(), obd.battTempMax if ev else math.nan,
                         obd.packVoltage if ev else math.nan, obd.packPower if ev else math.nan,
                         obd.availDischargePower if ev else math.nan, obd.availChargePower if ev else math.nan)
    if not rows:
      return
    red = rl.Color(255, 70, 70, 255)
    tire_colors = {"psi": rl.WHITE, "low": red, "tire_temp": rl.WHITE}
    # 30 px rows from y 72: the top row's digits start under the confidence ball's black ring (y ~59), six rows end at
    # y ~235. The compact DM preview's rect is x 382-466 but its eyes/label end at x ~456: the widest rows ("40.3psi",
    # "-120kW") start at x ~462, so they never touch them.
    first, pitch = rect.y + 72, 30
    font, right = self._font_display, rect.x + rect.width - 2
    lefts = []
    for i, (value, unit, _, kind, rgb) in enumerate(rows):
      side = kind == "limit"  # the BMS limit: smaller and translucent, a side value under the power row
      size = 16 if side else 23
      color = rl.Color(*rgb, 140 if side else 255) if rgb is not None else tire_colors[kind]
      value_size, unit_size = measure_text_cached(font, value, size), measure_text_cached(font, unit, 8)
      top = first + pitch * i - value_size.y / 2
      baseline = top + value_size.y * 0.88  # KaiGenGothicKR ascent / (ascent + descent): units sit on the digits' baseline
      value_right = right - unit_size.x - 1
      lefts.append(value_right - value_size.x)
      draw_text_ui_style(value, value_right, top, size, color, font=font, border_width=1.0, shadow_offset=2.0,
                         align="right_top", y_offset=0.0)
      draw_text_ui_style(unit, right, baseline - unit_size.y * 0.88, 8,
                         red if kind == "low" else rl.Color(170, 170, 170, 140 if side else 235), font=font, border_width=0.0,
                         shadow_offset=1.0, align="right_top", y_offset=0.0)
    if time.monotonic() < self._side_labels_until:
      label_right = min(lefts) - 8
      label_w = max(measure_text_cached(font, label, 23).x for _, _, label, _, _ in rows)
      rl.draw_rectangle_rounded(rl.Rectangle(label_right - label_w - 8, first - 17, label_w + 14, pitch * (len(rows) - 1) + 34),
                                0.15, 8, rl.Color(0, 0, 0, 170))
      for i, (_, _, label, kind, rgb) in enumerate(rows):
        draw_text_ui_style(label, label_right, first + pitch * i, 23, rl.Color(*rgb, 255) if rgb is not None else tire_colors[kind],
                           font=font, border_width=1.0, shadow_offset=2.0, align="right_center", y_offset=0.0)

  def show_side_labels(self) -> bool:
    """Start the OBD_SIDE_LABEL_SEC labels. False when they are already up, so a tap then does its normal job."""
    now = time.monotonic()
    if now < self._side_labels_until:
      return False
    self._side_labels_until = now + OBD_SIDE_LABEL_SEC
    return True

  def draw_obd_tires_side(self, rect: rl.Rectangle) -> None:
    """OBD rows (obd_side_rows: battery group light green, tire group white), one line each in the black 60 px column.

    rect = the whole road view. Outside the HUD's scissor, so AugmentedRoadView calls it after end_scissor_mode. The
    traffic light and confidence ball are drawn after it (top of the column while engaged; a ball sliding down on low
    confidence covers the text). Owner 12-12: value 23 (the old grid's psi size, the smallest they read) with a tiny
    unit on the same line, right-aligned, decimals kept. "40.3" + "psi" is ~72 px, wider than the column (reaches x
    ~462). Display only. For OBD_SIDE_LABEL_SEC after show_side_labels() the English names show left of the rows.
    """
    if not (ui_state.started and ui_state.obd_ble_dongle):
      return
    sm = ui_state.sm
    obd = sm['obdData']
    ev = obd.profile == "ev" and sm.alive['obdData']
    rows = obd_side_rows(obd.tires, obd.tiresMonoTime, time.monotonic_ns(), obd.battTempMax if ev else math.nan,
                         obd.packVoltage if ev else math.nan, obd.packPower if ev else math.nan,
                         obd.availDischargePower if ev else math.nan, obd.availChargePower if ev else math.nan)
    if not rows:
      return
    red = rl.Color(255, 70, 70, 255)
    tire_colors = {"psi": rl.WHITE, "low": red, "tire_temp": rl.WHITE}
    # 30 px rows from y 72: the top row's digits start under the confidence ball's black ring (y ~59), six rows end at
    # y ~235. The compact DM preview's rect is x 382-466 but its eyes/label end at x ~456: the widest rows ("40.3psi",
    # "-120kW") start at x ~462, so they never touch them.
    first, pitch = rect.y + 72, 30
    font, right = self._font_display, rect.x + rect.width - 2
    lefts = []
    for i, (value, unit, _, kind, rgb) in enumerate(rows):
      side = kind == "limit"  # the BMS limit: smaller and translucent, a side value under the power row
      size = 16 if side else 23
      color = rl.Color(*rgb, 140 if side else 255) if rgb is not None else tire_colors[kind]
      value_size, unit_size = measure_text_cached(font, value, size), measure_text_cached(font, unit, 8)
      top = first + pitch * i - value_size.y / 2
      baseline = top + value_size.y * 0.88  # KaiGenGothicKR ascent / (ascent + descent): units sit on the digits' baseline
      value_right = right - unit_size.x - 1
      lefts.append(value_right - value_size.x)
      draw_text_ui_style(value, value_right, top, size, color, font=font, border_width=1.0, shadow_offset=2.0,
                         align="right_top", y_offset=0.0)
      draw_text_ui_style(unit, right, baseline - unit_size.y * 0.88, 8,
                         red if kind == "low" else rl.Color(170, 170, 170, 140 if side else 235), font=font, border_width=0.0,
                         shadow_offset=1.0, align="right_top", y_offset=0.0)
    if time.monotonic() < self._side_labels_until:
      label_right = min(lefts) - 8
      label_w = max(measure_text_cached(font, label, 23).x for _, _, label, _, _ in rows)
      rl.draw_rectangle_rounded(rl.Rectangle(label_right - label_w - 8, first - 17, label_w + 14, pitch * (len(rows) - 1) + 34),
                                0.15, 8, rl.Color(0, 0, 0, 170))
      for i, (_, _, label, kind, rgb) in enumerate(rows):
        draw_text_ui_style(label, label_right, first + pitch * i, 23, rl.Color(*rgb, 255) if rgb is not None else tire_colors[kind],
                           font=font, border_width=1.0, shadow_offset=2.0, align="right_center", y_offset=0.0)

  def _update_cruise_speed_animation(self, cruise_text: str) -> None:
    if self._cruise_speed_text_last == cruise_text:
      return

    self._cruise_speed_text_last = cruise_text
    if cruise_text == "--":
      return

    self._cruise_speed_animation_text = cruise_text
    self._cruise_speed_animation_time = CRUISE_SPEED_ANIMATION_START
    self._cruise_speed_animation_started = time.monotonic()

  def _draw_cruise_speed_animation(self, rect: rl.Rectangle) -> None:
    if self._cruise_speed_animation_time <= 0 or not self._cruise_speed_animation_text:
      return

    elapsed = time.monotonic() - self._cruise_speed_animation_started
    self._cruise_speed_animation_time = max(0.0, CRUISE_SPEED_ANIMATION_START - CRUISE_SPEED_ANIMATION_STEP * (1.0 + elapsed * 20.0))
    if elapsed >= 0.5:
      return
    animation_time = self._cruise_speed_animation_time
    interpolation_time = min(animation_time, CRUISE_SPEED_ANIMATION_MAX)

    panel_x = rect.x + 10.0
    panel_y = rect.y + rect.height - self._txt_speed_bg.height - 10.0
    start_x = rect.x + rect.width * 0.5
    start_y = rect.y + rect.height * 0.45
    target_x = panel_x + self._txt_speed_bg.width * 0.76
    target_y = panel_y + self._txt_speed_bg.height * 0.33

    x = int((start_x * interpolation_time + target_x * (CRUISE_SPEED_ANIMATION_MAX - interpolation_time)) /
            CRUISE_SPEED_ANIMATION_MAX)
    y = int((start_y * interpolation_time + target_y * (CRUISE_SPEED_ANIMATION_MAX - interpolation_time)) /
            CRUISE_SPEED_ANIMATION_MAX)
    font_size = int((CRUISE_SPEED_ANIMATION_START_SIZE * interpolation_time +
                     CRUISE_SPEED_ANIMATION_TARGET_SIZE * (CRUISE_SPEED_ANIMATION_MAX - interpolation_time)) /
                    CRUISE_SPEED_ANIMATION_MAX)

    if animation_time >= CRUISE_SPEED_ANIMATION_MAX:
      border_width = 3.0
      shadow_offset = 3.0
    else:
      border_width = 1.0
      shadow_offset = 0.0

    draw_text_ui_style(
      self._cruise_speed_animation_text,
      x,
      y,
      font_size,
      rl.Color(0, 255, 0, 230),
      font=self._font_display,
      border_width=border_width,
      shadow_offset=shadow_offset,
      align="center",
      y_offset=0.0,
    )

  def _draw_steering_wheel(self, rect: rl.Rectangle) -> None:
    wheel_txt = self._txt_wheel_critical if self._show_wheel_critical else self._txt_wheel

    # Always visible (no hide). We keep filters but drive them to stable values.

    # pos (TOP-left)
    margin_x = 18
    margin_y = 18
    pos_x = int(rect.x + margin_x + wheel_txt.width / 2)
    pos_y = int(rect.y + margin_y + wheel_txt.height / 2 + self._wheel_y_filter.x)

    self._draw_steering_wheel_icon(wheel_txt, pos_x, pos_y)
    # Reserve the right status column (128px link badge plus an 8px gap).
    self._draw_wheel_side_info(wheel_txt, pos_x, pos_y, info_right=rect.x + rect.width - 24 - 128 - 8)


  def _draw_steering_wheel_icon(self, wheel_txt, pos_x: int, pos_y: int) -> None:
    rotation = -ui_state.sm['carState'].steeringAngleDeg

    torque_val = abs(self._torque_filter.x)
    # 토크가 0.5 넘어가면 휠 아이콘을 서서히 1.5배까지 키우기
    scale = float(np.interp(torque_val, [0.5, 1.0], [1.0, 1.5]))
    scaled_width = wheel_txt.width * scale
    scaled_height = wheel_txt.height * scale

    turn_intent_margin = 25 * scale
    self._turn_intent.render(rl.Rectangle(
      pos_x - scaled_width / 2 - turn_intent_margin,
      pos_y - scaled_height / 2 - turn_intent_margin,
      scaled_width + turn_intent_margin * 2,
      scaled_height + turn_intent_margin * 2,
    ))

    src_rect = rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height)
    dest_rect = rl.Rectangle(pos_x, pos_y, scaled_width, scaled_height)
    origin = (scaled_width / 2, scaled_height / 2)

    if ui_state.lat_active:
      # 토크 정도에 따라 녹색 -> 주황색 블렌딩
      green_color = rl.Color(0, 255, 0, int(self._wheel_alpha_filter.x))
      orange_color = rl.Color(255, 115, 0, int(self._wheel_alpha_filter.x))
      blend_factor = float(np.clip((torque_val - 0.75) * 4.0, 0.0, 1.0))
      wheel_color = blend_colors(green_color, orange_color, blend_factor)
    else:
      wheel_color = rl.Color(230, 230, 230, int(self._wheel_alpha_filter.x))

    rl.draw_texture_pro(wheel_txt, src_rect, dest_rect, origin, rotation, wheel_color)
    # 당근맨은 틴팅 없이 덧대서 그리기
    rl.draw_texture_pro(self._txt_wheel_cap, src_rect, dest_rect, origin, rotation, rl.WHITE)

    if self._show_wheel_critical:
      EXCLAMATION_POINT_SPACING = 10
      exclamation_pos_x = pos_x - self._txt_exclamation_point.width / 2 + wheel_txt.width / 2 + EXCLAMATION_POINT_SPACING
      exclamation_pos_y = pos_y - self._txt_exclamation_point.height / 2
      rl.draw_texture_ex(self._txt_exclamation_point, rl.Vector2(exclamation_pos_x, exclamation_pos_y), 0.0, 1.0, rl.WHITE)
    # 속도패널 디버깅 모드거나 레인모드일 때 차선 이미지 추가
    elif self._debug_speed_panel or bool(ui_state.sm['controlsState'].activeLaneLine):
      LANE_TOP_OFFSET = 3
      lane_pos_x = pos_x - self._txt_wheel_lane.width / 2
      lane_pos_y = pos_y - self._txt_wheel_lane.height / 2 - LANE_TOP_OFFSET
      rl.draw_texture_ex(self._txt_wheel_lane, rl.Vector2(lane_pos_x, lane_pos_y), 0.0, 1.0, wheel_color)


  def _get_cpu_temp_text(self) -> str:
    try:
      ds = ui_state.sm['deviceState']
      cpu_temps = getattr(ds, 'cpuTempC', None)

      if cpu_temps is not None and len(cpu_temps) > 0:
        valid_temps = [float(t) for t in cpu_temps]
        if len(valid_temps) > 0:
          cpu_temp = sum(valid_temps) / float(len(valid_temps))
          return f"CPU: {cpu_temp:.0f}"
    except Exception:
      pass

    return "CPU: --"


  def _draw_wheel_side_info(self, wheel_txt, pos_x: int, pos_y: int, info_right=None) -> None:
    now = datetime.now()

    try:
      show_date_time = int(ui_state.show_date_time)
    except Exception:
      show_date_time = 1

    try:
      show_debug_ui = int(ui_state.show_debug_ui)
    except Exception:
      show_debug_ui = 0

    time_font = int(wheel_txt.height * 1.1)
    small_dt_font = max(18, int(time_font * 0.62))   # date+time 2줄용
    side_font = max(18, int(time_font * 0.33))

    time_x = pos_x + wheel_txt.width / 2 + 15

    # --------------------------------------------------------------------------
    # Date / Time
    # show_date_time: 0=hide, 1=date+time, 2=time only, 3=date only
    # --------------------------------------------------------------------------
    time_block_right = time_x

    if show_date_time != 0:
      weekdays_ko = ["일", "월", "화", "수", "목", "금", "토"]
      # Python weekday(): 월=0 ... 일=6 이라서 C tm_wday 스타일로 변환
      weekday = weekdays_ko[(now.weekday() + 1) % 7]

      time_text = now.strftime("%H:%M")
      date_text = now.strftime(f"%m-%d({weekday})")

      if show_date_time == 1:
        # 시간 + 날짜: 시간은 조금 크게, 날짜는 조금 작게
        time_font = int(wheel_txt.height * 1.05)
        date_font = max(18, int(time_font * 0.58))

        time_size = measure_text_cached(self._font_display, time_text, time_font)
        date_size = measure_text_cached(self._font_display, date_text, date_font)

        line_gap = max(2, int(time_font * 0.02))
        total_h = time_size.y + line_gap + date_size.y
        base_y = pos_y - total_h / 2

        block_w = max(time_size.x, date_size.x)

        draw_time_x = time_x + (block_w - time_size.x) / 2
        date_x = time_x + (block_w - date_size.x) / 2

        time_y = base_y
        date_y = time_y + time_size.y + line_gap

        draw_text_ui_style(
          time_text, draw_time_x, time_y, time_font,
          rl.Color(255, 255, 255, 235),
          font=self._font_display,
          border_width=1.0,
          shadow_offset=3.0,
          align="left_top",
          y_offset=0.0,
        )

        draw_text_ui_style(
          date_text, date_x, date_y, date_font,
          rl.Color(255, 255, 255, 220),
          font=self._font_display,
          border_width=1.0,
          shadow_offset=3.0,
          align="left_top",
          y_offset=0.0,
        )

        time_block_right = time_x + block_w

      elif show_date_time == 2:
        # 시간만: 크게
        text_font = int(wheel_txt.height * 1.1)
        time_size = measure_text_cached(self._font_display, time_text, text_font)
        time_y = pos_y - time_size.y / 2

        draw_text_ui_style(
          time_text, time_x, time_y, text_font,
          rl.Color(255, 255, 255, 235),
          font=self._font_display,
          border_width=1.0,
          shadow_offset=3.0,
          align="left_top",
          y_offset=0.0,
        )

        time_block_right = time_x + time_size.x

      elif show_date_time == 3:
        # 날짜만: 년도 없이 요일 포함
        text_font = int(wheel_txt.height * 0.72)
        date_size = measure_text_cached(self._font_display, date_text, text_font)
        date_y = pos_y - date_size.y / 2

        draw_text_ui_style(
          date_text, time_x, date_y, text_font,
          rl.Color(255, 255, 255, 220),
          font=self._font_display,
          border_width=1.0,
          shadow_offset=3.0,
          align="left_top",
          y_offset=0.0,
        )

        time_block_right = time_x + date_size.x


    # --------------------------------------------------------------------------
    # Traffic Light (always higher priority than debug UI)
    # --------------------------------------------------------------------------
    traffic_x = int(time_block_right + 12)
    traffic_y = int(pos_y)

    if self._draw_traffic_light_info(traffic_x, traffic_y):
      return

    # --------------------------------------------------------------------------
    # Debug UI
    # --------------------------------------------------------------------------
    if show_debug_ui == 0:
      return

    info_x = time_block_right + 12

    cpu_text = self._get_cpu_temp_text()

    try:
      steer_ratio = float(ui_state.sm['liveParameters'].steerRatio)
      sr_text = f"SR: {steer_ratio:.1f}"
    except Exception:
      sr_text = "SR: --.-"

    try:
      road_name = ui_state.sm['carrotMan'].szPosRoadName
      if not road_name:
        road_name = ""
    except Exception:
      road_name = ""

    if info_right is not None:
      available = info_right - info_x
      if available < 30:
        return
      while side_font > 12 and max(measure_text_cached(self._font_display, text, side_font).x for text in (cpu_text, sr_text)) > available:
        side_font -= 1

      def fit(text):
        if measure_text_cached(self._font_display, text, side_font).x <= available:
          return text
        while text and measure_text_cached(self._font_display, text + '…', side_font).x > available:
          text = text[:-1]
        return text + '…' if text else ''

      cpu_text, sr_text, road_name = (fit(text) for text in (cpu_text, sr_text, road_name))

    cpu_size = measure_text_cached(self._font_display, cpu_text, side_font)
    sr_size = measure_text_cached(self._font_display, sr_text, side_font)
    road_size = measure_text_cached(self._font_display, road_name, side_font) if road_name else rl.Vector2(0, 0)

    line_gap = max(4, int(side_font * 0.15))

    total_h = cpu_size.y + line_gap + sr_size.y
    if road_name:
      total_h += line_gap + road_size.y

    base_y = pos_y - total_h / 2

    cpu_y = base_y
    sr_y = cpu_y + cpu_size.y + line_gap
    road_y = sr_y + sr_size.y + line_gap

    draw_text_ui_style(cpu_text, info_x, cpu_y, side_font, rl.Color(255, 255, 255, 210), font=self._font_display, border_width=1.0, shadow_offset=8.0, align="left_top", y_offset=0.0)

    draw_text_ui_style(sr_text, info_x, sr_y, side_font, rl.Color(255, 255, 255, 210), font=self._font_display, border_width=1.0, shadow_offset=8.0, align="left_top", y_offset=0.0)

    # owner 12-12: CPU cores + GPU as bars as tall as the CPU/SR lines, filling the space from 3 px after the text to
    # 3 px before the right badges (last frame's left edge) or info_right
    right_limit = min(info_right if info_right is not None else float('inf'), self._badges_left_prev) - 3
    self._draw_usage_bars(info_x + max(cpu_size.x, sr_size.x) + 3, cpu_y, sr_y + sr_size.y - cpu_y, right_limit)

    if road_name:
      draw_text_ui_style(road_name, info_x, road_y, side_font, rl.Color(255, 255, 255, 210), font=self._font_display, border_width=1.0, shadow_offset=8.0, align="left_top", y_offset=0.0)


  def _draw_usage_bars(self, x: float, top: float, height: float, right_limit: float) -> None:
    """Translucent box: one bar per CPU core (deviceState.cpuUsagePercent), a thin line, then the GPU bar
    (gpuUsagePercent). Fill height = usage; amber >= 85 %, red >= 95 %. Skipped when it would not fit."""
    ds = ui_state.sm['deviceState']
    cpus = [max(0, min(100, int(u))) for u in ds.cpuUsagePercent]
    layout = usage_bar_layout(x, right_limit, len(cpus)) if cpus else None
    if layout is None or height < 12:
      return
    xs, bar_w, sep_x, width = layout
    rl.draw_rectangle_rounded(rl.Rectangle(x, top, width, height), 0.2, 6, rl.Color(0, 0, 0, 110))
    colors = (rl.Color(255, 255, 255, 150), rl.Color(250, 199, 117, 190), rl.Color(255, 80, 80, 190))
    bar_top, bar_h = top + 4, height - 8
    for bx, pct in zip(xs, cpus + [max(0, min(100, int(ds.gpuUsagePercent)))]):
      rl.draw_rectangle_lines_ex(rl.Rectangle(bx, bar_top, bar_w, bar_h), 1, rl.Color(255, 255, 255, 70))
      fill = (bar_h - 2) * pct / 100
      if fill > 0:
        rl.draw_rectangle_rec(rl.Rectangle(bx + 1, bar_top + bar_h - 1 - fill, bar_w - 2, fill), colors[usage_level(pct)])
    rl.draw_line_ex(rl.Vector2(sep_x, bar_top), rl.Vector2(sep_x, bar_top + bar_h), 1, rl.Color(255, 255, 255, 110))

  def _get_gear_text(self) -> str:
    sm = ui_state.sm

    try:
      car_state = sm["carState"]
      gear = car_state.gearShifter
    except Exception:
      return "R"

    # cereal enum → 문자열 변환
    try:
      gear_name = str(gear).split('.')[-1]
    except Exception:
      gear_name = str(gear)

    # DRIVE 처리
    if "DRIVE" in gear_name.upper():
      try:
        step = int(car_state.gearStep)
        if step > 0:
          return str(step)
        else:
          return "D"
      except Exception:
        return "D"

    if "PARK" in gear_name.upper():
      return "P"

    if "REVERSE" in gear_name.upper():
      return "R"

    if "NEUTRAL" in gear_name.upper():
      return "N"

    if "SPORT" in gear_name.upper():
      return "S"

    if "LOW" in gear_name.upper():
      return "L"

    if "BRAKE" in gear_name.upper():
      return "B"

    if "ECO" in gear_name.upper():
      return "E"

    if "UNKNOWN" in gear_name.upper():
      return "U"

    return "M"

  def _get_cruise_gap(self) -> int:
    try:
      personality = Params().get_int("LongitudinalPersonality")
      gap = int(personality) + 1
    except Exception:
      gap = 8

    return gap

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """
    Bottom-left speed panel (like your 3rd image)
    - Background: images/speed_bg.png
    - Overlays: current speed, set speed, traffic light, cruise gap (1~4), gear (D/P/R/N)
    """
    ov = self._set_speed_override.compute(ui_state.sm, float(self.set_speed))

    # ----- panel placement (bottom-left) -----
    bg = self._txt_speed_bg
    panel_w = bg.width
    panel_h = bg.height

    margin_x = 10
    margin_y = 10
    panel_x = int(rect.x + margin_x)
    panel_y = int(rect.y + rect.height - panel_h - margin_y)

    # draw background
    rl.draw_texture(bg, panel_x, panel_y, rl.WHITE)

    # ----- current speed (big, left) -----
    if self._debug_speed_panel:
      cur_speed_int = 123
    else:
      cur_speed_int = int(round(self.speed))

    cur_text = str(cur_speed_int)

    true_text = true_speed_text(self.v_ego, ui_state.gps_speed_ratio, ui_state.is_metric, self.speed)
    true_font = 36  # owner 12-12: bigger again; 4 px higher (below) it ends at y ~232 of 240, 40 would touch the "100"

    cur_font = 80
    cur_size = measure_text_cached(self._font_display, cur_text, cur_font)
    cur_x = panel_x + 18

    cur_y = int(panel_y + panel_h * 0.48 - cur_size.y * 0.5) - 2
    true_y = cur_y - 8  # owner 12-12: true speed 8 px up, off the background's curled wave line
    lift = 16 if true_text else 0  # big number + drive mode: ~10 px clear of the true speed (was ~2 px)
    cur_y -= lift
    if true_text:
      # "100" over "(95)" (owner 12-09): same top (clear of the drive-mode label above), smaller number so the
      # true speed fits under it inside the panel instead of on the bottom wave / navi label row.
      cur_font = 72  # small text under it needs less room than before
      cur_size = measure_text_cached(self._font_display, cur_text, cur_font)

    draw_text_ui_style(cur_text, cur_x, cur_y, cur_font, rl.WHITE, font=self._font_display, border_width=2.0, shadow_offset=3.0, align="left_top", y_offset=0.0)

    if true_text:
      true_size = measure_text_cached(self._font_display, true_text, true_font)
      true_x = max(panel_x + 4, int(cur_x + (cur_size.x - true_size.x) * 0.5))  # centred under the big number
      draw_text_ui_style(true_text, true_x, int(true_y + cur_size.y - 14), true_font, rl.Color(210, 210, 210, 235),
                         font=self._font_display, border_width=1.0, shadow_offset=2.0, align="left_top", y_offset=0.0)

    mode_text, mode_color = self._get_driving_mode_text_and_color()
    if self._debug_speed_panel:
      mode_text = "safe"
      mode_color = rl.Color(0, 255, 0, 230)

    if mode_text:
      mode_font = 21 if len(mode_text) > 4 else 25
      mode_size = measure_text_cached(self._font_display, mode_text, mode_font)

      mode_x = panel_x + 5
      mode_y = int(panel_y + panel_h * 0.05 - mode_size.y * 0.5 - 15) - lift  # still ~7 px under the wheel icon

      draw_text_ui_style(mode_text, mode_x, mode_y, mode_font, mode_color, font=self._font_display, border_width=1.0, shadow_offset=3.0, align="left_top", y_offset=0.0)

    # ----- set speed (center, smaller) -----
    show_set = self._engaged and self.is_cruise_set
    if True: #show_set or self._debug_speed_panel:
      if show_set:
        set_speed = self.set_speed
        if not ui_state.is_metric:
          set_speed *= KM_TO_MILE
        set_text = str(int(round(set_speed)))
      else:
        set_text = "--"

      set_color = rl.Color(0, 255, 0, 230)

      if self._debug_speed_panel:
        set_text = str(123)

      set_font = 40
      set_size = measure_text_cached(self._font_display, set_text, set_font)
      set_x = int(panel_x + panel_w * 0.76 - set_size.x * 0.5)
      set_y = int(panel_y + panel_h * 0.33 - set_size.y * 0.5)
      draw_text_ui_style(set_text, set_x, set_y, set_font, set_color, font=self._font_display, border_width=1.0, shadow_offset=3.0, align="left_top", y_offset=0.0)
      # Curve-family values (vNAVI curve/ramp, vision vturn) always occupy the right-hand curve slot so the number does
      # not hop between the override slot and the preview slot as the deciding source changes.
      ov_is_curve = ov.active and ov.label in ("curve", "ramp", "vturn")
      set_text = set_label_text = ""
      set_color = rl.Color(0, 255, 0, 230)
      if ov.active:
        set_speed = ov.speed_kph
        if not ui_state.is_metric:
          set_speed *= KM_TO_MILE
        set_text = str(int(round(set_speed)))
        set_label_text = ov.label

        if ov.speed_color_mode == 1:      # eco
          set_color = rl.Color(0, 255, 0, 230)
        elif ov.speed_color_mode == 2:    # apply
          set_color = rl.Color(255, 165, 0, 230)
        elif ov.speed_color_mode == 3:    # vehicle navigation CAN
          set_color = rl.Color(199, 125, 255, 230)
        elif ov.speed_color_mode == 4:    # external navigation
          set_color = rl.Color(244, 172, 54, 230)
        else:
          set_color = rl.Color(0, 255, 0, 230)   # your sample is green

        if self._debug_speed_panel:
          set_text = str(111)
          set_color = rl.Color(255, 165, 0, 230)
          set_label_text = "vturn"

      if ov.active and not ov_is_curve:
        set_font = 40
        set_size = measure_text_cached(self._font_display, set_text, set_font)
        set_x = int(panel_x + panel_w * 0.90 - set_size.x * 0.5 + 50)
        set_y = int(panel_y + panel_h * 0.25 - set_size.y * 0.5)
        draw_text_ui_style(set_text, set_x, set_y, set_font, set_color, font=self._font_display, border_width=1.0, shadow_offset=3.0, align="left_top", y_offset=0.0)
        set_font = 30
        set_size = measure_text_cached(self._font_display, set_label_text, set_font)
        set_x = int(panel_x + panel_w * 0.90 - set_size.x * 0.5 + 50)
        set_y = int(panel_y + panel_h * 0.10 - set_size.y * 0.5 - 20)
        draw_text_ui_style(set_label_text, set_x, set_y, set_font, set_color, font=self._font_display, border_width=1.0, shadow_offset=3.0, align="left_top", y_offset=0.0)

      try:
        cm = ui_state.sm["carrotMan"]
        curve_speed = float(getattr(cm, "vehicleNaviCurveCurrentSpeed", 0.0))
        curve_is_ramp = bool(getattr(cm, "vehicleNaviCurveIsRamp", False))
        junction_badge = format_vehicle_navi_junction(
          int(getattr(cm, "vehicleNaviJunctionType", 0) or 0),
          int(getattr(cm, "vehicleNaviJunctionSide", 0) or 0),
          float(getattr(cm, "vehicleNaviJunctionDistance", 0) or 0),
        )
      except Exception:
        curve_speed = 0.0
        curve_is_ramp = False
        junction_badge = ""

      navi_lavender = rl.Color(199, 125, 255, 230)
      curve_slot = None
      if ov_is_curve:
        curve_slot = (set_text, set_label_text, set_color)
      elif 0.0 < curve_speed < 250.0:
        disp_curve = curve_speed if ui_state.is_metric else curve_speed * KM_TO_MILE
        curve_slot = (str(int(round(disp_curve))), "ramp" if curve_is_ramp else "curve", navi_lavender)
      if curve_slot is not None:
        curve_text, curve_label, curve_color = curve_slot
        c_font = 34
        c_size = measure_text_cached(self._font_display, curve_text, c_font)
        cx = int(panel_x + panel_w * 0.90 - c_size.x * 0.5 + 125)
        cy = int(panel_y + panel_h * 0.25 - c_size.y * 0.5)
        draw_text_ui_style(curve_text, cx, cy, c_font, curve_color, font=self._font_display, border_width=1.0, shadow_offset=3.0, align="left_top", y_offset=0.0)
        cl_font = 24
        cl_size = measure_text_cached(self._font_display, curve_label, cl_font)
        clx = int(panel_x + panel_w * 0.90 - cl_size.x * 0.5 + 125)
        cly = int(panel_y + panel_h * 0.10 - cl_size.y * 0.5 - 20)
        draw_text_ui_style(curve_label, clx, cly, cl_font, curve_color, font=self._font_display, border_width=1.0, shadow_offset=3.0, align="left_top", y_offset=0.0)

      if junction_badge:
        j_font = 22
        j_size = measure_text_cached(self._font_display, junction_badge, j_font)
        jx = int(panel_x + panel_w * 0.90 - j_size.x * 0.5 + 50)
        jy = int(panel_y - 38)
        draw_text_ui_style(junction_badge, jx, jy, j_font, navi_lavender, font=self._font_display, border_width=1.0, shadow_offset=3.0, align="left_top", y_offset=0.0)

    # ----- cruise gap (small circle + number, bottom-mid-right) -----
    gap = self._get_cruise_gap()
    gap_center_x = int(panel_x + panel_w * 0.90)
    gap_center_y = int(panel_y + panel_h * 0.82)
    #rl.draw_circle_lines(gap_center_x, gap_center_y, 16, rl.WHITE)

    gap_text = str(gap)
    gap_font = 28
    gap_size = measure_text_cached(self._font_semi_bold, gap_text, gap_font)
    draw_text_ui_style(gap_text, gap_center_x, gap_center_y, gap_font, rl.WHITE, font=self._font_display, border_width=1.0, shadow_offset=3.0, align="center", y_offset=0.0)

    # Navigation availability is independent of speed-control state. Vehicle
    # CAN candidates also change activeCarrot, so it cannot identify an
    # external navigation connection.
    sm = ui_state.sm
    carrot_man = sm['carrotMan']
    vehicle_navi_available = bool(getattr(carrot_man, "vehicleNaviAvailable", False))
    try:
      carrot_navi_connected = bool(
        sm.alive['carrotNavi']
        and sm.valid['carrotNavi']
        and getattr(sm['carrotNavi'], "connected", False)
      )
    except Exception:
      carrot_navi_connected = False
    external_navi_connected = external_navigation_connected(
      getattr(carrot_man, "remote", ""), carrot_navi_connected,
    )
    navi_status = navigation_status_presentation(vehicle_navi_available, external_navi_connected)
    if navi_status is not None:
      navi_label, navi_color_mode = navi_status
      x = int(panel_x + panel_w * 0.60 - 26)
      y = int(panel_y + panel_h * 0.82)
      navi_color = rl.Color(199, 125, 255, 230) if navi_color_mode == 3 else rl.Color(244, 172, 54, 230)
      draw_text_ui_style(navi_label, x, y, 26, navi_color, font=self._font_display, border_width=1.0, shadow_offset=8.0, align="left_top", y_offset=0.0)


    # ----- gear (right side box with letter) -----
    gear = self._get_gear_text()
    box_w = 44
    box_h = 54
    box_x = int(panel_x + panel_w - box_w - 14 + 70)
    box_y = int(panel_y + panel_h * 0.50)

    # Fill (dark) + border (green)
    rl.draw_rectangle_rounded(rl.Rectangle(box_x, box_y, box_w, box_h), 0.2, 8, rl.Color(0, 0, 0, 120))
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(box_x, box_y, box_w, box_h), 0.2, 8, 3, rl.Color(0, 255, 0, 230))

    gear_font = 44
    gear_size = measure_text_cached(self._font_display, gear, gear_font)
    rl.draw_text_ex(
      self._font_display,
      gear,
      rl.Vector2(box_x + (box_w - gear_size.x) * 0.5, box_y + (box_h - gear_size.y) * 0.5),
      gear_font,
      0,
      rl.WHITE,
    )

    # 기존 레인모드/레인리스 출력 코드 제거
    """
    if self._debug_speed_panel:
      active_lane_line = True
    else:
      active_lane_line = bool(ui_state.sm['controlsState'].activeLaneLine)

    line1 = "lane"
    line2 = "mode" if active_lane_line else "less"

    lane_font = 26  # 원하면 22~30 사이로 조절
    lane_color = rl.Color(255, 255, 255, 220)  # 흰색

    lane_x = box_x + box_w + 80
    lane_y1 = box_y + 2
    lane_y2 = box_y + 2 + lane_font + 2

    # 오른쪽 정렬(gear box 옆에 딱 붙게)
    s1 = measure_text_cached(self._font_semi_bold, line1, lane_font)
    s2 = measure_text_cached(self._font_semi_bold, line2, lane_font)

    draw_text_ui_style(line1, lane_x - s1.x, lane_y1, lane_font, lane_color, font=self._font_display, border_width=1.0, shadow_offset=8.0, align="left_top", y_offset=0.0)
    draw_text_ui_style(line2, lane_x - s2.x, lane_y2, lane_font, lane_color, font=self._font_display, border_width=1.0, shadow_offset=8.0, align="left_top", y_offset=0.0)
    """

  def _get_driving_mode_text_and_color(self) -> tuple[str, rl.Color]:
    sm = ui_state.sm
    carState = sm["carState"]
    if carState.brakeHoldActive:
      return tr("brake hold"), rl.Color(255, 0, 0, 230)
    elif carState.softHoldActive:
      return tr("soft hold"), rl.Color(255, 165, 0, 230)
    section = getattr(carState, 'parallaxAutoState', 0)
    if section == OFF or not (sm.valid['carState'] and sm.alive['carState']):
      return "", rl.BLANK
    if section == READY or section in REQUESTS:
      # A requested section alone does not mean the controller used the prediction.
      if (section in REQUESTS and sm.valid['carControl'] and sm.alive['carControl']
          and sm['carControl'].actuators.parallaxActive):
        return "Carrot", rl.Color(0, 255, 0, 230)
      return "Carrot", rl.Color(180, 180, 180, 230)
    if carState.carrotCruise:
      return "Carrot", rl.Color(0, 255, 0, 230)

    try:
      mode_val = int(ui_state.sm["longitudinalPlan"].myDrivingMode)
    except Exception:
      return "", rl.Color(255, 255, 255, 200)

    if mode_val == 1:   # eco
      return tr("eco"), rl.Color(0, 255, 0, 200)
    if mode_val == 2:   # safe
      return tr("safe"), rl.Color(255, 165, 0, 200)
    if mode_val == 3:   # normal
      return tr("norm"), rl.Color(255, 255, 255, 200)
    if mode_val == 4:   # high
      return tr("high"), rl.Color(255, 0, 0, 200)

    return "", rl.Color(255, 255, 255, 200)


  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)


  def _get_traffic_light_info(self):
    # debug demo
    if self._debug_traffic_light:
      demo_list = [
        {"lamp": "red", "remain": 13, "ts": time.monotonic()},
        {"lamp": "green", "remain": 8, "ts": time.monotonic()},
        {"lamp": "left", "remain": 7, "ts": time.monotonic()},
        {"lamp": "right", "remain": 5, "ts": time.monotonic()},
        {"lamp": "uturn", "remain": 4, "ts": time.monotonic()},
      ]
      idx = int(time.monotonic() // 2) % len(demo_list)
      return demo_list[idx]

    try:
      raw = ui_state.params_memory.get("TrafficLight", encoding="utf-8")
      if not raw:
        return None

      d = json.loads(raw)
      lamp = str(d.get("lamp", "")).strip()
      remain = int(d.get("remain", 0))
      ts = float(d.get("ts", 0.0))

      if lamp not in ("red", "green", "left", "right", "uturn"):
        return None

      if remain <= 0:
        return None

      # 1초마다 들어온다고 했으니, 2.5초 정도 지나면 stale로 보고 숨김
      if ts > 0.0 and (time.monotonic() - ts) > 2.5:
        return None

      return {
        "lamp": lamp,
        "remain": remain,
      }
    except Exception:
      return None

  def _draw_traffic_light_lamp(self, lamp: str, cx: int, cy: int, size: int) -> None:
    if lamp == "red":
      rl.draw_circle(cx, cy, size, rl.Color(255, 70, 70, 245))
      rl.draw_circle_lines(cx, cy, size, rl.Color(255, 255, 255, 220))
      return

    if lamp == "green":
      rl.draw_circle(cx, cy, size, rl.Color(0, 220, 80, 245))
      rl.draw_circle_lines(cx, cy, size, rl.Color(255, 255, 255, 220))
      return

    if lamp == "left":
      txt = "<-"
      color = rl.Color(0, 255, 100, 240)
    elif lamp == "right":
      txt = "->"
      color = rl.Color(0, 255, 100, 240)
    elif lamp == "uturn":
      txt = "U"
      color = rl.Color(255, 220, 80, 240)
    else:
      return

    font_size = int(size * 2.0)
    text_size = measure_text_cached(self._font_display, txt, font_size)
    draw_text_ui_style(txt, cx, cy, font_size, color, font=self._font_display, border_width=1.0, shadow_offset=8.0, align="center", y_offset=0.0)

  def _draw_traffic_light_info(self, pos_x: int, pos_y: int) -> bool:
    info = self._traffic_light_info
    if not info:
      return False

    lamp = info["lamp"]
    remain = str(info["remain"])

    lamp_size = 24
    remain_font = 28
    gap = 5

    remain_size = measure_text_cached(self._font_semi_bold, remain, remain_font)

    lamp_cx = pos_x + lamp_size
    lamp_cy = int(pos_y)

    self._draw_traffic_light_lamp(lamp, lamp_cx, lamp_cy, lamp_size)

    text_x = lamp_cx + lamp_size + gap
    text_y = int(pos_y - remain_size.y / 2)

    draw_text_ui_style(remain, text_x, text_y, remain_font, rl.Color(255, 255, 255, 235), font=self._font_display, border_width=1.0, shadow_offset=8.0, align="left_top", y_offset=0.0)

    return True
