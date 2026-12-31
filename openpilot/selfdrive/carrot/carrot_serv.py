import fcntl
import json
import math
import os
import socket
import struct
import subprocess
import threading
import time
import numpy as np
from datetime import UTC, datetime

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper
from openpilot.common.time_helpers import MAX_DATE, MIN_DATE
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.filter_simple import MyMovingAverage
from openpilot.system.hardware import PC, TICI
from openpilot.system.timezone_helper import apply_timezone
from openpilot.selfdrive.navd.helpers import Coordinate
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.selfdrive.carrot.bump_shake import BumpShake
from openpilot.selfdrive.carrot.gps_sources import GPSSources
from openpilot.selfdrive.carrot.signal_road_policy import ROAD_TIMEOUT, navi_motorway
from openpilot.selfdrive.carrot.carrot_navi_control import CarrotNaviControl, parse_carrot_navi_control
from openpilot.selfdrive.carrot.speed_calib import camera_target_kph
from openpilot.selfdrive.navigation.vehicle_navi_route import read_ramp_status, read_turn_status, turn_side

STOCK_ROUNDABOUT_GUIDANCE = {
  0x43: ("right", {"ko": "회전교차로 출구", "en": "Roundabout exit", "zh": "环岛出口"}),
  0x60: ("", {"ko": "회전교차로 진입", "en": "Enter roundabout", "zh": "进入环岛"}),
  0x69: ("", {"ko": "회전교차로 진입", "en": "Enter roundabout", "zh": "进入环岛"}),
}
ROUNDABOUT_GUIDANCE = {
  **STOCK_ROUNDABOUT_GUIDANCE,
  0x44: ("right", {"ko": "회전교차로 우측 연결로", "en": "Roundabout right bypass", "zh": "环岛右侧连接道"}),
  0x45: ("left", {"ko": "회전교차로 좌측 방향 출구", "en": "Roundabout exit to the left", "zh": "环岛左侧出口"}),
  0x66: ("", {"ko": "회전교차로 통과", "en": "Continue through roundabout", "zh": "通过环岛"}),
}

nav_type_mapping = {
  12: ("turn", "left", 1),
  16: ("turn", "sharp left", 1),
  1000: ("turn", "slight left", 1),
  1001: ("turn", "slight right", 2),
  1002: ("fork", "slight left", 3),
  1003: ("fork", "slight right", 4),
  1006: ("off ramp", "left", 3),
  1007: ("off ramp", "right", 4),
  13: ("turn", "right", 2),
  19: ("turn", "sharp right", 2),
  102: ("off ramp", "slight left", 3),
  105: ("off ramp", "slight left", 3),
  112: ("off ramp", "slight left", 3),
  115: ("off ramp", "slight left", 3),
  101: ("off ramp", "slight right", 4),
  104: ("off ramp", "slight right", 4),
  111: ("off ramp", "slight right", 4),
  114: ("off ramp", "slight right", 4),
  7: ("fork", "left", 3),
  44: ("fork", "left", 3),
  17: ("fork", "left", 3),
  75: ("fork", "left", 3),
  76: ("fork", "left", 3),
  118: ("fork", "left", 3),
  6: ("fork", "right", 4),
  43: ("fork", "right", 4),
  73: ("fork", "right", 4),
  74: ("fork", "right", 4),
  123: ("fork", "right", 4),
  124: ("fork", "right", 4),
  117: ("fork", "right", 4),
  131: ("rotary", "slight right", 5),
  132: ("rotary", "slight right", 5),
  140: ("rotary", "slight left", 5),
  141: ("rotary", "slight left", 5),
  133: ("rotary", "right", 5),
  134: ("rotary", "sharp right", 5),
  135: ("rotary", "sharp right", 5),
  136: ("rotary", "sharp left", 5),
  137: ("rotary", "sharp left", 5),
  138: ("rotary", "sharp left", 5),
  139: ("rotary", "left", 5),
  142: ("rotary", "straight", 5),
  14: ("turn", "uturn", 5),
  201: ("arrive", "straight", 5),
  51: ("notification", "straight", None),
  52: ("notification", "straight", None),
  53: ("notification", "straight", None),
  54: ("notification", "straight", None),
  55: ("notification", "straight", None),
  153: ("", "", 6),  #TG
  154: ("", "", 6),  #TG
  249: ("", "", 6)   #TG
}

import collections

COUNTDOWN_NEW_TARGET_MIN_JUMP_M = 20.0
# Adaptive ATC speed on freeways and their IC/JC ramps (used when no fixed highway ATC speed is set).
# A fork used to take the posted limit as its target, i.e. the ramp's 40 km/h sign: 00000380/0000039c/000003a2
# dropped 68-79 km/h to 40-50 km/h at forks whose road afterwards was nearly straight (max lateral accel
# 0.3-1.2 m/s^2). The fork itself now keeps most of the approach speed; the geometry after it is slowed by the
# curve sources (vNAVI 0x094/0x098 curve and ramp speeds, vision vturn), which use the real radius.
ATC_ADAPTIVE_KEEP_RATIO = 0.8        # keep at least 80% of the approach speed through the maneuver
ATC_ADAPTIVE_MIN_KPH = 50.0          # never target below this on controlled-access roads
# The floor also scales with the main road's posted limit seen before the maneuver, so an expressway fork (100-110)
# is taken faster than a motorway-only road fork (70-90): 110 -> 66, 100 -> 60, 90 -> 54, <=83 -> 50 km/h.
ATC_ADAPTIVE_MAIN_LIMIT_RATIO = 0.6
ATC_APPROACH_LATCH_DIST_M = 400.0    # approach speed is frozen inside this distance (before ATC braking starts)
ATC_SLIGHT_TURN_MIN_KPH = 40.0       # stock/CarPlay 0x47/0x0D slight left & 0x42/0x51/0x2C slight right are not 90 deg corners
ATC_SLIGHT_TURN_DISPLAY_TYPES = (0x47, 0x42, 0x51, 0x2C, 0x0D)
ATC_OFF_RAMP_DISPLAY_TYPES = (0xA4, 0x11, 0x51, 0x93, 0x95)  # stock/CarPlay highway off-ramp exits (never raise back to mainline limit)
ATC_EXIT_TAPER_TBT_MAX_GAP_M = 200.0  # Match the vehicle navigation ramp-arm tolerance.
# A freeway "fork left" whose diverging road stock navi places on the right keeps the route on the mainline:
# 000003c7 2026-12-04 17:42 slowed 105 -> 85 km/h there and the driver had to press the accelerator.
# City turns follow the real junction angle mapsd measures on the Mapbox road graph (stock navi only):
# >= SHARP keeps the configured turn speed, SHARP..MODERATE eases toward MODERATE_KPH, and below SHALLOW the car
# barely slows (KEEP_RATIO of its approach speed). No measurement keeps the configured speed.
ATC_TURN_SHARP_DEG = 70.0
# Ramp curves from the Mapbox road graph (mapsd) for exits where stock navi has no usable curve data
# (route state 3, e.g. CarPlay guidance). Same radius -> speed table as the stock vNAVI curves.
MAP_RAMP_STATUS_MAX_AGE_S = 2.0
MAP_RAMP_READ_INTERVAL_S = 0.2
MAP_RAMP_HOLD_M = 150.0  # keep the last fresh curves through short map gaps (not long enough to brake for a skipped exit)
# Separate existing lead for a confirmed exit taper; not a camera/bump margin.
RAMP_TAPER_LEAD_SEC = 2.0
BUMP_GAS_FLOOR_RESUME_MAX_KPH = 60.0
# Hold an imminent stock speed bump briefly by wheel distance when CAN 0x093 drops out mid-approach
# (e.g. 3c8 s23: 58.1 m -> 0 m -> 39.0 m for 1.04 s). Cleared immediately on gas/brake/turn/cancel.
VEHICLE_BUMP_DROPOUT_HOLD_MAX_DIST = 80.0
VEHICLE_BUMP_DROPOUT_HOLD_SEC = 1.8
VEHICLE_BUMP_DROPOUT_MAX_STEER_DEG = 45.0
MAP_RAMP_PASSED_M = 10.0
CURVE_LOOKUP_BP = (
  0.0, 1.0 / 800.0, 1.0 / 670.0, 1.0 / 560.0, 1.0 / 440.0, 1.0 / 360.0,
  1.0 / 265.0, 1.0 / 190.0, 1.0 / 135.0, 1.0 / 85.0, 1.0 / 55.0, 1.0 / 30.0, 1.0 / 25.0,
)
CURVE_LOOKUP_VALS = (300.0, 150.0, 120.0, 110.0, 100.0, 90.0, 80.0, 70.0, 60.0, 50.0, 40.0, 15.0, 5.0)


def curve_speed_for_radius(radius_m):
  return float(np.interp(1.0 / max(radius_m, 1.0), CURVE_LOOKUP_BP, CURVE_LOOKUP_VALS))
ATC_TURN_MODERATE_DEG = 30.0
ATC_TURN_SHALLOW_DEG = 15.0
ATC_TURN_MODERATE_KPH = 40.0
ATC_TURN_STATUS_MAX_AGE_S = 2.0
ATC_TURN_STATUS_MAX_DIST_ERR_M = 60.0
ATC_TURN_STATUS_READ_INTERVAL_S = 0.2


def atc_city_turn_speed(angle_deg, turn_speed, road_speed, approach_kph):
  """ATC target for a city turn whose junction angle is angle_deg (None = unknown)."""
  if angle_deg is None or angle_deg >= ATC_TURN_SHARP_DEG:
    return turn_speed
  if angle_deg >= ATC_TURN_MODERATE_DEG:
    target = float(np.interp(angle_deg, [ATC_TURN_MODERATE_DEG, ATC_TURN_SHARP_DEG], [ATC_TURN_MODERATE_KPH, turn_speed]))
  else:
    near = max(ATC_TURN_MODERATE_KPH, ATC_ADAPTIVE_KEEP_RATIO * approach_kph)
    target = float(np.interp(angle_deg, [ATC_TURN_SHALLOW_DEG, ATC_TURN_MODERATE_DEG], [near, ATC_TURN_MODERATE_KPH]))
  if road_speed > 0:
    target = min(target, road_speed)
  return max(turn_speed, target)
SCHOOL_ZONE_GAS_OVERRIDE_TIMEOUT_S = 3.0


_NOT_READ = object()


class CarrotServ:
  def __init__(self):
    self.params = Params()
    self.params_memory = Params("/dev/shm/params")

    self.nRoadLimitSpeed = 30
    self.nRoadLimitSpeed_last = 30
    self.nRoadLimitSpeed_counter = 0

    self.active_carrot = 0     ## 1: CarrotMan Active, 2: sdi active , 3: speed decel active, 4: section active, 5: bump active, 6: speed limit active
    self.active_count = 0
    self.active_sdi_count = 0
    self.active_sdi_count_max = 200 # 20 sec

    self.active_kisa_count = 0
    self.external_navigation_active = False

    self.nSdiType = -1
    self.nSdiSpeedLimit = 0
    self.nSdiSection = 0
    self.nSdiDist = 0
    self.nSdiBlockType = -1
    self.nSdiBlockSpeed = 0
    self.nSdiBlockDist = 0

    self.nTBTDist = 0
    self.nTBTTurnType = -1
    self.szTBTMainText = ""
    self.szNearDirName = ""
    self.szFarDirName = ""
    self.nTBTNextRoadWidth = 0

    self.nTBTDistNext = 0
    self.nTBTTurnTypeNext = -1
    self.szTBTMainTextNext = ""

    self.nGoPosDist = 0
    self.nGoPosTime = 0
    self.szPosRoadName = ""
    self.nSdiPlusType = -1
    self.nSdiPlusSpeedLimit = 0
    self.nSdiPlusDist = 0
    self.nSdiPlusBlockType = -1
    self.nSdiPlusBlockSpeed = 0
    self.nSdiPlusBlockDist = 0

    self.goalPosX = 0.0
    self.goalPosY = 0.0
    self.szGoalName = ""
    self.vpPosPointLatNavi = 0.0
    self.vpPosPointLonNavi = 0.0
    self.vpPosPointLat = 0.0
    self.vpPosPointLon = 0.0
    self.roadcate = 8
    self.legacy_atc_highway_time = 0.0

    self.nPosSpeed = 0.0
    self.nPosAngle = 0.0
    self.nPosAnglePhone = 0.0

    self.diff_angle_count = 0
    self.last_calculate_gps_time = 0
    self.position_mono_time = 0
    self.last_update_gps_time = 0
    self.last_update_gps_time_phone = 0
    self.last_update_gps_time_navi = 0
    self.bearing_offset = 0.0
    self.bearing_measured = 0.0
    self.bearing = 0.0
    self.gps_valid = False

    self.phone_gps_accuracy = 0.0
    self.gps_accuracy_device = 0.0
    self.phone_latitude = 0.0
    self.phone_longitude = 0.0
    self.phone_gps_frame = 0

    self.totalDistance = 0
    self.xSpdLimit = 0
    self.xSpdDist = 0
    self.xSpdType = -1
    self.rear_camera_events = []
    self.vehicle_bump_hold_dist = 0.0
    self.vehicle_bump_hold_time = 0.0
    self.vehicle_bump_hold_last_mono = 0.0
    self.vehicle_bump_last_v_cruise = 0.0
    self.bump_shake = BumpShake()
    self.vehicle_bump_passed = False

    self.xTurnInfo = -1
    self.xDistToTurn = 0
    self.xTurnInfoNext = -1
    self.xDistToTurnNext = 0
    self.vehicleNaviRouteDrive = False
    self.vehicle_navi_tbt_active = False
    self.vehicle_navi_guidance = None
    self.vehicle_navi_tbt_display_type = 0
    self.vehicle_navi_tbt_hold = None

    self.navType, self.navModifier = "invalid", ""
    self.navTypeNext, self.navModifierNext = "invalid", ""

    self.carrotIndex = 0
    self._last_app_timezone = None
    self.carrotCmdIndex = 0
    self.carrotCmd = ""
    self.carrotArg = ""
    self.carrotCmdIndex_last = 0

    self.traffic_light_q = collections.deque(maxlen=int(2.0/0.1))  # 2 secnods
    self.traffic_light_count = -1
    self.traffic_state = 0

    self.left_spd_sec = 100
    self.left_tbt_sec = 100
    self.speed_countdown_distance_last = 0.0
    self.turn_countdown_distance_last = 0.0
    self.left_sec = 100
    self.max_left_sec = 100
    self.carrot_left_sec = 100
    self.sdi_inform = False


    self.atc_paused = False
    self.atc_activate_count = 0
    self.atc_approach = None
    self.atc_turn_angle = None  # [x_turn_info, x_dist_to_turn, angle]
    self.atc_ramp_fork = None  # [x_turn_info, x_dist_to_turn, fork speed from the ramp curve]
    self.atc_keep_mainline = None  # [x_turn_info, x_dist_to_turn, latched]: fork left that stays on the mainline
    self.map_ramp_odo = 0.
    self.map_ramp_time = None
    self.map_ramp_read = 0.
    self.map_ramp_status = None
    self.map_ramp_apexes = []  # [(odometer of apex, radius)]
    self.map_ramp_fresh_odo = None
    self.map_ramp_curves = []  # active [(distance ahead m, target kph)]
    self.atc_turn_status = None
    self.atc_turn_status_read = 0.
    self.gas_override_speed = 0
    self.gas_pressed_state = False
    self.speed_event_gas_pressed = False
    self.source_last = "none"
    self.school_zone_gas_override_started_at = None
    self.school_zone_suppressed = False

    self.carrot_navi_session_id = ""
    self.carrot_navi_speed_sequence = -1
    self.carrot_navi_current_sequence = -1
    self.carrot_navi_next_sequence = -1
    self.carrot_navi_vehicle_sequence = -1
    self.carrot_navi_route_sequence = -1
    self.carrot_navi_active = False
    self.carrot_navi_has_control = False
    self.carrot_navi_road_limit_valid = False
    self.carrot_navi_off_route = False
    self.carrot_navi_traffic_active = False
    self.carrot_navi_control = None

    self.debugText = ""

    # 默认语言，稍后在 update_params 中从 Params 读取覆盖，
    # 规则：main_ko -> 韩语；main_zh-CHS -> 中文；其他 -> 英文
    self.lang = "en"

    self._params_stamp = None
    self._params_refresh_at = 0.
    self.update_params()

  def _refresh_params(self):
    # Params replaces files by rename. Watch the directory, including removals
    # and prefix changes, and periodically catch any in-place edits as well.
    try:
      directory = os.stat(self.params.get_param_path())
    except (AttributeError, OSError):
      self._params_stamp = None
      self.update_params()
      return
    stamp = (directory.st_dev, directory.st_ino, directory.st_mtime_ns)
    now = time.monotonic()
    if stamp != self._params_stamp or now >= self._params_refresh_at:
      self.update_params()
      self._params_stamp = stamp
      self._params_refresh_at = now + 0.5

  def _camera_control_end(self, key):
    # Typed Params.get rejects partial integers such as "12s" which get_int can truncate.
    try:
      seconds = int(self.params.get(key))
    except (UnknownKeyName, KeyError, TypeError, ValueError, OverflowError):
      return 7.0
    return float(seconds) if 3 <= seconds <= 20 else 7.0

  def update_params(self):
    self.autoNaviSpeedBumpSpeed = float(self.params.get_int("AutoNaviSpeedBumpSpeed"))
    self.autoNaviSpeedBumpTime = float(self.params.get_int("AutoNaviSpeedBumpTime"))
    self.autoNaviSpeedBumpEndDistance = float(min(5000, max(0, self.params.get_int("AutoNaviSpeedBumpEndDistance")))) * 0.01
    self.speedBumpShakeRelease = self._get_bool_param("AutoNaviSpeedBumpShakeRelease", False)
    self.autoNaviSpeedCtrlEnd = self._camera_control_end("AutoNaviSpeedCtrlEnd")
    self.vehicleNaviSpeedCtrlEnd = self._camera_control_end("VehicleNaviSpeedCtrlEnd")
    self.autoNaviRearCameraHoldDistance = float(min(300, max(0, self.params.get_int("AutoNaviRearCameraHoldDistance"))))
    self.autoNaviSpeedCtrlMode = self.params.get_int("AutoNaviSpeedCtrlMode")
    self.vehicleNaviCanControl = min(3, max(0, self.params.get_int("VehicleNaviCanControl")))
    self.vehicleNaviSchoolZoneControl = self.params.get_bool("VehicleNaviSchoolZoneControl")
    self.vehicleNaviCurveControl = self._get_bool_param("VehicleNaviCurveControl", False)
    self.vehicleNaviCurveMppControl = self._get_bool_param("VehicleNaviCurveMppControl", True)
    self.vehicleNaviRampCurveControl = self._get_bool_param("VehicleNaviRampCurveControl", True)
    raw_curve_factor = self._get_int_param("VehicleNaviCurveSpeedFactor", 100)
    if raw_curve_factor <= 0:
      raw_curve_factor = 100
    self.vehicleNaviCurveSpeedFactor = min(3.0, max(0.5, raw_curve_factor * 0.01))
    self.vehicleNaviCurveControlEnd = max(0.0, float(self._get_int_param("VehicleNaviCurveCtrlEnd", 3)))
    self.vehicleNaviJunctionAssist = self._get_bool_param("VehicleNaviJunctionAssist", False)
    self.vehicleNaviRouteDrive = self._get_bool_param("VehicleNaviRouteDrive", False)
    self.vehicleSpeedCameraControlMode = min(3, max(0, self.params.get_int("VehicleSpeedCameraControlMode")))
    self.autoNaviSpeedSafetyFactor = float(self.params.get_int("AutoNaviSpeedSafetyFactor")) * 0.01
    # GpsSpeedCalib on: camera/section targets mean true speed (k learned by speed_calib); 0 = unchanged
    self.gpsSpeedRatio = self.params.get_float("GpsSpeedRatio") if self.params.get_bool("GpsSpeedCalib") else 0.0
    self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
    self.autoNaviCountDownMode = self.params.get_int("AutoNaviCountDownMode")
    self.turnSpeedControlMode= self.params.get_int("TurnSpeedControlMode")
    self.mapTurnSpeedFactor= self.params.get_float("MapTurnSpeedFactor") * 0.01

    self.autoTurnControlSpeedTurn = self.params.get_int("AutoTurnControlSpeedTurn")
    self.autoTurnControlHighwaySpeed = min(120, max(0, self._get_int_param("AutoTurnControlHighwaySpeed", 0)))
    self.useHiPass = self._get_bool_param("UseHiPass", False)
    self.autoTurnMapChange = self.params.get_int("AutoTurnMapChange")
    self.autoTurnControl = self.params.get_int("AutoTurnControl")
    self.autoTurnControlTurnEnd = self.params.get_int("AutoTurnControlTurnEnd")
    self.vehicleNaviAtcSeparateSettings = self._get_bool_param("VehicleNaviAtcSeparateSettings", False)
    self.vehicleNaviAtcMode = self._get_int_param("VehicleNaviAtcMode", 0)
    self.vehicleNaviAtcTurnSpeed = self._get_int_param("VehicleNaviAtcTurnSpeed", 20)
    self.vehicleNaviAtcHighwaySpeed = min(120, max(0, self._get_int_param("VehicleNaviAtcHighwaySpeed", 0)))
    self.vehicleNaviAtcTurnEnd = self._get_int_param("VehicleNaviAtcTurnEnd", 6)
    self.vehicleNaviAtcMapChange = self._get_bool_param("VehicleNaviAtcMapChange", False)
    #self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
    self.autoCurveSpeedLowerLimit = int(self.params.get("AutoCurveSpeedLowerLimit"))
    self.is_metric = self.params.get_bool("IsMetric")
    self.autoRoadSpeedLimitOffset = self.params.get_int("AutoRoadSpeedLimitOffset")

    # 读取语言设置：优先使用 LanguageSetting，与 UI 保持一致；回退读取可能存在的 "lang"
    try:
      lang_val = self.params.get('LanguageSetting') or self.params.get('lang')
    except Exception:
      lang_val = None
    if isinstance(lang_val, bytes):
      try:
        lang_val = lang_val.decode("utf-8", errors="ignore")
      except Exception:
        lang_val = None
    lang_str = str(lang_val).strip() if lang_val is not None else ""
    if lang_str in ("ko", "main_ko"):
      self.lang = "ko"
    elif lang_str in ("zh", "zh-CHS", "main_zh-CHS"):
      self.lang = "zh"
    else:
      self.lang = "en"


  def _update_cmd(self):
    if self.carrotCmdIndex != self.carrotCmdIndex_last:
      self.carrotCmdIndex_last = self.carrotCmdIndex
      command_handlers = {
        "DETECT": self._handle_detect_command,
      }

      handler = command_handlers.get(self.carrotCmd)
      if handler:
        handler(self.carrotArg)

    self.traffic_light_q.append((-1, -1, "none", 0.0))
    self.traffic_light_count -= 1
    if self.traffic_light_count < 0:
      self.traffic_light_count = -1
      self.traffic_state = 0

  def _handle_detect_command(self, xArg):
    elements = [e.strip() for e in xArg.split(',')]
    if len(elements) >= 4:
      try:
        state = elements[0]
        value1 = float(elements[1])
        value2 = float(elements[2])
        value3 = float(elements[3])
        self.traffic_light(value1, value2, state, value3)
        self.traffic_light_count = int(0.5 / 0.1)
      except ValueError:
        pass

  def traffic_light(self, x, y, color, cnf):
    traffic_red = 0
    traffic_green = 0
    traffic_left = 0
    traffic_red_trig = 0
    traffic_green_trig = 0
    traffic_left_trig = 0
    for pdata in self.traffic_light_q:
      px, py, pcolor,pcnf = pdata
      if abs(x - px) < 0.2 and abs(y - py) < 0.2:
        if pcolor in ["Green Light", "Left turn"]:
          if color in ["Red Light", "Yellow Light"]:
            traffic_red_trig += cnf
            traffic_red += cnf
          elif color in ["Green Light", "Left turn"]:
            traffic_green += cnf
        elif pcolor in ["Red Light", "Yellow Light"]:
          if color in ["Green Light"]: #, "Left turn"]:
            traffic_green_trig += cnf
            traffic_green += cnf
          elif color in ["Left turn"]:
            traffic_left_trig += cnf
            traffic_left += cnf
          elif color in ["Red Light", "Yellow Light"]:
            traffic_red += cnf

    #print(self.traffic_light_q)
    if traffic_red_trig > 0:
      self.traffic_state = 1
      #self._add_log("Red light triggered")
      #print("Red light triggered")
    elif traffic_green_trig > 0 and traffic_green > traffic_red:  #주변에 red light의 cnf보다 더 크면 출발... 감지오류로 출발하는경우가 생김.
      self.traffic_state = 2
      #self._add_log("Green light triggered")
      #print("Green light triggered")
    elif traffic_left_trig > 0:
      self.traffic_state = 3
    elif traffic_red > 0:
      self.traffic_state = 1
      #self._add_log("Red light continued")
      #print("Red light continued")
    elif traffic_green > 0:
      self.traffic_state = 2
      #self._add_log("Green light continued")
      #print("Green light continued")
    else:
      self.traffic_state = 0
      #print("TrafficLight none")

    self.traffic_light_q.append((x,y,color,cnf))


  def _camera_target_kph(self, target_kph, CS):
    # Camera/section enforcement only (not cruise, curve, bump). Unit chain: speed_calib.camera_target_kph.
    return camera_target_kph(target_kph, getattr(self, "gpsSpeedRatio", 0.0), float(getattr(CS, "vCluRatio", 0.0)))

  def calculate_current_speed(self, left_dist, safe_speed_kph, safe_time, safe_decel_rate):
    safe_speed = safe_speed_kph / 3.6
    safe_dist = safe_speed * safe_time
    decel_dist = left_dist - safe_dist

    if decel_dist <= 0:
      return safe_speed_kph

    # v_i^2 = v_f^2 + 2ad
    temp = safe_speed**2 + 2 * safe_decel_rate * decel_dist  # 공식에서 감속 적용

    if temp < 0:
      speed_mps = safe_speed
    else:
      speed_mps = math.sqrt(temp)
    return max(safe_speed_kph, min(250, speed_mps * 3.6))

  def _external_navigation_connected(self):
    # Connection freshness, not the presence of a camera/bump or active guidance.
    return self.carrot_navi_active or self.active_count > 0 or self.active_kisa_count > 0

  def _external_route_connected(self):
    # Waze supplies speed/hazard data, not TBT or route geometry.
    return self.carrot_navi_active or self.active_count > 0

  def _external_route_active(self):
    # Keep route ownership (Mapbox arbitration) separate from actual junction guidance.
    if self.carrot_navi_active:
      navi = self.carrot_navi_control
      return (navi is not None and not navi.off_route and
              (navi.guidance_active or navi.current.present or navi.next.present or
               navi.route.remaining_distance_m > 0 or len(navi.route.polyline) >= 2))
    return (self.active_count > 0 and self.active_sdi_count > 0 and
            (self.nGoPosDist > 0 or self.xTurnInfo >= 0 or self.xTurnInfoNext >= 0))

  def _update_navigation_source(self):
    external_active = self._external_navigation_connected()
    changed = external_active != self.external_navigation_active
    self.external_navigation_active = external_active
    if changed:
      self.rear_camera_events = []
      self.vehicle_bump_hold_dist = 0.0
      self.vehicle_bump_hold_time = 0.0
      self.vehicle_bump_hold_last_mono = 0.0
      self.speed_countdown_distance_last = self.turn_countdown_distance_last = 0.0
      self.left_spd_sec = self.left_tbt_sec = 100
      self.gas_override_speed = 0
      self.school_zone_gas_override_started_at = None
      self.school_zone_suppressed = False
    return changed

  def _rear_camera_speed(self, CS, delta_dist):
    # TMAP EDC SDI 75/76: rear speed / rear signal-and-speed camera.
    # Arm only on the final approach. Keep the wheel-distance endpoint even
    # when the app removes the SDI at the camera or announces the next item.
    hold_distance = self.autoNaviRearCameraHoldDistance
    if (CS is None or delta_dist < 0 or not self.external_navigation_active or
        self.autoNaviSpeedCtrlMode <= 0 or hold_distance <= 0 or self.carrot_navi_off_route):
      self.rear_camera_events = []
      return 250.0, 0.0

    self.rear_camera_events = [event for event in self.rear_camera_events
                               if event["target"] + hold_distance > self.totalDistance]
    if (self.active_carrot > 1 and self.xSpdType in (75, 76) and
        0 < self.xSpdDist <= 50 and self.xSpdLimit > 0):
      target = self.totalDistance + self.xSpdDist
      matching = next((event for event in self.rear_camera_events if abs(event["target"] - target) <= 40), None)
      if matching is None:
        self.rear_camera_events.append({"target": target, "speed": self.xSpdLimit})
      else:
        # Repeated zero/near-zero reports must not move the hold endpoint.
        matching["speed"] = min(matching["speed"], self.xSpdLimit)

    if not self.rear_camera_events:
      return 250.0, 0.0
    event = min(self.rear_camera_events, key=lambda event: event["speed"])
    return event["speed"], max(0.0, event["target"] + hold_distance - self.totalDistance)

  def _external_sdi_active(self):
    if not self.external_navigation_active or self.xSpdType < 0 or self.xSpdLimit <= 0:
      return False
    # Waze has its own alert lifetime and does not use the Carrot SDI mode.
    if self.xSpdType in (100, 101):
      return self.xSpdDist >= -250
    if self.carrot_navi_off_route or self.autoNaviSpeedCtrlMode <= 0:
      return False
    if (self.xSpdType == 22 and self.autoNaviSpeedCtrlMode < 2) or (self.xSpdType == 7 and self.autoNaviSpeedCtrlMode < 3):
      return False
    return self.xSpdDist > 0

  def _vehicle_speed_camera_enabled(self, CS):
    # A connected app still owns bumps, sections and school zones. Only spot cameras can fall back.
    # _rear_camera_speed has already discarded expired holds for this tick.
    if self.external_navigation_active and (self._external_sdi_active() or self.rear_camera_events or CS.schoolZoneActive):
      return False
    return (self.vehicleSpeedCameraControlMode > 0 and CS.speedLimit > 0 and CS.speedLimitDistance > 0 and
            not (CS.schoolZoneActive and self.school_zone_suppressed) and
            not (self.vehicleSpeedCameraControlMode == 3 and CS.gasPressed))

  def _speed_bump_control_active(self, distance):
    return distance > self.autoNaviSpeedBumpEndDistance

  def _get_int_param(self, key, default):
    try:
      return int(self.params.get_int(key))
    except (UnknownKeyName, KeyError, AssertionError, TypeError, ValueError):
      return default

  def _get_bool_param(self, key, default):
    try:
      return bool(self.params.get_bool(key))
    except (UnknownKeyName, KeyError, AssertionError, TypeError, ValueError):
      return default

  def _vehicle_speed_bump_enabled(self, CS):
    return (not self.external_navigation_active and self.vehicleNaviCanControl and self.autoNaviSpeedCtrlMode >= 2 and
            self._speed_bump_control_active(CS.speedBumpDistance))

  def _clear_vehicle_bump_hold(self):
    self.vehicle_bump_hold_dist = 0.0
    self.vehicle_bump_hold_time = 0.0
    self.vehicle_bump_hold_last_mono = 0.0

  def _update_vehicle_bump_passed(self, CS, sm, delta_dist):
    # AutoNaviSpeedBumpShakeRelease: the car's own pitching says the announced stock navigation bump is behind it.
    # Off, no pose, or anything unclear leaves the release to the navigation point (bump_shake.py).
    self.vehicle_bump_passed = False
    if not self.speedBumpShakeRelease or CS is None:
      return
    live = sm['livePose']
    rate = live.angularVelocityDevice
    fresh = sm.alive['livePose'] and sm.valid['livePose'] and live.inputsOK and live.sensorsOK and rate.valid
    pose = (sm.logMonoTime['livePose'] * 1e-9, float(rate.y), float(rate.x)) if fresh else None
    # 0 = no bump to slow for; still called, because the detector counts the driven metres
    distance = float(CS.speedBumpDistance) if self._vehicle_speed_bump_enabled(CS) else 0.0
    self.vehicle_bump_passed = self.bump_shake.update(delta_dist, distance, pose)

  def _effective_vehicle_bump_distance(self, CS, delta_dist, now):
    if CS is None or self.external_navigation_active or not self.vehicleNaviCanControl or self.autoNaviSpeedCtrlMode < 2:
      self._clear_vehicle_bump_hold()
      return 0.0

    raw_dist = float(getattr(CS, "speedBumpDistance", 0.0))
    v_ego = float(getattr(CS, "vEgo", 0.0))
    v_cruise = float(getattr(CS, "vCruise", 0.0))
    gas_pressed = bool(getattr(CS, "gasPressed", False))
    brake_pressed = bool(getattr(CS, "brakePressed", False))
    steer_deg = abs(float(getattr(CS, "steeringAngleDeg", 0.0)))
    last_v_cruise = float(getattr(self, "vehicle_bump_last_v_cruise", 0.0))
    cruise_increased = last_v_cruise > 0.0 and v_cruise > last_v_cruise + 0.5
    self.vehicle_bump_last_v_cruise = v_cruise

    if getattr(self, "vehicle_bump_passed", False):
      self._clear_vehicle_bump_hold()
      return 0.0

    if self._speed_bump_control_active(raw_dist):
      if raw_dist <= VEHICLE_BUMP_DROPOUT_HOLD_MAX_DIST and not gas_pressed and not brake_pressed and v_ego > 2.0:
        self.vehicle_bump_hold_dist = raw_dist
        self.vehicle_bump_hold_time = VEHICLE_BUMP_DROPOUT_HOLD_SEC
        self.vehicle_bump_hold_last_mono = now
      else:
        self._clear_vehicle_bump_hold()
      return raw_dist

    if raw_dist > 0.0:
      self._clear_vehicle_bump_hold()
      return raw_dist

    hold_time = float(getattr(self, "vehicle_bump_hold_time", 0.0))
    hold_dist = float(getattr(self, "vehicle_bump_hold_dist", 0.0))
    hold_last_mono = float(getattr(self, "vehicle_bump_hold_last_mono", 0.0))
    if (hold_time > 0.0 and self._speed_bump_control_active(hold_dist) and
        not gas_pressed and not brake_pressed and not cruise_increased and
        v_ego > 2.0 and steer_deg < VEHICLE_BUMP_DROPOUT_MAX_STEER_DEG):
      dt = min(0.2, max(0.0, now - hold_last_mono)) if hold_last_mono > 0.0 else 0.05
      self.vehicle_bump_hold_last_mono = now
      self.vehicle_bump_hold_time = hold_time - dt
      self.vehicle_bump_hold_dist = hold_dist - max(0.0, float(delta_dist))
      if self.vehicle_bump_hold_time > 0.0 and self._speed_bump_control_active(self.vehicle_bump_hold_dist):
        return self.vehicle_bump_hold_dist

    self._clear_vehicle_bump_hold()
    return 0.0

  @staticmethod
  def _vehicle_navi_curve_available(CS):
    if CS is None:
      return False
    road_allowed = bool(getattr(CS, "vehicleNaviCurveRoadAllowed", False))
    reference_speed = float(getattr(CS, "vehicleNaviCurveSpeed", 0.0))
    curvature = float(getattr(CS, "vehicleNaviCurveCurvature", 0.0))
    route_active = bool(getattr(CS, "vehicleNaviCurveRouteActive", False))
    route_state = int(getattr(CS, "vehicleNaviCurveRouteState", 1 if route_active else 3))
    handed_off_ramp = route_state == 2 and bool(getattr(CS, "vehicleNaviCurveIsRamp", False))
    return road_allowed and (route_active or route_state in (0, 1) or handed_off_ramp) and reference_speed > 0.0 and abs(curvature) >= 1e-7

  def _vehicle_navi_curve_enabled(self, CS):
    if self.external_navigation_active or not self._vehicle_navi_curve_available(CS):
      return False
    is_ramp = bool(getattr(CS, "vehicleNaviCurveIsRamp", False))
    if is_ramp:
      if not self.vehicleNaviRampCurveControl:
        return False
    elif not self.vehicleNaviCurveControl:
      return False
    route_active = bool(getattr(CS, "vehicleNaviCurveRouteActive", False))
    route_state = int(getattr(CS, "vehicleNaviCurveRouteState", 1 if route_active else 3))
    return route_active or (self.vehicleNaviCurveMppControl and (route_state == 0 or (is_ramp and route_state == 2)))

  def _vehicle_navi_curve_calculated_speed(self, CS):
    if self.external_navigation_active or not self._vehicle_navi_curve_available(CS):
      return 0.0
    if bool(getattr(CS, "vehicleNaviCurveIsRamp", False)) and not self.vehicleNaviRampCurveControl:
      return 0.0
    reference_speed = float(getattr(CS, "vehicleNaviCurveSpeed", 0.0))
    target_speed = max(self.autoCurveSpeedLowerLimit, reference_speed * self.vehicleNaviCurveSpeedFactor)
    return self.calculate_current_speed(float(getattr(CS, "vehicleNaviCurveDistance", 0.0)),
                                        target_speed, self.vehicleNaviCurveControlEnd, self.autoNaviSpeedDecelRate)

  def _vehicle_navi_curve_speed(self, CS):
    if not self._vehicle_navi_curve_enabled(CS):
      return 250.0
    return self._vehicle_navi_curve_calculated_speed(CS)

  def _vehicle_navi_curve_display_speed(self, CS):
    speed = min(250.0, max(0.0, self._vehicle_navi_curve_calculated_speed(CS)))
    if speed <= 0.0 or speed >= 250.0:
      return 0.0
    v_ego_kph = max(0.0, float(getattr(CS, "vEgo", 0.0)) * 3.6)
    cruise_state = getattr(CS, "cruiseState", None)
    cruise_kph = max(0.0, float(getattr(cruise_state, "speedCluster", 0.0)) * 3.6)
    if v_ego_kph > 5.0 and speed > max(v_ego_kph, cruise_kph) + 20.0:
      return 0.0
    return speed

  def _vehicle_navi_junction_display(self, CS):
    if CS is None or self._external_route_active():
      return 0, 0, 0
    jtype = int(getattr(CS, "vehicleNaviJunctionType", 0))
    if jtype not in (1, 2):
      return 0, 0, 0
    jside = int(getattr(CS, "vehicleNaviJunctionSide", 0))
    jdist = max(0, int(round(float(getattr(CS, "vehicleNaviJunctionDistance", 0.0)))))
    return jtype, jside, jdist

  def _vehicle_school_zone_enabled(self, CS):
    if not CS.schoolZoneActive:
      self.school_zone_gas_override_started_at = None
      self.school_zone_suppressed = False
      return False
    return (not self.external_navigation_active and
            self.vehicleNaviSchoolZoneControl and self.vehicleSpeedCameraControlMode > 0 and not self.school_zone_suppressed and
            not (self.vehicleSpeedCameraControlMode == 3 and CS.gasPressed))

  def _vehicle_school_zone_speed(self, CS):
    return 30 if self._vehicle_school_zone_enabled(CS) else 250

  def _vehicle_section_zone_enabled(self, CS):
    return (not self.external_navigation_active and self.vehicleNaviCanControl and self.vehicleSpeedCameraControlMode > 0 and
            getattr(CS, "vehicleNaviSectionActive", False) and getattr(CS, "vehicleNaviSpeed", 0) > 0 and
            not (self.vehicleSpeedCameraControlMode == 3 and CS.gasPressed))

  def _vehicle_navigation_display(self, CS):
    if CS is None or not self.vehicleNaviCanControl or not getattr(CS, "vehicleNaviActive", False):
      return False, 0, False
    if self.external_navigation_active and not self._vehicle_speed_camera_enabled(CS):
      return False, 0, False
    # With an app connected, use the camera limit even if vehicleNaviSpeed holds a section allowance.
    limit = CS.speedLimit if self.external_navigation_active else getattr(CS, "vehicleNaviSpeed", 0)
    if CS.schoolZoneActive:
      speed = 30
    elif limit > 0:
      speed = int(limit * self.autoNaviSpeedSafetyFactor)
      v_cruise = int(getattr(CS, "vCruiseCluster", 0))
      # an unlocked section overwrites vehicleNaviSpeed with its bank allowance (up to 250 km/h); 0 = paddle decel
      if v_cruise > 0 and CS.cruiseState.enabled:
        speed = min(speed, v_cruise)
    elif self._speed_bump_control_active(CS.speedBumpDistance) and not getattr(self, "vehicle_bump_passed", False):
      speed = int(self.autoNaviSpeedBumpSpeed)
    else:
      speed = 0
    return speed > 0, speed, not self.external_navigation_active and bool(getattr(CS, "vehicleNaviSectionActive", False))

  def _speed_countdown_distance(self, CS):
    vehicle_navi_active = CS is not None and self.vehicleNaviCanControl and getattr(CS, "vehicleNaviActive", False)
    if self.external_navigation_active:
      if self._external_sdi_active():
        return 0 if self.xSpdType == 22 and self.autoNaviCountDownMode == 1 else max(0, self.xSpdDist)
      return CS.speedLimitDistance if vehicle_navi_active and self._vehicle_speed_camera_enabled(CS) else 0

    distances = []
    if vehicle_navi_active:
      camera_distance = getattr(CS, "speedLimitDistance", 0)
      if camera_distance > 0:
        distances.append(camera_distance)
      bump_distance = getattr(CS, "speedBumpDistance", 0)
      if self.autoNaviCountDownMode >= 2 and bump_distance > 0:
        distances.append(bump_distance)

    return min(distances, default=0)

  def _update_countdown_alert(self, left_sec, source, v_ego_kph):
    if left_sec > 11:
      self.left_sec = 100
      self.max_left_sec = 100
      self.carrot_left_sec = 100
      self.sdi_inform = False
      return

    self.sdi_inform = source in ("cam", "hda")
    self.max_left_sec = min(11, max(6, int(v_ego_kph / 10) + 1))
    if left_sec != self.left_sec:
      if left_sec == self.max_left_sec and self.sdi_inform:
        self.carrot_left_sec = 11
      elif 1 <= left_sec < self.max_left_sec:
        self.carrot_left_sec = left_sec
      elif left_sec == 0 and self.left_sec == 1:
        self.carrot_left_sec = left_sec

      self.left_sec = left_sec

  @staticmethod
  def _countdown_channel(distance, previous_distance, previous_left_sec, v_ego):
    if distance <= 0:
      return 100, 0.0, False

    calculated = int(max(distance - v_ego, 1) / max(1, v_ego) + 0.5)
    new_target = (previous_distance > 0 and
                  distance - previous_distance > max(COUNTDOWN_NEW_TARGET_MIN_JUMP_M, v_ego * 2.0))
    rearmed = new_target and previous_left_sec <= 11
    left_sec = calculated if new_target else min(previous_left_sec, calculated)
    return (100 if rearmed else left_sec), float(distance), rearmed

  def _update_school_zone_gas_override(self, override_active):
    if not override_active:
      self.school_zone_gas_override_started_at = None
      return

    now = time.monotonic()
    if self.school_zone_gas_override_started_at is None:
      self.school_zone_gas_override_started_at = now
    elif now - self.school_zone_gas_override_started_at >= SCHOOL_ZONE_GAS_OVERRIDE_TIMEOUT_S:
      self.school_zone_suppressed = True

  def _apply_speed_source_gas_floor(self, CS, desired_speed, source, v_ego_kph, road_speed_limit_changed):
    speed_event_gas_rising = CS.gasPressed and not self.speed_event_gas_pressed
    self.speed_event_gas_pressed = CS.gasPressed

    if source in ("hda", "hda_section", "hda_bump", "school"):
      # Vehicle speed bumps always allow an intentional accelerator override.
      # Camera, section, and school sources follow mode 2 only after their
      # target has fallen below the current speed and actual deceleration is
      # requested.
      gas_floor_active = source == "hda_bump" or self.vehicleSpeedCameraControlMode == 2
      if not gas_floor_active:
        self.gas_override_speed = 0
      else:
        reset_floor = (source != self.source_last or CS.vEgo < 0.1 or desired_speed > 150 or
                       CS.brakePressed or road_speed_limit_changed)
        if reset_floor:
          self.gas_override_speed = 0
        if self.gas_override_speed <= 0:
          if (speed_event_gas_rising and not CS.brakePressed and CS.vEgo >= 0.1 and
              desired_speed <= 150 and desired_speed < v_ego_kph):
            # A new accelerator input during active event deceleration means
            # the driver wants to ignore the remaining slowdown.
            self.gas_override_speed = v_ego_kph
        elif CS.gasPressed:
          # Keep the highest speed reached while overriding this event.
          self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)

      self.source_last = source
      override_active = gas_floor_active and desired_speed < self.gas_override_speed
      if source == "school":
        self._update_school_zone_gas_override(override_active)
      elif not self.school_zone_suppressed:
        self.school_zone_gas_override_started_at = None
      if override_active:
        return self.gas_override_speed, "gas"
      return desired_speed, source

    if source == "route":
      # A route contains successive bends, not one dismissible speed event.
      # Honour the pedal while held, then resume the current spatial ceiling.
      self.gas_override_speed = v_ego_kph if CS.gasPressed and not CS.brakePressed and CS.vEgo >= 0.1 else 0
      self.gas_pressed_state = CS.gasPressed
      self.source_last = source
      if desired_speed < self.gas_override_speed:
        return self.gas_override_speed, "gas"
      return desired_speed, source

    # Vehicle speed-camera modes must not change the existing accelerator
    # override behavior for road limits, curves, or other navigation sources.
    if source != self.source_last:
      self.gas_override_speed = 0
      self.gas_pressed_state = CS.gasPressed

    reset_floor = (CS.vEgo < 0.1 or desired_speed > 150 or source in ["cam", "section", "police"] or
                   CS.brakePressed or road_speed_limit_changed)
    if reset_floor:
      self.gas_override_speed = 0
    elif source == "bump":
      if self.gas_override_speed <= 0:
        if speed_event_gas_rising and desired_speed < v_ego_kph:
          self.gas_override_speed = v_ego_kph
      elif CS.gasPressed:
        self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)
    elif CS.gasPressed and not self.gas_pressed_state:
      self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)
    else:
      self.gas_pressed_state = False

    self.source_last = source
    if desired_speed < self.gas_override_speed:
      return self.gas_override_speed, "gas"
    return desired_speed, source

  def _apply_navigation_speed_overrides(self, CS, desired_speed, source, v_ego_kph,
                                        road_speed_limit_changed, bump_target):
    speed, source = self._apply_speed_source_gas_floor(
      CS, desired_speed, source, v_ego_kph, road_speed_limit_changed,
    )
    # A retained accelerator floor can hide a bump behind a turn target.
    # Old navigation alerts can also survive on fast roads, so only resume
    # the bump after pedal release at local-road speeds off the highway.
    if (source == "gas" and not CS.gasPressed and bump_target[0] < speed and
        v_ego_kph <= BUMP_GAS_FLOOR_RESUME_MAX_KPH and
        not (CS.naviMotorway or CS.vehicleNaviControlledAccessRoad or CS.vehicleNaviCurveRoadAllowed)):
      return bump_target
    return speed, source

  def _update_tbt(self):
    #xTurnInfo : 1: left turn, 2: right turn, 3: left lane change, 4: right lane change, 5: rotary, 6: tg, 7: arrive or uturn
    turn_type_mapping = {
      12: ("turn", "left", 1),
      16: ("turn", "sharp left", 1),
      13: ("turn", "right", 2),
      19: ("turn", "sharp right", 2),
      102: ("off ramp", "slight left", 3),
      105: ("off ramp", "slight left", 3),
      112: ("off ramp", "slight left", 3),
      115: ("off ramp", "slight left", 3),
      101: ("off ramp", "slight right", 4),
      104: ("off ramp", "slight right", 4),
      111: ("off ramp", "slight right", 4),
      114: ("off ramp", "slight right", 4),
      7: ("fork", "left", 3),
      44: ("fork", "left", 3),
      17: ("fork", "left", 3),
      75: ("fork", "left", 3),
      76: ("fork", "left", 3),
      118: ("fork", "left", 3),
      6: ("fork", "right", 4),
      43: ("fork", "right", 4),
      73: ("fork", "right", 4),
      74: ("fork", "right", 4),
      123: ("fork", "right", 4),
      124: ("fork", "right", 4),
      117: ("fork", "right", 4),
      131: ("rotary", "slight right", 5),
      132: ("rotary", "slight right", 5),
      140: ("rotary", "slight left", 5),
      141: ("rotary", "slight left", 5),
      133: ("rotary", "right", 5),
      134: ("rotary", "sharp right", 5),
      135: ("rotary", "sharp right", 5),
      136: ("rotary", "sharp left", 5),
      137: ("rotary", "sharp left", 5),
      138: ("rotary", "sharp left", 5),
      139: ("rotary", "left", 5),
      142: ("rotary", "straight", 5),
      14: ("turn", "uturn", 7),
      201: ("arrive", "straight", 8),
      51: ("notification", "straight", 0),
      52: ("notification", "straight", 0),
      53: ("notification", "straight", 0),
      54: ("notification", "straight", 0),
      55: ("notification", "straight", 0),
      153: ("", "", 6),  #TG
      154: ("", "", 6),  #TG
      249: ("", "", 6)   #TG
    }

    if self.nTBTTurnType in turn_type_mapping:
      self.navType, self.navModifier, self.xTurnInfo = turn_type_mapping[self.nTBTTurnType]
    else:
      self.navType, self.navModifier, self.xTurnInfo = "invalid", "", -1

    if self.nTBTTurnTypeNext in turn_type_mapping:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = turn_type_mapping[self.nTBTTurnTypeNext]
    else:
      self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = "invalid", "", -1

    if self.nTBTDist > 0 and self.xTurnInfo > 0:
      self.xDistToTurn = self.nTBTDist
    if self.nTBTDistNext > 0 and self.xTurnInfoNext > 0:
      self.xDistToTurnNext = self.nTBTDistNext + self.nTBTDist

  def _get_sdi_descr(self, nSdiType):
    # 多语言映射：ko（韩语，原始），zh（简体中文），en（英文）。
    sdi_ko = {
        75: "후면 과속 단속",
        76: "후면 신호·과속 단속",
        0: "신호과속",
        1: "과속 (고정식)",
        2: "구간단속 시작",
        3: "구간단속 끝",
        4: "구간단속중",
        5: "꼬리물기단속카메라",
        6: "신호 단속",
        7: "과속 (이동식)",
        8: "고정식 과속위험 구간(박스형)",
        9: "버스전용차로구간",
        10: "가변 차로 단속",
        11: "갓길 감시 지점",
        12: "끼어들기 금지",
        13: "교통정보 수집지점",
        14: "방범용cctv",
        15: "과적차량 위험구간",
        16: "적재 불량 단속",
        17: "주차단속 지점",
        18: "일방통행도로",
        19: "철길 건널목",
        20: "어린이 보호구역(스쿨존 시작 구간)",
        21: "어린이 보호구역(스쿨존 끝 구간)",
        22: "과속방지턱",
        23: "lpg충전소",
        24: "터널 구간",
        25: "휴게소",
        26: "톨게이트",
        27: "안개주의 지역",
        28: "유해물질 지역",
        29: "사고다발",
        30: "급커브지역",
        31: "급커브구간1",
        32: "급경사구간",
        33: "야생동물 교통사고 잦은 구간",
        34: "우측시야불량지점",
        35: "시야불량지점",
        36: "좌측시야불량지점",
        37: "신호위반다발구간",
        38: "과속운행다발구간",
        39: "교통혼잡지역",
        40: "방향별차로선택지점",
        41: "무단횡단사고다발지점",
        42: "갓길 사고 다발 지점",
        43: "과속 사발 다발 지점",
        44: "졸음 사고 다발 지점",
        45: "사고다발지점",
        46: "보행자 사고다발지점",
        47: "차량도난사고 상습발생지점",
        48: "낙석주의지역",
        49: "결빙주의지역",
        50: "병목지점",
        51: "합류 도로",
        52: "추락주의지역",
        53: "지하차도 구간",
        54: "주택밀집지역(교통진정지역)",
        55: "인터체인지",
        56: "분기점",
        57: "휴게소(lpg충전가능)",
        58: "교량",
        59: "제동장치사고다발지점",
        60: "중앙선침범사고다발지점",
        61: "통행위반사고다발지점",
        62: "목적지 건너편 안내",
        63: "졸음 쉼터 안내",
        64: "노후경유차단속",
        65: "터널내 차로변경단속",
        66: "",
    }

    sdi_en = {
        75: "Rear speed camera",
        76: "Rear signal and speed camera",
        0: "Signal speed enforcement",
        1: "Speed camera (fixed)",
        2: "Section control start",
        3: "Section control end",
        4: "Under section control",
        5: "Block-the-box camera",
        6: "Signal violation enforcement",
        7: "Speed camera (mobile)",
        8: "Fixed speed camera zone (box)",
        9: "Bus-only lane zone",
        10: "Reversible/variable lane enforcement",
        11: "Shoulder surveillance point",
        12: "No cut-in",
        13: "Traffic data collection point",
        14: "Security CCTV",
        15: "Overloaded vehicle risk zone",
        16: "Improper loading enforcement",
        17: "Parking enforcement point",
        18: "One-way road",
        19: "Railroad crossing",
        20: "School zone start",
        21: "School zone end",
        22: "Speed bump",
        23: "LPG station",
        24: "Tunnel section",
        25: "Rest area",
        26: "Toll gate",
        27: "Fog caution area",
        28: "Hazardous materials area",
        29: "Accident-prone section",
        30: "Sharp curve area",
        31: "Sharp curve section 1",
        32: "Steep slope section",
        33: "Wild animal crossing area",
        34: "Poor visibility (right)",
        35: "Poor visibility",
        36: "Poor visibility (left)",
        37: "Frequent signal violations",
        38: "Frequent speeding",
        39: "Traffic congestion area",
        40: "Lane selection by direction",
        41: "Frequent jaywalking accidents",
        42: "Frequent shoulder accidents",
        43: "Frequent speeding accidents",
        44: "Frequent drowsy driving accidents",
        45: "Accident-prone spot",
        46: "Frequent pedestrian accidents",
        47: "Frequent vehicle theft",
        48: "Falling rock caution area",
        49: "Icy road caution area",
        50: "Bottleneck point",
        51: "Merging road",
        52: "Cliff/Drop caution area",
        53: "Underpass section",
        54: "Residential area (traffic calming)",
        55: "Interchange",
        56: "Junction",
        57: "Rest area (LPG available)",
        58: "Bridge",
        59: "Frequent brake failure accidents",
        60: "Center line invasion accidents",
        61: "Violation-of-passage accidents",
        62: "Destination on opposite side",
        63: "Drowsy rest area",
        64: "Old diesel control",
        65: "Lane change enforcement in tunnel",
        66: "",
    }

    sdi_zh = {
        75: "后向测速摄像头",
        76: "后向闯红灯及测速摄像头",
        0: "信号测速/闯灯拍照",
        1: "固定测速摄像头",
        2: "区间测速开始",
        3: "区间测速结束",
        4: "区间测速中",
        5: "路口压线摄像头",
        6: "闯红灯拍照",
        7: "流动测速摄像头",
        8: "测速拍照",
        9: "公交专用车道区间",
        10: "可变/潮汐车道拍照",
        11: "应急车道拍照",
        12: "禁止加塞",
        13: "交通信息采集点",
        14: "治安监控",
        15: "超载车辆风险区",
        16: "装载不当拍照",
        17: "违停拍照点",
        18: "单行道",
        19: "铁路道口",
        20: "学校区域开始",
        21: "学校区域结束",
        22: "减速带",
        23: "LPG加气站",
        24: "隧道区间",
        25: "服务区",
        26: "ETC计费拍照",
        27: "多雾路段",
        28: "危险品区域",
        29: "事故多发路段",
        30: "急弯路段",
        31: "急弯区段1",
        32: "陡坡路段",
        33: "野生动物出没路段",
        34: "右侧视野不良点",
        35: "视野不良点",
        36: "左侧视野不良点",
        37: "闯红灯多发",
        38: "超速多发",
        39: "交通拥堵区域",
        40: "按方向选择车道点",
        41: "行人乱穿马路多发处",
        42: "应急车道事故多发",
        43: "超速事故多发",
        44: "疲劳驾驶事故多发",
        45: "事故多发点",
        46: "行人事故多发点",
        47: "车辆盗窃多发点",
        48: "落石危险路段",
        49: "路面结冰危险",
        50: "瓶颈路段",
        51: "汇入道路",
        52: "坠落危险路段",
        53: "地下车道区间",
        54: "居民区（交通缓和）",
        55: "立交",
        56: "分岔点",
        57: "服务区（可加气）",
        58: "桥梁",
        59: "制动故障事故多发点",
        60: "越线事故多发点",
        61: "违法通行事故多发点",
        62: "目的地在对面",
        63: "瞌睡停车区",
        64: "老旧柴油车管制",
        65: "隧道内变道拍照",
        66: "",
    }

    sdi_map = sdi_en
    if self.lang == "ko":
      sdi_map = sdi_ko
    elif self.lang == "zh":
      sdi_map = sdi_zh

    return sdi_map.get(nSdiType, "")

  def _update_sdi(self):
    #sdiBlockType
    # 1: startOSEPS: 구간단속시작
    # 2: inOSEPS: 구간단속중
    # 3: endOSEPS: 구간단속종료
    # 0:감속안함,1:과속카메라,2:+사고방지턱,3:+이동식카메라
    if self.nSdiType in [0,1,2,3,4,7,8, 75, 76] and self.nSdiSpeedLimit > 0 and self.autoNaviSpeedCtrlMode > 0:
      self.xSpdLimit = self.nSdiSpeedLimit * self.autoNaviSpeedSafetyFactor
      self.xSpdDist = self.nSdiDist
      self.xSpdType = self.nSdiType
      if self.nSdiBlockType in [2,3]:
        self.xSpdDist = self.nSdiBlockDist
        self.xSpdType = 4
      elif self.nSdiType == 7 and self.autoNaviSpeedCtrlMode < 3: #이동식카메라
        self.xSpdLimit = self.xSpdDist = 0
    elif (self.nSdiPlusType == 22 or self.nSdiType == 22) and self.roadcate > 1 and self.autoNaviSpeedCtrlMode >= 2: # speed bump, roadcate:0,1: highway
      self.xSpdLimit = self.autoNaviSpeedBumpSpeed
      self.xSpdDist = self.nSdiPlusDist if self.nSdiPlusType == 22 else self.nSdiDist
      self.xSpdType = 22
    else:
      self.xSpdLimit = 0
      self.xSpdType = -1
      self.xSpdDist = 0

  def _reset_carrot_navi_sequences(self, session_id):
    self.rear_camera_events = []
    self.carrot_navi_session_id = session_id
    self.carrot_navi_speed_sequence = -1
    self.carrot_navi_current_sequence = -1
    self.carrot_navi_next_sequence = -1
    self.carrot_navi_vehicle_sequence = -1
    self.carrot_navi_route_sequence = -1

  def _clear_carrot_navi_traffic(self):
    if not getattr(self, "carrot_navi_traffic_active", False):
      return
    params_memory = getattr(self, "params_memory", None)
    if params_memory is not None:
      try:
        params_memory.remove("TrafficLight")
      except Exception:
        pass
    self.carrot_navi_traffic_active = False

  def _clear_carrot_navi_control(self):
    self.rear_camera_events = []
    self.active_count = 0
    self.active_sdi_count = 0
    self.carrot_navi_has_control = False
    self.carrot_navi_road_limit_valid = False
    self.carrot_navi_off_route = False
    self.carrot_navi_control = None
    self.legacy_atc_highway_time = 0.0
    self._reset_carrot_navi_sequences("")

    self.nSdiType = self.nSdiBlockType = self.nSdiPlusType = self.nSdiPlusBlockType = -1
    self.nSdiSection = -1
    self.nSdiSpeedLimit = self.nSdiDist = 0
    self.nSdiBlockSpeed = self.nSdiBlockDist = 0
    self.nSdiPlusSpeedLimit = self.nSdiPlusDist = 0
    self.nSdiPlusBlockSpeed = self.nSdiPlusBlockDist = 0
    self.xSpdType = -1
    self.xSpdLimit = self.xSpdDist = 0

    self.nTBTTurnType = self.nTBTTurnTypeNext = -1
    self.nTBTDist = self.nTBTDistNext = 0
    self.xTurnInfo = self.xTurnInfoNext = -1
    self.xDistToTurn = self.xDistToTurnNext = 0
    self.navType = self.navTypeNext = "invalid"
    self.navModifier = self.navModifierNext = ""

    self.nGoPosDist = self.nGoPosTime = 0
    self.last_update_gps_time_navi = 0
    self._gps_sources().remove('external_navi')
    self.szPosRoadName = ""
    self._clear_carrot_navi_traffic()

  def _apply_carrot_navi_speed(self, navi: CarrotNaviControl):
    speed = navi.speed
    self.carrot_navi_road_limit_valid = speed.road_limit_kph is not None
    if speed.road_limit_kph is not None:
      self.nRoadLimitSpeed = speed.road_limit_kph

    if speed.section_active:
      self.nSdiType = 4
      self.nSdiSpeedLimit = speed.section_speed_limit_kph
      self.nSdiDist = speed.section_remaining_distance_m
      self.nSdiSection = 1
      self.nSdiBlockType = 2
      self.nSdiBlockSpeed = speed.section_speed_limit_kph
      self.nSdiBlockDist = speed.section_remaining_distance_m
    elif speed.sdi_present:
      self.nSdiType = speed.sdi_type
      self.nSdiSpeedLimit = speed.sdi_speed_limit_kph
      self.nSdiDist = speed.sdi_distance_m
      self.nSdiSection = speed.sdi_section_type
      self.nSdiBlockType = speed.sdi_block_type
      self.nSdiBlockSpeed = speed.sdi_block_speed_kph
      self.nSdiBlockDist = speed.sdi_block_distance_m
    else:
      self.nSdiType = -1
      self.nSdiSpeedLimit = 0
      self.nSdiDist = 0
      self.nSdiSection = -1
      self.nSdiBlockType = -1
      self.nSdiBlockSpeed = 0
      self.nSdiBlockDist = 0

    if speed.secondary_sdi_present:
      self.nSdiPlusType = speed.secondary_sdi_type
      self.nSdiPlusSpeedLimit = speed.secondary_sdi_speed_limit_kph
      self.nSdiPlusDist = speed.secondary_sdi_distance_m
      self.nSdiPlusBlockType = speed.secondary_sdi_block_type
      self.nSdiPlusBlockSpeed = speed.secondary_sdi_block_speed_kph
      self.nSdiPlusBlockDist = speed.secondary_sdi_block_distance_m
    else:
      self.nSdiPlusType = -1
      self.nSdiPlusSpeedLimit = 0
      self.nSdiPlusDist = 0
      self.nSdiPlusBlockType = -1
      self.nSdiPlusBlockSpeed = 0
      self.nSdiPlusBlockDist = 0
    self._update_sdi()

  def _apply_carrot_navi_vehicle(self, navi: CarrotNaviControl):
    vehicle = navi.vehicle
    if not vehicle.present:
      self.last_update_gps_time_navi = 0
      self._gps_sources().remove('external_navi')
      self.szPosRoadName = ""
      return

    if vehicle.sequence == self.carrot_navi_vehicle_sequence:
      return
    now = time.monotonic()
    # A cereal heartbeat is not a GPS fix. Retain the original local receipt
    # time so dead reckoning and map freshness cannot restart on repeated data.
    # Older senders without receipt metadata use their first observation only.
    received = vehicle.received_mono_time_ns / 1e9 if vehicle.received_mono_time_ns else now
    if received > now:
      return
    self.carrot_navi_vehicle_sequence = vehicle.sequence
    self.vpPosPointLatNavi = vehicle.latitude
    self.vpPosPointLonNavi = vehicle.longitude
    self.nPosAngle = vehicle.heading_deg
    self.nPosSpeed = vehicle.speed_kph
    self.szPosRoadName = vehicle.road_name
    self.last_update_gps_time_navi = self.last_calculate_gps_time = received
    self._gps_sources().put('external_navi', vehicle.latitude, vehicle.longitude, vehicle.heading_deg,
                            vehicle.speed_kph / 3.6, received)

  def _apply_carrot_navi_route(self, navi: CarrotNaviControl):
    route = navi.route
    self.carrot_navi_route_sequence = route.sequence
    self.nGoPosDist = route.remaining_distance_m if route.present else 0
    self.nGoPosTime = route.remaining_time_sec if route.present else 0

  def _apply_carrot_navi_traffic(self, navi: CarrotNaviControl):
    traffic = navi.traffic
    if not traffic.present or not traffic.visible or not traffic.lamp or traffic.remain_sec <= 0:
      self._clear_carrot_navi_traffic()
      return

    params_memory = getattr(self, "params_memory", None)
    if params_memory is None:
      return
    value = {
      "distance": traffic.distance_m,
      "lamp": traffic.lamp,
      "remain": traffic.remain_sec,
      "source": traffic.source,
      "ts": time.monotonic(),
    }
    try:
      params_memory.put_nonblocking("TrafficLight", json.dumps(value))
      self.carrot_navi_traffic_active = True
    except Exception:
      pass

  def _apply_carrot_navi_guidance(self, navi: CarrotNaviControl, force=False):
    current = navi.current
    current_changed = force or current.sequence != self.carrot_navi_current_sequence
    next_guidance = navi.next
    next_changed = force or next_guidance.sequence != self.carrot_navi_next_sequence
    if not current_changed and not next_changed:
      return

    old_current_dist = self.xDistToTurn
    old_next_dist = self.xDistToTurnNext
    if current_changed:
      self.carrot_navi_current_sequence = current.sequence
      self.nTBTDist = current.distance_m if current.present else 0
      self.nTBTTurnType = current.turn_type if current.present else -1
      self.szTBTMainText = current.main_text if current.present else ""
      self.szNearDirName = current.near_direction if current.present else ""
      self.szFarDirName = current.far_direction if current.present else ""

    if next_changed:
      self.carrot_navi_next_sequence = next_guidance.sequence
      self.nTBTDistNext = next_guidance.distance_m if next_guidance.present else 0
      self.nTBTTurnTypeNext = next_guidance.turn_type if next_guidance.present else -1
      self.szTBTMainTextNext = next_guidance.main_text if next_guidance.present else ""

    self._update_tbt()
    if not current_changed:
      self.xDistToTurn = old_current_dist
    if not next_changed:
      self.xDistToTurnNext = old_next_dist

  def read_carrot_navi(self, sm):
    # A live message can span many 20 Hz ticks. Only reuse the decoded
    # snapshot while its source is valid, never just because a route ID matches.
    if not sm.alive['carrotNavi'] or not sm.valid['carrotNavi']:
      return None
    if not sm.updated['carrotNavi']:
      return self.carrot_navi_control
    return parse_carrot_navi_control(sm['carrotNavi'])

  def _update_carrot_navi(self, sm, navi=_NOT_READ):
    service_active = sm.alive['carrotNavi'] and sm.valid['carrotNavi']
    if service_active and not sm.updated['carrotNavi']:
      if self.carrot_navi_active and self.carrot_navi_has_control:
        self.active_count = 80
        self.active_sdi_count = self.active_sdi_count_max
      return self.carrot_navi_active and self.carrot_navi_has_control

    if navi is _NOT_READ:
      navi = self.read_carrot_navi(sm)
    was_active = self.carrot_navi_active
    self.carrot_navi_active = navi is not None
    if navi is None:
      if was_active:
        self._clear_carrot_navi_control()
      return False

    self.carrot_navi_control = navi
    new_session = navi.session_id != self.carrot_navi_session_id
    if navi.session_id != self.carrot_navi_session_id:
      self._reset_carrot_navi_sequences(navi.session_id)
    off_route_changed = navi.off_route != self.carrot_navi_off_route
    self.carrot_navi_off_route = navi.off_route
    self.carrot_navi_road_limit_valid = navi.speed.road_limit_kph is not None
    self.carrot_navi_has_control = (
      navi.speed.present or navi.current.present or navi.next.present
      or navi.guidance_active or navi.route.present
    )

    if new_session or off_route_changed or navi.speed.sequence != self.carrot_navi_speed_sequence:
      self.carrot_navi_speed_sequence = navi.speed.sequence
      self._apply_carrot_navi_speed(navi)

    # Traffic Params still use the service heartbeat; GPS only accepts new fixes.
    self._apply_carrot_navi_vehicle(navi)
    self._apply_carrot_navi_traffic(navi)
    if new_session or navi.route.sequence != self.carrot_navi_route_sequence:
      self._apply_carrot_navi_route(navi)

    if navi.road_category is not None:
      self.roadcate = navi.road_category
    self._apply_carrot_navi_guidance(navi, force=new_session or off_route_changed)
    if self.carrot_navi_has_control:
      self.active_count = 80
      self.active_sdi_count = self.active_sdi_count_max
    return self.carrot_navi_has_control

  def _gps_sources(self):
    if not hasattr(self, 'gps_sources'):
      self.gps_sources = GPSSources()
    return self.gps_sources

  def _update_gps(self, v_ego, sm, gps_service):
    now = time.monotonic()
    sources = self._gps_sources()
    gps = sm[gps_service]
    if sm.updated[gps_service]:
      if sm.valid[gps_service] and gps.hasFix:
        sources.put('device', gps.latitude, gps.longitude, gps.bearingDeg, gps.speed, sm.recv_time[gps_service])
      else:
        sources.remove('device')
    if not sm.alive[gps_service] or not sm.valid[gps_service]:
      sources.remove('device')
    vehicle = sm['carState'].vehicleGps
    ego_speed = v_ego if math.isfinite(v_ego) and 0 <= v_ego <= 90 else 0.
    if sm.alive['carState'] and sm.valid['carState'] and vehicle.valid:
      sources.put('vehicle', vehicle.latitude, vehicle.longitude,
                  vehicle.headingDeg if vehicle.headingValid else None, ego_speed, vehicle.sampleMonoTime / 1e9)
    else:
      sources.remove('vehicle')
    source, fix = sources.select(now)
    if source != getattr(self, 'position_source', 'none'):
      print(f'[GPS] source={source}', flush=True)
    self.position_source = source
    self.position_mono_time = now
    self.position_heading_valid = fix is not None and fix.heading is not None
    if fix is None:
      self.vpPosPointLat = self.vpPosPointLon = 0.
      self.last_calculate_gps_time = 0.
      return float(self.nPosAngle)
    self.last_calculate_gps_time = fix.stamp
    if fix.heading is not None:
      self.nPosAngle = fix.heading
    self.nPosSpeed = fix.speed * 3.6
    # Unknown direction permits a raw position, never guessed motion.
    elapsed = now - fix.stamp if fix.heading is not None else 0.
    self.vpPosPointLat, self.vpPosPointLon = self.estimate_position(
      fix.latitude, fix.longitude, ego_speed, self.nPosAngle, elapsed)
    return float(self.nPosAngle)


  def estimate_position(self, lat, lon, speed, angle, dt):
    R = 6371000
    angle_rad = math.radians(angle)
    delta_d = speed * dt
    delta_lat = delta_d * math.cos(angle_rad) / R
    new_lat = lat + math.degrees(delta_lat)
    delta_lon = delta_d * math.sin(angle_rad) / (R * math.cos(math.radians(lat)))
    new_lon = lon + math.degrees(delta_lon)

    return new_lat, new_lon

  def _use_vehicle_navi_atc_settings(self):
    return self.vehicle_navi_tbt_active and getattr(self, "vehicleNaviAtcSeparateSettings", False)

  def _atc_approach_speed(self, x_turn_info, x_dist_to_turn, v_ego_kph, latch):
    # Speed the car carried into the maneuver, frozen once it is close enough that ATC braking may have begun,
    # so the target does not chase the car's own deceleration down to the floor.
    # The main road's posted limit is latched the same way (it changes to the ramp's sign once the car exits).
    road = float(self.nRoadLimitSpeed)
    if not latch:
      return v_ego_kph, road
    prev = self.atc_approach
    if prev is None or prev[0] != x_turn_info or x_dist_to_turn <= 0 or x_dist_to_turn > prev[1] + 50.0:
      self.atc_approach = [x_turn_info, x_dist_to_turn, v_ego_kph, road]
    else:
      prev[1] = x_dist_to_turn
      if x_dist_to_turn > ATC_APPROACH_LATCH_DIST_M:
        prev[2] = v_ego_kph
        prev[3] = max(prev[3], road)
      else:
        # Never chase deceleration downward once inside the latch distance, but still track acceleration
        # (e.g., accelerating out of an IC tollgate into a fork that first appears < 350 m ahead).
        prev[2] = max(prev[2], v_ego_kph)
        prev[3] = max(prev[3], road)
    return self.atc_approach[2], self.atc_approach[3]

  def _atc_city_turn_angle(self, x_turn_info, x_dist_to_turn, now=None):
    """Sharpest junction angle mapsd measured for the current stock-navi city turn, latched for the approach."""
    now = time.monotonic() if now is None else now
    if now - self.atc_turn_status_read >= ATC_TURN_STATUS_READ_INTERVAL_S or now < self.atc_turn_status_read:
      self.atc_turn_status = read_turn_status()
      self.atc_turn_status_read = now
    prev = self.atc_turn_angle
    if prev is None or prev[0] != x_turn_info or x_dist_to_turn > prev[1] + 50.0:
      prev = self.atc_turn_angle = [x_turn_info, x_dist_to_turn, None]
    prev[1] = x_dist_to_turn
    status = self.atc_turn_status
    try:
      fresh = (status is not None and status.get('angle') is not None and
               0 <= now - float(status['mono']) <= ATC_TURN_STATUS_MAX_AGE_S and
               turn_side(status['type'], status['modifier']) == (1 if x_turn_info == 2 else -1) and
               abs(float(status['distance']) - x_dist_to_turn) <= ATC_TURN_STATUS_MAX_DIST_ERR_M)
      angle = float(status['angle']) if fresh else None
    except (KeyError, TypeError, ValueError):
      angle = None
    if angle is not None and math.isfinite(angle):
      prev[2] = angle if prev[2] is None else max(prev[2], angle)
    return prev[2]

  def _update_map_ramp_curves(self, CS, v_ego, now=None):
    """Track mapsd's Mapbox ramp curves on this process's odometer; active only without stock curve data."""
    now = time.monotonic() if now is None else now
    v_ego = max(0.0, float(v_ego))
    if self.map_ramp_time is not None:
      self.map_ramp_odo += v_ego * min(max(0.0, now - self.map_ramp_time), 1.0)
    self.map_ramp_time = now
    if now - self.map_ramp_read >= MAP_RAMP_READ_INTERVAL_S or now < self.map_ramp_read:
      self.map_ramp_status = read_ramp_status()
      self.map_ramp_read = now
    status = self.map_ramp_status
    try:
      age = now - float(status['mono']) if status is not None else math.inf
      if 0 <= age <= MAP_RAMP_STATUS_MAX_AGE_S:
        self.map_ramp_apexes = [(self.map_ramp_odo + float(d) - v_ego * age, float(r)) for d, r in status['curves']]
        self.map_ramp_fresh_odo = self.map_ramp_odo
    except (KeyError, TypeError, ValueError):
      pass
    # Steering away from the fork (ATC canceled) means the exit is not taken: drop its ramp curves.
    if (self.map_ramp_fresh_odo is None or self.map_ramp_odo - self.map_ramp_fresh_odo > MAP_RAMP_HOLD_M or
        getattr(self, "atc_paused", False)):
      self.map_ramp_apexes = []
    self.map_ramp_apexes = [(odo, r) for odo, r in self.map_ramp_apexes if odo >= self.map_ramp_odo - MAP_RAMP_PASSED_M]
    enabled = (CS is not None and self.vehicleNaviRampCurveControl and not self.external_navigation_active and
               self.vehicle_navi_tbt_active and bool(getattr(CS, "vehicleNaviCurveRoadAllowed", False)) and
               not self._vehicle_navi_curve_available(CS))
    self.map_ramp_curves = [
      (max(0.0, odo - self.map_ramp_odo), max(self.autoCurveSpeedLowerLimit, curve_speed_for_radius(r) * self.vehicleNaviCurveSpeedFactor))
      for odo, r in self.map_ramp_apexes] if enabled else []
    return self.map_ramp_curves

  def _map_ramp_curve_speed(self):
    speeds = [self.calculate_current_speed(dist, target, self.vehicleNaviCurveControlEnd, self.autoNaviSpeedDecelRate)
              for dist, target in getattr(self, "map_ramp_curves", [])]
    return min(speeds) if speeds else 250.0

  def _atc_ramp_fork_speed(self, sm, x_turn_info, x_dist_to_turn, approach_kph, *, highway=False):
    """Speed at a freeway fork that still reaches the exit ramp's curve target, from stock-navi 0x098 ramp curves.

    A gentle ramp keeps the approach speed through the fork, a loop right behind it slows the car before the fork.
    Once known for this maneuver it is kept if the ramp profile drops out, so the target does not jump back to the
    fixed/adaptive fork speed. None when stock navi has no armed ramp curve for this exit (or ramp control is off).

    The ramp profile is only emitted once armed for the TBT exit side, so its curves may also lie before the TBT
    point: the stock 0x2A3 distance counts to the gore, ~150 m past where the deceleration lane and the 0x098
    profile start (0000035d s139: armed at 430 m, controlling 84 km/h curve 250 m before the TBT point).
    Such a curve sets the fork speed to its own target.
    """
    prev = self.atc_ramp_fork
    if prev is None or prev[0] != x_turn_info or x_dist_to_turn <= 0 or x_dist_to_turn > prev[1] + 50.0:
      prev = self.atc_ramp_fork = [x_turn_info, x_dist_to_turn, None]
    prev[1] = x_dist_to_turn
    CS = sm["carState"]
    curve_dist = max(0.0, float(getattr(CS, "vehicleNaviCurveDistance", 0.0)))
    curve_speed = float(getattr(CS, "vehicleNaviCurveSpeed", 0.0))
    is_ramp_curve = bool(getattr(CS, "vehicleNaviCurveIsRamp", False))
    # On an IC/JC ramp link (not on the mainline highway), or on an active stock-navi route (routeState==1),
    # stock navi publishes the route's own upcoming curve on path 8 (vehicleNaviCurveIsRamp=False). When that curve
    # lies past the fork, use it for the fork speed just like armed path-9 ramp curves under MPP/CarPlay TBT.
    route_active_curve = bool(getattr(CS, "vehicleNaviCurveRouteActive", False))
    upcoming_path8_curve = ((not highway or route_active_curve) and not is_ramp_curve and
                            curve_speed > 0.0 and curve_dist > x_dist_to_turn)
    if (self.vehicle_navi_tbt_active and x_dist_to_turn > 0 and (is_ramp_curve or upcoming_path8_curve) and
        self._vehicle_navi_curve_enabled(CS)):
      target = max(self.autoCurveSpeedLowerLimit, curve_speed * self.vehicleNaviCurveSpeedFactor)
      at_fork = self.calculate_current_speed(max(0.0, curve_dist - x_dist_to_turn), target,
                                             self.vehicleNaviCurveControlEnd, self.autoNaviSpeedDecelRate)
      prev[2] = min(max(approach_kph, target), at_fork)
    elif self.vehicle_navi_tbt_active and x_dist_to_turn > 0 and getattr(self, "map_ramp_curves", []):
      # No stock ramp profile: the Mapbox ramp curves (link roads on the route through this fork) stand in.
      targets = [target for _, target in self.map_ramp_curves]
      at_fork = min(self.calculate_current_speed(max(0.0, dist - x_dist_to_turn), target,
                                                 self.vehicleNaviCurveControlEnd, self.autoNaviSpeedDecelRate)
                    for dist, target in self.map_ramp_curves)
      prev[2] = min(max(approach_kph, min(targets)), at_fork)
    return prev[2]

  def _atc_confirmed_exit_taper(self, CS, x_turn_info, tbt_distance):
    if (not getattr(CS, "canValid", False) or x_turn_info not in (3, 4) or
        not getattr(CS, "vehicleNaviCurveIsRamp", False) or not self._vehicle_navi_curve_enabled(CS) or
        getattr(CS, "vehicleNaviJunctionType", 0) != 1 or
        getattr(CS, "vehicleNaviJunctionSide", 0) != x_turn_info - 2):
      return False
    taper_dist = CS.vehicleNaviJunctionDistance
    if not (0 <= tbt_distance - taper_dist <= ATC_EXIT_TAPER_TBT_MAX_GAP_M and
            0 <= taper_dist < CS.vehicleNaviCurveDistance):
      return False
    lane, count, exit_lane = CS.vehicleNaviCurrentLane, CS.vehicleNaviLaneCount, CS.vehicleNaviJunctionLane
    if not 1 <= lane <= count < 15:
      return False
    if x_turn_info == 3:
      return lane <= 2 and exit_lane == 1
    return exit_lane in (count, count + 1) and exit_lane - lane <= 1

  def _atc_keep_left_mainline(self, CS, x_turn_info, x_dist_to_turn, on_mainline):
    """Freeway fork left while stock navi reports the diverging road on the right, near this TBT point.

    The route then simply stays on the mainline; only a ramp would need the fork slowdown (ramp curves keep their
    own curve slowing). Only on the freeway mainline itself: a split on an IC/JC ramp (000003d0 21:00:56) keeps it. Latched for this guidance so a later unknown junction side does not brake at the gore.
    """
    latch = getattr(self, "atc_keep_mainline", None)
    if latch is None or latch[0] != x_turn_info or x_dist_to_turn <= 0 or x_dist_to_turn > latch[1] + 50.0:
      latch = self.atc_keep_mainline = [x_turn_info, x_dist_to_turn, False]
    latch[1] = x_dist_to_turn
    if x_turn_info != 3 or not on_mainline or not getattr(CS, "canValid", False):
      latch[2] = False
      return False
    jtype = getattr(CS, "vehicleNaviJunctionType", 0)
    jside = getattr(CS, "vehicleNaviJunctionSide", 0)
    if jtype == 1 and jside == 1:
      latch[2] = False  # the diverging road turned out to be on our side
    elif (not latch[2] and jtype == 1 and jside == 2 and not getattr(CS, "vehicleNaviCurveIsRamp", False) and
          0 <= x_dist_to_turn - getattr(CS, "vehicleNaviJunctionDistance", -1e9) <= ATC_EXIT_TAPER_TBT_MAX_GAP_M):
      latch[2] = True
    return latch[2]

  def update_auto_turn(self, v_ego_kph, sm, x_turn_info, x_dist_to_turn, check_steer=False, *, highway=False,
                       controlled_access=None):
    use_stock_settings = self._use_vehicle_navi_atc_settings()
    turn_speed = self.vehicleNaviAtcTurnSpeed if use_stock_settings else self.autoTurnControlSpeedTurn
    turn_end = self.vehicleNaviAtcTurnEnd if use_stock_settings else self.autoTurnControlTurnEnd
    map_change = self.vehicleNaviAtcMapChange if use_stock_settings else self.autoTurnMapChange
    road_speed = self.nRoadLimitSpeed
    fork_speed = road_speed
    controlled_access = highway if controlled_access is None else (controlled_access or highway)
    highway_speed = (getattr(self, "vehicleNaviAtcHighwaySpeed", 0) if use_stock_settings
                     else getattr(self, "autoTurnControlHighwaySpeed", 0))
    ramp_fork_speed = None
    if controlled_access and x_turn_info in (1, 2, 3, 4) and check_steer:
      approach, _ = self._atc_approach_speed(x_turn_info, x_dist_to_turn, v_ego_kph, True)
      ramp_fork_speed = self._atc_ramp_fork_speed(sm, x_turn_info, x_dist_to_turn, approach, highway=highway)
    if ramp_fork_speed is not None:
      turn_speed = fork_speed = ramp_fork_speed
    elif highway and highway_speed > 0:
      turn_speed = fork_speed = highway_speed
    elif controlled_access and x_turn_info in (1, 2, 3, 4):
      approach, main_limit = self._atc_approach_speed(x_turn_info, x_dist_to_turn, v_ego_kph, check_steer)
      floor = max(ATC_ADAPTIVE_MIN_KPH, ATC_ADAPTIVE_MAIN_LIMIT_RATIO * main_limit)
      adaptive = max(floor, ATC_ADAPTIVE_KEEP_RATIO * approach)
      disp_type = getattr(self, "vehicle_navi_tbt_display_type", 0)
      is_off_ramp_exit = (
        self.vehicle_navi_tbt_active
        and (disp_type in ATC_OFF_RAMP_DISPLAY_TYPES or (disp_type == 0x2C and x_turn_info in (2, 4)))
      )
      turn_speed = fork_speed = adaptive if is_off_ramp_exit else max(road_speed, adaptive)
    elif x_turn_info in (1, 2) and self.vehicle_navi_tbt_active:
      configured = turn_speed
      if getattr(self, "vehicle_navi_tbt_display_type", 0) in ATC_SLIGHT_TURN_DISPLAY_TYPES:
        turn_speed = max(turn_speed, min(road_speed, ATC_SLIGHT_TURN_MIN_KPH))
      if check_steer:
        approach, _ = self._atc_approach_speed(x_turn_info, x_dist_to_turn, v_ego_kph, True)
        angle = self._atc_city_turn_angle(x_turn_info, x_dist_to_turn)
        if angle is not None:
          turn_speed = max(turn_speed, atc_city_turn_speed(angle, configured, road_speed, approach))
    stop_speed = 1
    tg_speed = 0 if getattr(self, "useHiPass", False) else road_speed
    turn_dist_for_speed = turn_end * turn_speed / 3.6 # 5
    fork_dist_for_speed = turn_end * fork_speed / 3.6 # 5
    stop_dist_for_speed = 5
    start_fork_dist = np.interp(self.nRoadLimitSpeed, [30, 50, 100], [160, 200, 350])
    start_turn_dist = np.interp(self.nTBTNextRoadWidth, [5, 10], [43, 60])
    turn_info_mapping = {
        1: {"type": "turn left", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_fork_dist},
        2: {"type": "turn right", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_fork_dist},
        5: {"type": "straight", "speed": turn_speed, "dist": turn_dist_for_speed, "start": start_turn_dist},
        3: {"type": "fork left", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        4: {"type": "fork right", "speed": fork_speed, "dist": fork_dist_for_speed, "start": start_fork_dist},
        6: {"type": "straight", "speed": tg_speed, "dist": turn_end * tg_speed / 3.6, "start": start_fork_dist},
        7: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
        8: {"type": "straight", "speed": stop_speed, "dist": stop_dist_for_speed, "start": 1000},
    }

    default_mapping = {"type": "none", "speed": 0, "dist": 0, "start": 1000}

    mapping = turn_info_mapping.get(x_turn_info, default_mapping)

    atc_type = mapping["type"]
    atc_speed = mapping["speed"]
    atc_dist = mapping["dist"]
    atc_start_dist = mapping["start"]

    if x_dist_to_turn > atc_start_dist:
      atc_type += " prepare"
      if check_steer:
        self.atc_activate_count = min(0, self.atc_activate_count - 1)
    else:
      if check_steer:
        self.atc_activate_count = max(0, self.atc_activate_count + 1)
      if atc_type in ["turn left", "turn right"] and x_dist_to_turn > start_turn_dist:
        atc_type = "atc left" if atc_type == "turn left" else "atc right"

    if map_change > 0 and check_steer:
      #print(f"x_dist_to_turn: {x_dist_to_turn}, atc_start_dist: {atc_start_dist}")
      #print(f"atc_activate_count: {self.atc_activate_count}")
      if self.atc_activate_count == 2:
        self.carrotCmdIndex += 100
        self.carrotCmd = "DISPLAY";
        self.carrotArg = "MAP";
      elif self.atc_activate_count == -50:
        self.carrotCmdIndex += 100
        self.carrotCmd = "DISPLAY";
        self.carrotArg = "ROAD";

    if check_steer:
      if 0 <= x_dist_to_turn < atc_start_dist and atc_type in ["fork left", "fork right"]:
        if not self.atc_paused:
          steering_pressed = sm["carState"].steeringPressed
          steering_torque = sm["carState"].steeringTorque
          if steering_pressed and steering_torque < 0 and atc_type in ["fork left", "atc left"]:
            self.atc_paused = True
          elif steering_pressed and steering_torque > 0 and atc_type in ["fork right", "atc right"]:
            self.atc_paused = True
      else:
        self.atc_paused = False

      if self.atc_paused:
        atc_type += " canceled"

    atc_desired = 250
    keep_mainline = check_steer and self._atc_keep_left_mainline(sm["carState"], x_turn_info, x_dist_to_turn, highway)
    if atc_speed > 0 and x_dist_to_turn > 0 and not (check_steer and self.atc_paused) and not keep_mainline:
      decel = self.autoNaviSpeedDecelRate
      safe_sec = 2.0
      approach_dist = x_dist_to_turn - atc_dist
      if (check_steer and ramp_fork_speed is not None and
          self._atc_confirmed_exit_taper(sm["carState"], x_turn_info, x_dist_to_turn)):
        # The TBT point is after the exit lane opens. Allow for the speed
        # controller's response time on the confirmed approach to the taper.
        approach_dist -= max(0.0, v_ego_kph / 3.6) * RAMP_TAPER_LEAD_SEC
      atc_desired = min(atc_desired, self.calculate_current_speed(approach_dist, atc_speed, safe_sec, decel))


    return atc_desired, atc_type, atc_speed, atc_dist

  def _vehicle_navi_tbt_label(self, display_type, turn_info):
    lang = getattr(self, "lang", "en")
    if display_type in (0x47, 0x0D) and turn_info == 1:
      labels = {"ko": "좌측 방향", "en": "Slight left", "zh": "向左前方"}
      return labels.get(lang, labels["en"])
    if display_type in (0xA4, 0x11, 0x51, 0x93, 0x95) or (display_type == 0x2C and turn_info in (2, 4)):
      labels = {"ko": "우측 출구", "en": "Right exit", "zh": "右侧出口"}
      return labels.get(lang, labels["en"])
    if display_type == 0xA1:
      labels = {"ko": "고속도로 진입", "en": "Highway entry", "zh": "进入高速"}
      return labels.get(lang, labels["en"])
    by_turn = {
      1: {"ko": "좌회전", "en": "Left turn", "zh": "左转"},
      2: {"ko": "우회전", "en": "Right turn", "zh": "右转"},
      3: {"ko": "좌측 분기", "en": "Left fork", "zh": "左侧分岔"},
      4: {"ko": "우측 분기", "en": "Right fork", "zh": "右侧分岔"},
      6: {"ko": "톨게이트", "en": "Tollgate", "zh": "收费站"},
      7: {"ko": "유턴", "en": "U-turn", "zh": "掉头"},
      8: {"ko": "목적지", "en": "Destination", "zh": "目的地"},
    }
    entry = by_turn.get(int(turn_info))
    return entry.get(lang, entry["en"]) if entry is not None else ""

  @staticmethod
  def _vehicle_navi_tbt_maneuver(display_type, turn_info):
    if display_type in (0x47, 0x0D) and turn_info == 1:
      return "turn", "slight left"
    if display_type in (0xA4, 0x11, 0x51, 0x93, 0x95) or (display_type == 0x2C and turn_info in (2, 4)):
      return "off ramp", "right"
    if display_type == 0xA1:
      return "on ramp", "right"
    return {
      1: ("turn", "left"),
      2: ("turn", "right"),
      3: ("fork", "left"),
      4: ("fork", "right"),
      6: ("notification", "straight"),
      7: ("turn", "uturn"),
      8: ("arrive", "straight"),
    }.get(int(turn_info), ("invalid", ""))

  def _apply_vehicle_navi_tbt(self, CS, delta_dist=0.0):
    self.vehicle_navi_guidance = None
    if (not getattr(self, "vehicleNaviRouteDrive", False) or self.external_navigation_active
        or getattr(self, "mapbox_nav_active", False)
        or self.xTurnInfo >= 0 or getattr(self, "nGoPosDist", 0) > 0 or CS is None):
      self.vehicle_navi_tbt_hold = None
      self.vehicle_navi_tbt_display_type = 0
      if getattr(self, "vehicle_navi_tbt_active", False):
        if not self.external_navigation_active and self.xTurnInfo < 0:
          self.szTBTMainText = ""
        self.vehicle_navi_tbt_active = False
      return
    turn_info = int(getattr(CS, "vehicleNaviTurnInfo", -1))
    turn_dist = float(getattr(CS, "vehicleNaviTurnDistance", 0.0))
    display_type = int(getattr(CS, "vehicleNaviTurnDisplayType", 0))
    horizon_turn = int(getattr(CS, "vehicleNaviTurnSource", 0)) == 2
    if horizon_turn:
      # ADASIS owns its bounded intersection hold and route-reset lifecycle.
      # Never extend an old explicit TBT across this source transition.
      self.vehicle_navi_tbt_hold = None
    now = time.monotonic()

    # Hyundai/Kia 0x2A3 often switches to the next far maneuver (or straight/waypoint) at 0..20 m before the
    # intersection apex, whereas external nav holds turn left/right through -50 m past the turn point.
    # Keep a bounded hold (-35 m / 8 s) for close city turns (1/2) unless route cancels/reroutes/arrives/times out.
    cancel_display_types = (0x00, 0x02, 0x03, 0x08, 0x09)
    hold = getattr(self, "vehicle_navi_tbt_hold", None)
    if hold is not None:
      stock_roundabout_near = turn_info == 10 and display_type in STOCK_ROUNDABOUT_GUIDANCE and turn_dist <= 60.0
      advanced_same_route = (
        display_type not in cancel_display_types and
        (turn_info != hold["turn_info"] or turn_dist > max(45.0, hold["dist_m"] + 40.0))
      )
      if advanced_same_route and not stock_roundabout_near:
        hold["dist_m"] -= max(0.0, float(delta_dist))
        if hold["dist_m"] > -35.0 and now < hold["expires"]:
          self.xTurnInfo = hold["turn_info"]
          self.xDistToTurn = hold["dist_m"]
          self.vehicle_navi_tbt_display_type = hold["display_type"]
          self.szTBTMainText = self._vehicle_navi_tbt_label(hold["display_type"], hold["turn_info"])
          self.vehicle_navi_tbt_active = True
          return
      self.vehicle_navi_tbt_hold = None

    if 1 <= turn_info <= 8 and (turn_dist >= 0.0 or (horizon_turn and turn_info in (1, 2) and -35.0 < turn_dist < 0.0)):
      self.xTurnInfo = turn_info
      self.xDistToTurn = turn_dist
      self.vehicle_navi_tbt_display_type = display_type
      self.szTBTMainText = self._vehicle_navi_tbt_label(display_type, turn_info)
      self.vehicle_navi_tbt_active = True
      if not horizon_turn and turn_info in (1, 2) and turn_dist <= 35.0:
        if (turn_dist <= 0.0 and hold is not None
            and hold["turn_info"] == turn_info and hold["display_type"] == display_type):
          # Do not re-arm dist_m=0 / expires=+8s while CAN stays stuck at 0 m (e.g. CarPlay 66 m 0 m hold in 3a2).
          # Keep counting down from 0 m so switching to a new maneuver afterwards releases immediately.
          hold["dist_m"] = min(0.0, hold["dist_m"]) - max(0.0, float(delta_dist))
          self.vehicle_navi_tbt_hold = hold
        else:
          self.vehicle_navi_tbt_hold = {
            "turn_info": turn_info,
            "display_type": display_type,
            "dist_m": turn_dist,
            "expires": now + 8.0,
          }
    else:
      if getattr(self, "vehicle_navi_tbt_active", False):
        self.szTBTMainText = ""
        self.vehicle_navi_tbt_active = False
      self.vehicle_navi_tbt_display_type = 0
      if turn_info == 9 and turn_dist >= 0.0:
        self.vehicle_navi_guidance = ("continue", "straight", turn_dist, "")
      elif turn_info == 10 and turn_dist >= 0.0 and display_type in ROUNDABOUT_GUIDANCE:
        modifier, labels = ROUNDABOUT_GUIDANCE[display_type]
        self.vehicle_navi_guidance = ("roundabout", modifier, turn_dist, labels.get(self.lang, labels["en"]))

  def update_nav_instruction(self, sm):
    self.mapbox_nav_active = False
    if self._external_route_connected():
      return
    # Mapbox has no next-TBT field here. Never retain an old external turn, or
    # continue a Mapbox turn after its instruction becomes invalid/stale.
    self.xTurnInfo = self.xTurnInfoNext = -1
    self.xDistToTurn = self.xDistToTurnNext = 0
    self.nGoPosDist = self.nGoPosTime = 0
    self.szTBTMainText = ""
    if sm.alive['navInstruction'] and sm.valid['navInstruction']:
      self.mapbox_nav_active = True
      msg_nav = sm['navInstruction']

      self.nGoPosDist = int(msg_nav.distanceRemaining)
      self.nGoPosTime = int(msg_nav.timeRemaining)
      if self.active_kisa_count <= 0 and msg_nav.speedLimit > 0:
        self.nRoadLimitSpeed = max(30, round(msg_nav.speedLimit * CV.MS_TO_KPH))
      self.xDistToTurn = int(msg_nav.maneuverDistance)
      self.szTBTMainText = msg_nav.maneuverPrimaryText
      self.xTurnInfo = -1
      for key, value in nav_type_mapping.items():
        if value[0] == msg_nav.maneuverType and value[1] == msg_nav.maneuverModifier:
          self.xTurnInfo = value[2]
          break

      self.debugText = f"{self.nRoadLimitSpeed if self.is_metric else self.nRoadLimitSpeed * CV.KPH_TO_MPH:.0f},{msg_nav.maneuverType},{msg_nav.maneuverModifier} "
      #print(msg_nav)
      #print(f"navInstruction: {self.xTurnInfo}, {self.xDistToTurn}, {self.szTBTMainText}")

  def update_kisa(self, data):
    if self._external_route_connected():
      return
    self.active_kisa_count = 100
    if "kisawazecurrentspd" in data:
      pass
    if "kisawazeroadspdlimit" in data:
      road_limit_speed = data["kisawazeroadspdlimit"]
      if road_limit_speed > 0:
        print(f"kisawazeroadspdlimit: {road_limit_speed} km/h")
        if not self.is_metric:
          road_limit_speed *= CV.MPH_TO_KPH
        self.nRoadLimitSpeed = road_limit_speed
    if "kisawazealert" in data:
      pass
    if "kisawazeendalert" in data:
      pass
    if "kisawazeroadname" in data:
      print(f"kisawazeroadname: {data['kisawazeroadname']}")
      self.szPosRoadName = data["kisawazeroadname"]
    if "kisawazereportid" in data and "kisawazealertdist" in data:
      id_str = data["kisawazereportid"]
      dist_str = data["kisawazealertdist"].lower()
      import re
      match = re.search(r'(\d+)', dist_str)
      distance = int(match.group(1)) if match else 0
      if not self.is_metric:
        distance = int(distance * 0.3048)
      print(f"{id_str}: {distance} m")
      xSpdType = -1
      if 'camera' in id_str:
        xSpdType = 101    # 101: waze speed cam, 100: police
      elif 'police' in id_str:
        xSpdType = 100

      if xSpdType >= 0:
        self.xSpdLimit = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor if self.nRoadLimitSpeed > 0 else 0
        self.xSpdDist = distance
        self.xSpdType = xSpdType

  def update_navi(self, remote_ip, sm, pm, vturn_speed, coords, distances, route_speed, gps_service, *, carrot_navi=_NOT_READ):

    self.debugText = ""
    self._refresh_params()
    if carrot_navi is _NOT_READ:
      carrot_navi_active = self._update_carrot_navi(sm)
    else:
      carrot_navi_active = self._update_carrot_navi(sm, carrot_navi)
    if sm.alive['carState'] and sm.alive['selfdriveState']:
      CS = sm['carState']
      v_ego = CS.vEgo
      v_ego_kph = v_ego * 3.6
      distanceTraveled = sm['selfdriveState'].distanceTraveled
      delta_dist = distanceTraveled - self.totalDistance
      self.totalDistance = distanceTraveled
    else:
      v_ego = v_ego_kph = 0
      delta_dist = 0
      CS = None

    #self.bearing = self.nPosAngle #self._update_gps(v_ego, sm)
    self.bearing = self._update_gps(v_ego, sm, gps_service)

    self.xSpdDist = max(self.xSpdDist - delta_dist, -1000)
    self.xDistToTurn = self.xDistToTurn - delta_dist
    self.xDistToTurnNext = self.xDistToTurnNext - delta_dist
    self.active_count = max(self.active_count - 1, 0)
    self.active_sdi_count = max(self.active_sdi_count - 1, 0)
    self.active_kisa_count = max(self.active_kisa_count - 1, 0)
    if self._external_route_connected():
      # A Carrot session owns its speed and guidance; require fresh Waze data
      # after it disconnects rather than reviving an earlier Waze connection.
      self.active_kisa_count = 0
    navigation_source_changed = self._update_navigation_source()
    if not self.external_navigation_active and CS is not None and CS.speedLimit > 0:
      self.nRoadLimitSpeed = CS.speedLimit
    road_speed_limit_changed = self.nRoadLimitSpeed != self.nRoadLimitSpeed_last
    self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
    if self.active_kisa_count > 0:
      self.active_carrot = 2

    elif self.active_count > 0:
      self.active_carrot = 2 if self.active_sdi_count > 0 else 1
    else:
      self.active_carrot = 0

    limit_speed = 200
    road_limit_valid = not carrot_navi_active or self.carrot_navi_road_limit_valid
    if self.autoRoadSpeedLimitOffset >= 0 and self.active_carrot>=2 and road_limit_valid:
      if self.nRoadLimitSpeed >= 30:
        road_speed_limit_offset = self.autoRoadSpeedLimitOffset
        if not self.is_metric:
          road_speed_limit_offset *= CV.KPH_TO_MPH
        limit_speed = self.nRoadLimitSpeed + road_speed_limit_offset

    if self.active_carrot <= 1:
      self.xSpdType = self.navType = self.xTurnInfo = self.xTurnInfoNext = -1
      self.nSdiType = self.nSdiBlockType = self.nSdiPlusBlockType = -1
      self.nTBTTurnType = self.nTBTTurnTypeNext = -1
      self.roadcate = 8
      self.nGoPosDist = 0
    self.update_nav_instruction(sm)
    self._apply_vehicle_navi_tbt(CS, delta_dist)

    rear_camera_speed, rear_camera_remaining = self._rear_camera_speed(CS, delta_dist)
    rear_camera_speed = self._camera_target_kph(rear_camera_speed, CS)
    if self.xSpdType < 0 or (self.xSpdType not in [100,101] and self.xSpdDist <= 0) or (self.xSpdType in [100,101] and self.xSpdDist < -250):
      self.xSpdType = -1
      self.xSpdDist = self.xSpdLimit = 0
    if self.xTurnInfo < 0 or self.xDistToTurn < -50:
      if self.xDistToTurn > 0:
        self.xDistToTurn = 0
      self.xTurnInfo = -1
      self.xDistToTurnNext = 0
      self.xTurnInfoNext = -1

    sdi_speed = 250
    vehicle_camera_speed = 250
    now = time.monotonic()
    vehicle_speed_camera_active = CS is not None and self._vehicle_speed_camera_enabled(CS)
    self._update_vehicle_bump_passed(CS, sm, delta_dist)
    vehicle_bump_dist = self._effective_vehicle_bump_distance(CS, delta_dist, now)
    vehicle_bump_active = self._speed_bump_control_active(vehicle_bump_dist)
    vehicle_bump_speed = 250
    vehicle_curve_speed = 250
    vehicle_curve_is_ramp = False
    vehicle_school_zone_speed = 250
    vehicle_section_zone_speed = 250
    ### 과속카메라, 사고방지턱
    # Use the configured rate and completion margin directly. Fixed extra lead
    # and rate scaling change existing camera/bump settings on every platform.
    legacy_sdi_active = (self._external_sdi_active() and
                         (self.xSpdType != 22 or self._speed_bump_control_active(self.xSpdDist)))
    if legacy_sdi_active:
      safe_sec = self.autoNaviSpeedBumpTime if self.xSpdType == 22 else self.autoNaviSpeedCtrlEnd
      sdi_limit = self.xSpdLimit if self.xSpdType == 22 else self._camera_target_kph(self.xSpdLimit, CS)
      sdi_speed = min(sdi_speed, self.calculate_current_speed(self.xSpdDist,
                                                            sdi_limit, safe_sec, self.autoNaviSpeedDecelRate))
      self.active_carrot = 5 if self.xSpdType == 22 else 3
      if self.xSpdType == 4 or (self.xSpdType in [100, 101] and self.xSpdDist <= 0):
        sdi_speed = sdi_limit
        self.active_carrot = 4
    if vehicle_speed_camera_active:
      vehicle_camera_speed = self.calculate_current_speed(CS.speedLimitDistance,
                                                          self._camera_target_kph(CS.speedLimit * self.autoNaviSpeedSafetyFactor, CS),
                                                          self.vehicleNaviSpeedCtrlEnd,
                                                          self.autoNaviSpeedDecelRate)
      #self.active_carrot = 6

    if vehicle_bump_active:
      vehicle_bump_speed = self.calculate_current_speed(vehicle_bump_dist,
                                                        self.autoNaviSpeedBumpSpeed,
                                                        self.autoNaviSpeedBumpTime,
                                                        self.autoNaviSpeedDecelRate)
      self.active_carrot = 5

    self._update_map_ramp_curves(CS, v_ego)
    if CS is not None:
      vehicle_curve_speed = self._vehicle_navi_curve_speed(CS)
      vehicle_curve_is_ramp = bool(getattr(CS, "vehicleNaviCurveIsRamp", False))
      map_ramp_speed = self._map_ramp_curve_speed()
      if map_ramp_speed < vehicle_curve_speed:
        vehicle_curve_speed, vehicle_curve_is_ramp = map_ramp_speed, True
      if vehicle_curve_speed < 250:
        self.active_carrot = 6
      vehicle_school_zone_speed = self._vehicle_school_zone_speed(CS)
      if vehicle_school_zone_speed < 250:
        self.active_carrot = 6
      if self._vehicle_section_zone_enabled(CS):
        vehicle_section_zone_speed = self._camera_target_kph(CS.vehicleNaviSpeed * self.autoNaviSpeedSafetyFactor, CS)
        self.active_carrot = 4

    #print(f"sdi_speed: {sdi_speed}, vehicle_speed_camera_active: {vehicle_speed_camera_active}, xSpdType: {self.xSpdType}, xSpdDist: {self.xSpdDist}, active_carrot: {self.active_carrot}, v_ego_kph: {v_ego_kph}, nRoadLimitSpeed: {self.nRoadLimitSpeed}")
    ### TBT 속도제어
    now = time.monotonic()
    if self.carrot_navi_active:
      atc_highway = navi_motorway(sm, now) is True
    elif self._external_route_connected():
      atc_highway = (self.legacy_atc_highway_time > 0
                     and 0 <= now - self.legacy_atc_highway_time <= ROAD_TIMEOUT)
    else:
      atc_highway = sm.valid['carState'] and getattr(CS, "vehicleNaviControlledAccessRoad", False)
    # Stock navi also knows when the car is on an IC/JC ramp (LinkClass 2/3), where forks carry ramp speed signs.
    atc_controlled_access = bool(atc_highway or (self.vehicle_navi_tbt_active and sm.valid['carState'] and
                                                 getattr(CS, "vehicleNaviCurveRoadAllowed", False)))
    atc_desired, self.atcType, self.atcSpeed, self.atcDist = self.update_auto_turn(
      v_ego * 3.6, sm, self.xTurnInfo, self.xDistToTurn, True, highway=atc_highway,
      controlled_access=atc_controlled_access)
    atc_desired_next, _, _, _ = self.update_auto_turn(
      v_ego * 3.6, sm, self.xTurnInfoNext, self.xDistToTurnNext, False, highway=atc_highway,
      controlled_access=atc_controlled_access)

    if self.nSdiType  >= 0: # or self.active_carrot > 0:
      pass
      # self.debugText = (
      #   f"Atc:{atc_desired:.1f}," +
      #   f"{self.xTurnInfo}:{self.xDistToTurn:.1f}, " +
      #   f"I({self.nTBTNextRoadWidth},{self.roadcate}) " +
      #   f"Atc2:{atc_desired_next:.1f}," +
      #   f"{self.xTurnInfoNext},{self.xDistToTurnNext:.1f}"
      # )
      #self.debugText = "" #f" {self.nSdiType}/{self.nSdiSpeedLimit}/{self.nSdiDist},BLOCK:{self.nSdiBlockType}/{self.nSdiBlockSpeed}/{self.nSdiBlockDist}, PLUS:{self.nSdiPlusType}/{self.nSdiPlusSpeedLimit}/{self.nSdiPlusDist}"
    #elif self.nGoPosDist > 0 and self.active_carrot > 1:
    #  self.debugText = " 목적지:{:.1f}km/{:.1f}분 남음".format(self.nGoPosDist/1000., self.nGoPosTime / 60)
    else:
      #self.debugText = ""
      pass

    atc_mode = self.vehicleNaviAtcMode if self._use_vehicle_navi_atc_settings() else self.autoTurnControl
    if atc_mode not in [2, 3]:    # auto turn speed control
      atc_desired = atc_desired_next = 250

    if atc_mode not in [1, 2]:    # auto turn control
      self.atcType = "none"


    bump_target = (sdi_speed, "bump") if legacy_sdi_active and self.xSpdType == 22 else (vehicle_bump_speed, "hda_bump")
    rear_camera_holding = rear_camera_speed < 250 and rear_camera_speed <= sdi_speed
    sdi_speed = min(sdi_speed, rear_camera_speed)
    if rear_camera_holding:
      self.active_carrot = 3
    sdi_source = ("cam" if rear_camera_holding else "bump" if self.xSpdType == 22 else "section" if self.xSpdType == 4 else
                  "police" if self.xSpdType == 100 else
                  "waze" if self.xSpdType == 101 else "cam")
    atc_source = "hda_atc" if self.vehicle_navi_tbt_active else "atc"
    speed_n_sources = [
      (atc_desired, atc_source),
      (atc_desired_next, "atc2"),
      (sdi_speed, sdi_source),
      (vehicle_section_zone_speed, "hda_section"),
      (vehicle_camera_speed, "hda"),
      (vehicle_bump_speed, "hda_bump"),
      (vehicle_curve_speed, "hda_ramp" if vehicle_curve_is_ramp else "hda_curve"),
      (vehicle_school_zone_speed, "school"),
      (limit_speed, "road"),
    ]
    if self.turnSpeedControlMode in [1,2]:
      speed_n_sources.append((max(abs(vturn_speed), self.autoCurveSpeedLowerLimit), "vturn"))

    route_speed = max(route_speed * self.mapTurnSpeedFactor, self.autoCurveSpeedLowerLimit)
    if self.turnSpeedControlMode == 2:
      if -500 < self.xDistToTurn < 500:
        speed_n_sources.append((route_speed, "route"))
    elif self.turnSpeedControlMode in [3, 4]:
      speed_n_sources.append((route_speed, "route"))
      #speed_n_sources.append((self.calculate_current_speed(dist, speed * self.mapTurnSpeedFactor, 0, 1.2), "route"))

    desired_speed, source = min(speed_n_sources, key=lambda x: x[0])

    if CS is not None:
      desired_speed, source = self._apply_navigation_speed_overrides(
        CS, desired_speed, source, v_ego_kph, road_speed_limit_changed, bump_target,
      )

      self.debugText += f"route={route_speed:.1f}"#f"desired={desired_speed:.1f},{source},g={self.gas_override_speed:.0f}"

    left_spd_sec = 100
    left_tbt_sec = 100
    speed_countdown_rearmed = False
    turn_countdown_rearmed = False
    if self.autoNaviCountDownMode > 0:
      speed_countdown_distance = self._speed_countdown_distance(CS)
      left_spd_sec, self.speed_countdown_distance_last, speed_countdown_rearmed = self._countdown_channel(
        speed_countdown_distance, self.speed_countdown_distance_last, self.left_spd_sec, v_ego,
      )
      left_tbt_sec, self.turn_countdown_distance_last, turn_countdown_rearmed = self._countdown_channel(
        self.xDistToTurn, self.turn_countdown_distance_last, self.left_tbt_sec, v_ego,
      )
    else:
      self.speed_countdown_distance_last = 0.0
      self.turn_countdown_distance_last = 0.0

    self.left_spd_sec = left_spd_sec
    self.left_tbt_sec = left_tbt_sec

    left_sec = 100 if navigation_source_changed or speed_countdown_rearmed or turn_countdown_rearmed else min(left_spd_sec, left_tbt_sec)
    self._update_countdown_alert(left_sec, source, v_ego_kph)

    self._update_cmd()
    msg = messaging.new_message('carrotMan')
    msg.valid = True
    msg.carrotMan.activeCarrot = self.active_carrot
    msg.carrotMan.externalRouteActive = self._external_route_connected()
    msg.carrotMan.externalNavigationConnected = self.external_navigation_active
    msg.carrotMan.nRoadLimitSpeed = int(self.nRoadLimitSpeed)
    msg.carrotMan.remote = remote_ip
    msg.carrotMan.xSpdType = int(self.xSpdType)
    msg.carrotMan.xSpdLimit = int(self.xSpdLimit)
    msg.carrotMan.xSpdDist = int(self.xSpdDist)
    # xSpdLimit includes the user's control margin. Never present it as the posted limit.
    if self.xSpdType in (0, 1, 7, 8, 75, 76) and self.xSpdDist > 0 and 0 < self.nSdiSpeedLimit <= 300:
      msg.carrotMan.xSpdPostedKph = int(self.nSdiSpeedLimit)
    msg.carrotMan.xSpdCountDown = int(left_spd_sec)
    msg.carrotMan.xTurnInfo = int(self.xTurnInfo)
    msg.carrotMan.xDistToTurn = int(self.xDistToTurn)
    msg.carrotMan.xTurnCountDown = int(left_tbt_sec)
    msg.carrotMan.atcType = self.atcType
    msg.carrotMan.vehicleNaviAtcActive = self.vehicle_navi_tbt_active
    msg.carrotMan.vTurnSpeed = int(vturn_speed)
    msg.carrotMan.szPosRoadName = f"{self.szPosRoadName} {self.debugText}".strip()
    msg.carrotMan.szTBTMainText = self.szTBTMainText
    msg.carrotMan.desiredSpeed = int(desired_speed)
    msg.carrotMan.desiredSource = source
    vehicle_navi_active, vehicle_navi_speed, vehicle_navi_section_active = self._vehicle_navigation_display(CS)
    msg.carrotMan.vehicleNaviActive = vehicle_navi_active
    msg.carrotMan.vehicleNaviSpeed = vehicle_navi_speed
    msg.carrotMan.vehicleNaviSectionActive = vehicle_navi_section_active
    msg.carrotMan.vehicleNaviAvailable = bool(getattr(CS, "vehicleNaviAvailable", False))
    vehicle_navi_curve_display = self._vehicle_navi_curve_display_speed(CS)
    jtype, jside, jdist = self._vehicle_navi_junction_display(CS)
    msg.carrotMan.vehicleNaviCurveCurrentSpeed = vehicle_navi_curve_display
    msg.carrotMan.vehicleNaviCurveIsRamp = bool(vehicle_navi_curve_display > 0.0 and CS is not None and getattr(CS, "vehicleNaviCurveIsRamp", False))
    msg.carrotMan.vehicleNaviJunctionType = jtype
    msg.carrotMan.vehicleNaviJunctionSide = jside
    msg.carrotMan.vehicleNaviJunctionDistance = jdist
    msg.carrotMan.carrotCmdIndex = int(self.carrotCmdIndex)
    msg.carrotMan.carrotCmd = self.carrotCmd
    msg.carrotMan.carrotArg = self.carrotArg
    msg.carrotMan.trafficState = self.traffic_state

    msg.carrotMan.xPosSpeed = float(v_ego_kph) #float(self.nPosSpeed)
    msg.carrotMan.xPosAngle = float(self.bearing)
    msg.carrotMan.xPosLat = float(self.vpPosPointLat)
    msg.carrotMan.positionFixMonoTime = max(0, int(self.last_calculate_gps_time * 1e9))
    msg.carrotMan.positionSource = getattr(self, 'position_source', 'none')
    msg.carrotMan.positionHeadingValid = getattr(self, 'position_heading_valid', False)
    msg.carrotMan.positionMonoTime = max(0, int(self.position_mono_time * 1e9))
    msg.carrotMan.xPosLon = float(self.vpPosPointLon)

    msg.carrotMan.nGoPosDist = self.nGoPosDist
    msg.carrotMan.nGoPosTime = self.nGoPosTime
    msg.carrotMan.szSdiDescr = self._get_sdi_descr(-1 if self.nSdiType == 0 and self.nSdiDist == 0 else self.nSdiType)
    if rear_camera_holding and source == "cam":
      label = {"ko": "후면단속 속도 유지", "en": "Rear camera speed hold", "zh": "后向测速限速保持"}.get(self.lang, "Rear camera speed hold")
      msg.carrotMan.szSdiDescr = f"{label} {math.ceil(rear_camera_remaining)}m"

    #coords_str = ";".join([f"{x},{y}" for x, y in coords])
    coords_str = ";".join([f"{x:.2f},{y:.2f},{d:.2f}" for (x, y), d in zip(coords, distances, strict=False)])
    msg.carrotMan.naviPaths = coords_str

    msg.carrotMan.leftSec = int(self.carrot_left_sec)
    pm.send('carrotMan', msg)

    inst = messaging.new_message('navInstructionCarrot', valid=False)
    if self.external_navigation_active and self.active_carrot > 1 and self.active_kisa_count <= 0:
      inst.valid = True

      instruction = inst.navInstructionCarrot
      instruction.distanceRemaining = self.nGoPosDist
      instruction.timeRemaining = self.nGoPosTime
      instruction.speedLimit = self.nRoadLimitSpeed / 3.6 if self.nRoadLimitSpeed > 0 else 0
      instruction.maneuverDistance = float(self.nTBTDist)
      instruction.maneuverSecondaryText = self.szNearDirName
      if self.szFarDirName and len(self.szFarDirName):
        instruction.maneuverSecondaryText += "[{}]".format(self.szFarDirName)
      instruction.maneuverPrimaryText = self.szTBTMainText
      instruction.timeRemainingTypical = self.nGoPosTime

      navType, navModifier, xTurnInfo1 = "invalid", "", -1
      if self.nTBTTurnType in nav_type_mapping:
        navType, navModifier, xTurnInfo1 = nav_type_mapping[self.nTBTTurnType]
      navTypeNext, navModifierNext, xTurnInfoNext = "invalid", "", -1
      if self.nTBTTurnTypeNext in nav_type_mapping:
        navTypeNext, navModifierNext, xTurnInfoNext = nav_type_mapping[self.nTBTTurnTypeNext]

      instruction.maneuverType = navType
      instruction.maneuverModifier = navModifier

      maneuvers = []
      if self.nTBTTurnType >= 0:
        maneuver = {}
        maneuver['distance'] = float(self.xDistToTurn)
        maneuver['type'] = navType
        maneuver['modifier'] = navModifier
        maneuvers.append(maneuver)
        if self.nTBTDistNext >= self.nTBTDist:
          maneuver = {}
          maneuver['distance'] = float(self.nTBTDistNext)
          maneuver['type'] = navTypeNext
          maneuver['modifier'] = navModifierNext
          maneuvers.append(maneuver)

      instruction.allManeuvers = maneuvers
    elif getattr(self, "vehicle_navi_tbt_active", False) and self.xTurnInfo > 0:
      navType, navModifier = self._vehicle_navi_tbt_maneuver(
        getattr(self, "vehicle_navi_tbt_display_type", 0), self.xTurnInfo,
      )
      if navType != "invalid":
        inst.valid = True
        instruction = inst.navInstructionCarrot
        instruction.speedLimit = self.nRoadLimitSpeed / 3.6 if self.nRoadLimitSpeed > 0 else 0
        instruction.maneuverDistance = float(max(0.0, self.xDistToTurn))
        instruction.maneuverPrimaryText = self.szTBTMainText
        instruction.maneuverType = navType
        instruction.maneuverModifier = navModifier
        instruction.allManeuvers = [{
          'distance': float(max(0.0, self.xDistToTurn)),
          'type': navType,
          'modifier': navModifier,
        }]
    elif self.vehicle_navi_guidance is not None:
      inst.valid = True
      instruction = inst.navInstructionCarrot
      instruction.speedLimit = self.nRoadLimitSpeed / 3.6 if self.nRoadLimitSpeed > 0 else 0
      nav_type, modifier, distance, label = self.vehicle_navi_guidance
      instruction.maneuverDistance = distance
      instruction.maneuverType = nav_type
      instruction.maneuverModifier = modifier
      instruction.maneuverPrimaryText = label
      instruction.allManeuvers = [{
        'distance': distance,
        'type': nav_type,
        'modifier': modifier,
      }]
    elif not self._external_route_connected() and sm.alive['navInstruction'] and sm.valid['navInstruction']:
      inst.valid = True
      inst.navInstructionCarrot = sm['navInstruction']
      if self.active_kisa_count > 0:
        inst.navInstructionCarrot.speedLimit = self.nRoadLimitSpeed / 3.6 if self.nRoadLimitSpeed > 0 else 0

    pm.send('navInstructionCarrot', inst)

  def set_time(self, epoch_time):
    if epoch_time is None or isinstance(epoch_time, bool):
      return
    try:
      epoch = int(epoch_time)
      target = datetime.fromtimestamp(epoch, UTC).replace(tzinfo=None)
    except (TypeError, ValueError, OverflowError, OSError):
      return
    if not MIN_DATE <= target < MAX_DATE or abs(time.time() - epoch) < 10:
      return

    try:
      subprocess.run(["date", "-s", f"@{epoch}"], check=True)
    except (OSError, subprocess.CalledProcessError):
      print("timed.failed_setting_time")

  def update(self, json):
    def _i(v, default=0):
      return default if v is None else int(v)
    def _f(v, default=0.0):
      return default if v is None else float(v)  
    def _s(v, default=""):
      return default if v is None else str(v)  
    if json is None:
      return
    if "carrotIndex" in json:
      self.carrotIndex = int(json.get("carrotIndex") or self.carrotIndex + 1)

    if not PC:
      # A border crossing changes local time even with a perfectly synchronized clock.
      periodic = self.carrotIndex % 60 == 0
      timezone = json.get("timezone")
      if isinstance(timezone, str):
        timezone = timezone.strip()
        if timezone and (periodic or timezone != self._last_app_timezone):
          self._last_app_timezone = timezone
          apply_timezone(timezone, "app", self.params)
      if periodic:
        self.set_time(json.get("epochTime"))

    if "carrotCmd" in json:
      #print(json.get("carrotCmd"), json.get("carrotArg"))
      self.carrotCmdIndex = self.carrotIndex
      self.carrotCmd = json.get("carrotCmd")
      self.carrotArg = json.get("carrotArg")
      print(f"carrotCmd = {self.carrotCmd}, {self.carrotArg}")

    self.active_count = 80
    now = time.monotonic()

    if "goalPosX" in json:
      gx = json.get("goalPosX")
      gy = json.get("goalPosY")
      if gx is not None and gy is not None:
        self.goalPosX = float(json.get("goalPosX", self.goalPosX))
        self.goalPosY = float(json.get("goalPosY", self.goalPosY))
        self.szGoalName = json.get("szGoalName", self.szGoalName)

    if "nRoadLimitSpeed" in json:
      #print(json)
      self.active_sdi_count = self.active_sdi_count_max
      ### roadLimitSpeed
      nRoadLimitSpeed = int(json.get("nRoadLimitSpeed", 20))
      if nRoadLimitSpeed > 0:
        if nRoadLimitSpeed > 200:
          nRoadLimitSpeed = (nRoadLimitSpeed - 20) / 10
        elif nRoadLimitSpeed == 120:
          nRoadLimitSpeed = 115 # 120 -> 115 fix bug
      else:
        nRoadLimitSpeed = 30
      #self.nRoadLimitSpeed = nRoadLimitSpeed
      if self.nRoadLimitSpeed != nRoadLimitSpeed:
        self.nRoadLimitSpeed_counter += 1
        if self.nRoadLimitSpeed_counter > 5:
          self.nRoadLimitSpeed = nRoadLimitSpeed
      else:
        self.nRoadLimitSpeed_counter = 0

      ### SDI
      self.nSdiType = _i(json.get("nSdiType"), -1)
      self.nSdiSpeedLimit = _i(json.get("nSdiSpeedLimit"), 0)
      self.nSdiSection = _i(json.get("nSdiSection"), -1)
      self.nSdiDist = _i(json.get("nSdiDist"), -1)
      self.nSdiBlockType = _i(json.get("nSdiBlockType"), -1)
      self.nSdiBlockSpeed = _i(json.get("nSdiBlockSpeed"), 0)
      self.nSdiBlockDist = _i(json.get("nSdiBlockDist"), 0)

      self.nSdiPlusType = _i(json.get("nSdiPlusType"), -1)
      self.nSdiPlusSpeedLimit = _i(json.get("nSdiPlusSpeedLimit"), 0)
      self.nSdiPlusDist = _i(json.get("nSdiPlusDist"), 0)
      self.nSdiPlusBlockType = _i(json.get("nSdiPlusBlockType"), -1)
      self.nSdiPlusBlockSpeed = _i(json.get("nSdiPlusBlockSpeed"), 0)
      self.nSdiPlusBlockDist = _i(json.get("nSdiPlusBlockDist"), 0)
      self.roadcate = _i(json.get("roadcate"), 0)
      self.legacy_atc_highway_time = now if _i(json.get("roadcate"), 8) in (0, 1) else 0.0

      ## GuidePoint
      self.nTBTDist = int(json.get("nTBTDist", 0))
      self.nTBTTurnType = int(json.get("nTBTTurnType", -1))
      self.szTBTMainText = _s(json.get("szTBTMainText"))
      self.szNearDirName = _s(json.get("szNearDirName"))
      self.szFarDirName = _s(json.get("szFarDirName"))

      self.nTBTNextRoadWidth = int(json.get("nTBTNextRoadWidth", 0))
      self.nTBTDistNext = int(json.get("nTBTDistNext", 0))
      self.nTBTTurnTypeNext = int(json.get("nTBTTurnTypeNext", -1))
      self.szTBTMainTextNext = json.get("szTBTMainText", "")

      self.nGoPosDist = int(json.get("nGoPosDist", 0))
      self.nGoPosTime = int(json.get("nGoPosTime", 0))
      self.szPosRoadName = _s(json.get("szPosRoadName"))
      if self.szPosRoadName == "null":
        self.szPosRoadName = ""

      self.vpPosPointLatNavi = float(json.get("vpPosPointLat", 0.0))
      self.vpPosPointLonNavi = float(json.get("vpPosPointLon", 0.0))
      if self.vpPosPointLatNavi != 0.0:
        self.last_update_gps_time_navi = self.last_calculate_gps_time = now
        self.nPosAngle = float(json.get("nPosAngle", self.nPosAngle))
        self._gps_sources().put('external_navi', self.vpPosPointLatNavi, self.vpPosPointLonNavi,
                                _f(json.get('nPosAngle'), math.nan), _f(json.get('nPosSpeed'), 0) / 3.6, now)
      else:
        self._gps_sources().remove('external_navi')

      self.nPosSpeed = float(json.get("nPosSpeed", self.nPosSpeed))
      self._update_tbt()
      self._update_sdi()
      print(
        f"sdi = {self.nSdiType}, {self.nSdiSpeedLimit}, {self.nSdiPlusType}, " +
        f"tbt = {self.nTBTTurnType}, {self.nTBTDist}, " +
        f"next = {self.nTBTTurnTypeNext}, {self.nTBTDistNext}"
      )
      #print(json)
    else:
      #print(json)
      pass

    # Keep phone fixes while navigation has priority. A handover never renews
    # a receipt timestamp; a disconnected phone expires after three seconds.
    if "latitude" in json:
      self.phone_latitude = _f(json.get("latitude"), math.nan)
      self.phone_longitude = _f(json.get("longitude"), math.nan)
      self.nPosAnglePhone = _f(json.get("heading"), math.nan)
      self.phone_gps_accuracy = _f(json.get("accuracy"), math.nan)
      if math.isfinite(self.phone_gps_accuracy) and 0 <= self.phone_gps_accuracy <= 30:
        self.last_update_gps_time_phone = now
        self._gps_sources().put('phone', self.phone_latitude, self.phone_longitude, self.nPosAnglePhone,
                                _f(json.get('gps_speed'), 0) / 3.6, now)
      else:
        self._gps_sources().remove('phone')


import traceback

def main():
  print("CarrotManager Started")
  #print("Carrot GitBranch = {}, {}".format(Params().get("GitBranch"), Params().get("GitCommitDate")))
  # 延迟导入，避免与 carrot_man 中导入 CarrotServ 的循环依赖
  from openpilot.selfdrive.carrot.carrot_man import CarrotMan
  carrot_man = CarrotMan()

  print(f"CarrotMan {carrot_man}")
  threading.Thread(target=carrot_man.kisa_app_thread).start()
  while True:
    try:
      carrot_man.carrot_man_thread()
    except Exception as e:
      print(f"carrot_man error...: {e}")
      traceback.print_exc()
      time.sleep(10)


if __name__ == "__main__":
  main()
