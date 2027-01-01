from collections import deque
import copy
import math
import numpy as np
import ast

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs, DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.carlog import carlog
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.casper_scc import CasperSccMonitor
from opendbc.car.hyundai.navi_carnival import ADDRESSES_5W, DBC_5W, STANDARD_PROFILES, CarnivalNavi
from opendbc.car.hyundai.navi_speedcam import SpeedcamPolicy
from opendbc.car.hyundai.navi_turn import NaviTurn
from opendbc.car.hyundai.section_average import SectionAverage
from opendbc.car.hyundai.steering_touch import HyundaiSteeringTouch
from opendbc.car.hyundai.rear_gap import tbt_bsd_inputs
from opendbc.car.hyundai.canfd_signals import SteeringRateSign, fresh_values, front_bsd, ev4_lane_position
from opendbc.car.hyundai.lane_line_time import lane_line_time
from opendbc.car.hyundai.vehicle_gps import VehicleGPS, register_vehicle_gps
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams, CAMERA_SCC_CAR, HyundaiExtFlags, \
                                       HyundaiSafetyFlags, EV_MODE_ACTIVE_VALUES, EV_MODE_STATUS_ADDR, EV_MODE_STATUS_DLC, EV_MODE_STATUS_MSG, \
                                       EV_MODE_STATUS_SIGNAL
from opendbc.car.interfaces import CarStateBase
from opendbc.car.hyundai.values import get_pedal_interceptor_params
from opendbc.car.pedal_interceptor import (PEDAL_INTERCEPTOR_BUS,
                                         PEDAL_INTERCEPTOR_RX_FREQUENCY, PedalInterceptorState)

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

from datetime import UTC, datetime, timedelta, timezone
from zoneinfo import ZoneInfo, ZoneInfoNotFoundError


ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
VEHICLE_SPEED_CAMERA_PARAM_UPDATE_FRAMES = round(1.0 / DT_CTRL)
VEHICLE_NAVI_MAX_EVENT_DISTANCE = 2500.0
VEHICLE_NAVI_PASSED_EVENT_DISTANCE = 30.0
VEHICLE_NAVI_CAMERA_MATCH_MARGIN = 40.0
# EV4 0x364 MapSource=2 starts a fixed lead before the physical camera: speed_kph * 7.6 m
# (60->459, 70->528, 80->611-618, 90->684-689, 100->755-757 m on 16 EV4 warnings, 11/17-11/30).
# A shorter speed * VehicleSpeedCameraDistanceTime window (6.0 s -> 540 m at 90) never reached the
# exact 0x093 camera profile, so the cap clamped to the camera 100-160 m before the real camera.
VEHICLE_NAVI_EV4_CAMERA_WARNING_LEAD_S = 7.6
VEHICLE_NAVI_MAX_EVENTS = 32
EV4_DEFERRED_BUMP_APPROACH_M = 100.0
EV4_DEFERRED_BUMP_TURN_MARGIN_M = 20.0
EV4_DEFERRED_BUMP_TIMEOUT_NS = 240_000_000_000
EV4_DEFERRED_BUMP_ROUTE_TIMEOUT_NS = 90_000_000_000
VEHICLE_NAVI_CAMERA_KINDS = (0, 1, 2)
VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES = (1, 2, 3)  # Freeway, IC, JC
VEHICLE_NAVI_CONTROLLED_ACCESS_ROAD_CLASSES = (1, 2)  # Freeway, arterial/city freeway
VEHICLE_NAVI_SCHOOL_ZONE_MAX_DISTANCE = 1000.0
# EV4 A-CAN 0x380 drops its 30 display for up to ~4 s inside a school zone
# while no warning is shown (2026-11-21 logs). Release only after a longer gap.
VEHICLE_NAVI_SCHOOL_ZONE_EV4_RELEASE_NS = 8_000_000_000
# EV4 A-CAN 0x380 byte 10 shows exactly 0x10 for ~5 s at a section-enforcement
# entry; the kind-7 profile follows ~0.2-0.5 s later (3/3 confirmed sections,
# 2026-11-18). Other bit-4 codes (0x1A-0x1D) and kind 7 alone also occur elsewhere.
EV4_NAVI_SECTION_ALERT = 0x10
EV4_SECTION_START_SYNC_MARGIN = 150.0
EV4_SECTION_START_CAM_APPROACH_MARGIN = 500.0
EV4_SECTION_START_CAM_CONFIRM_DIST = 150.0
EV4_SECTION_START_CAM_CONFIRM_NS = 15_000_000_000
EV4_SECTION_END_SNAP_MARGIN = 300.0
EV4_SECTION_END_SYNC_MARGIN = 250.0
EV4_SECTION_MIN_LENGTH_FOR_END_SNAP = 500.0
# A section announced on one road must not cap another: past the start point a
# different nonzero 0x380/0x364 limit suspends it, and held this long drops it.
EV4_SECTION_LIMIT_MISMATCH_NS = 3_000_000_000
# Mid-section merge guard: after merging from an IC/JC ramp (or non-freeway onto
# a freeway), require a genuine start-camera approach (>=100 m or >=4 s) or recent
# start-camera pass before allowing section-average speed control to activate.
VEHICLE_NAVI_MERGE_SECTION_WINDOW_M = 1000.0
VEHICLE_NAVI_MERGE_SECTION_WINDOW_NS = 60_000_000_000
VEHICLE_NAVI_START_CAM_MIN_APPROACH_M = 100.0
VEHICLE_NAVI_START_CAM_MIN_APPROACH_NS = 4_000_000_000
VEHICLE_NAVI_POSITION_TIMEOUT_NS = 1_000_000_000
VEHICLE_NAVI_RANGE_AVG_MAX_SPEED = 255  # Rejects 510 (0x1FE, EV4 0x363 boot invalid) and 511 (0x1FF)
SPEEDCAM_SKIP_MIN_SPEED = 5.0  # m/s; below this + keeps its resume/set-speed role
SPEEDCAM_GAS_TOK_FRAMES = 40   # matches cruise.py _gas_tok_timer (0.4 s at 100 Hz)
VEHICLE_NAVI_ROUTE_TIMEOUT_NS = 2_000_000_000
CANFD_HDA_INFO_MSG = "CANFD_HDA_INFO_364"
CANFD_NAVI_POSITION_MSG = "CANFD_NAVI_POSITION_363"
CANFD_NAVI_PROFILE_MSG = "CANFD_NAVI_PROFILE_093"
CANFD_NAVI_SEGMENT_MSG = "CANFD_NAVI_SEGMENT_099"
CANFD_NAVI_STATUS_MSG = "CANFD_NAVI_STATUS_380"
CANFD_NAVI_PROSHORT_MSG = "CANFD_NAVI_PROSHORT_094"
CANFD_NAVI_RAMP_MSG = "CANFD_NAVI_RAMP_098"
CANFD_NAVI_STUB_MSG = "CANFD_NAVI_STUB_09A"
CANFD_NAVI_TBT_MSG = "CANFD_NAVI_TBT_2A3"
CANFD_NAVI_TBT_DBC = "hyundai_canfd_navi_tbt_24"
GV80_PE_DBC = "hyundai_canfd_gv80_pe"
VEHICLE_NAVI_TBT_TIMEOUT_NS = 2_000_000_000  # 0x2A3 runs at ~5.1 Hz on EV4/ccNC Bus 0
# Stock-navi 0x2A3 distances are rounded to the nearest display step (100 m above 300 m, 10 m below), so right
# after the value steps down to X the true remaining distance is ~X + step/2. Measured on EV4 stock-navi routes
# (00000356/357/35d, 834 step-downs vs. the accurate final 10 m countdown): >=1 km +24 m, 300-999 m +42 m at
# <70 km/h / +34 m above, 10-299 m +4.5 m, <10 m ~0 m. CarPlay TMap (1 m steps, -3 m) needs no correction.
VEHICLE_NAVI_TBT_STOCK_KM_BIAS_M = 25.0
VEHICLE_NAVI_TBT_STOCK_100M_BIAS_M = 50.0
VEHICLE_NAVI_TBT_STOCK_100M_LAG_S = 0.6
VEHICLE_NAVI_TBT_STOCK_100M_MIN_BIAS_M = 30.0
VEHICLE_NAVI_TBT_STOCK_10M_BIAS_M = 4.5
# CarPlay TMap normally refreshes 0x2A3 every ~1 s (1 m steps below 1 km). It occasionally freezes on one value
# while the car keeps moving (000003a2: 416 m held for 787 m; 0000038a: 667 m held for 534 m, resuming at 135 m vs.
# 126 m dead-reckoned). Once the car has travelled this far past the anchor, keep dead-reckoning past raw - step.
VEHICLE_NAVI_TBT_CARPLAY_STALE_MIN_M = 60.0
VEHICLE_NAVI_TBT_CARPLAY_TRANSITION_DISTANCE_M = 100.0
# The new maneuver icon can arrive 15–76 ms before its distance in recorded CarPlay TMap frames.
VEHICLE_NAVI_TBT_CARPLAY_TRANSITION_CONFIRM_NS = 150_000_000
VEHICLE_NAVI_TBT_INACTIVE_TYPES = (0x00, 0x02, 0x03, 0x08, 0x09)
VEHICLE_NAVI_STOCK_ROUNDABOUT_TYPES = (0x60, 0x69)
VEHICLE_NAVI_ROUNDABOUT_LINK_CLASS = 6
VEHICLE_NAVI_ROUNDABOUT_ENTRY_MAX_M = 35.0
VEHICLE_NAVI_ROUNDABOUT_EXIT_MAX_M = 60.0
VEHICLE_NAVI_ROUNDABOUT_NEW_TURN_JUMP_M = 20.0
LEGACY_NAVI_PROSHORT_MSG = "NEW_MSG_4BA"
LEGACY_NAVI_PROSHORT_4B7_MSG = "NEW_MSG_4B7"  # Alternate 8-byte PROSHORT address (e.g., GV80), selected by receipt.
LEGACY_NAVI_RAMP_4B0_MSG = "NEW_MSG_4B0"      # Alternate 8-byte ramp PROSHORT address (path=9, e.g., GV80), selected by receipt.
LEGACY_NAVI_RAMP_4DC_MSG = "NEW_MSG_4DC"      # GV80 PE ccIC uses the 0x098 ramp layout in an 8-byte frame.
LEGACY_NAVI_STUB_MSG = "NEW_MSG_4BF"
LEGACY_NAVI_PROFILE_4B8_MSG = "NEW_MSG_4B8"  # Alternate 8-byte PROLONG address, selected by receipt rather than vehicle model.
# 일부 현대·기아·제네시스 CAN FD 순정내비는 경로 상태(세그먼트)를 0x4B9가 아니라 0x4B5로 보낸다.
# BYTE_5의 bit 3이 안내 활성 표시다 (안내 중 1, 안내를 끄면 0, 안내 종료 시 프레임 자체가 끊기기도 함).
LEGACY_NAVI_SEGMENT_4B5_MSG = "NEW_MSG_4B5"
VEHICLE_NAVI_SEGMENT_4B5_ACTIVE_MASK = 0x08  # BYTE_5 bit 3
# 0x4B5는 안내 중에도 수 분씩 끊기는 일이 있어(2026-11-21 고속도로 주행 실측: 최장 415초
# 무송신) 스트림 중단 판정은 600초로 길게 잡는다. 안내 종료의 주 신호는 활성 bit 전이다.
VEHICLE_NAVI_SEGMENT_4B5_TIMEOUT_NS = 600_000_000_000
# 0x4B5/0x4B8/0x4DE 프로토콜 패밀리의 POSITION 메시지: 0x4B4와 같은 비트 배치로
# 구간단속 실시간 누적 평균속도(bits 21|9)를 보낸다(차종이 아니라 신호 수신 기준 적용).
LEGACY_NAVI_POSITION_4DE_MSG = "NEW_MSG_4DE"  # Alternate 8-byte POSITION address, selected by receipt rather than vehicle model.
VEHICLE_NAVI_POSITION_INVALID_OFFSET = 8191
VEHICLE_NAVI_POSITION_INVALID_AVG_SPEED = 511
# 0x4B5/0x4B8/0x4DE 계열 방지턱 게이팅(P12_OFF700) 및 0x4DE 미수신 시 구간단속 예비 판정 상수.
VEHICLE_NAVI_GV80_BUMP_MAX_OFFSET = 700.0          # 이보다 먼 방지턱 예고는 등록하지 않음
VEHICLE_NAVI_GV80_BUMP_RESET_KEEP_DISTANCE = 120.0  # 경로 리셋 때 이 거리 이내 방지턱은 보존
VEHICLE_NAVI_GV80_FRC5_BUMP_MAX_MIN_OFFSET = 250.0  # FRC 5는 250m 이내 근거리 재확인된 지점만 허용
VEHICLE_NAVI_GV80_FRC5_BUMP_MAX_SPEED = 55.0 * CV.KPH_TO_MS  # FRC 5 비고속(55 km/h 이하) 주행에서만 허용
VEHICLE_NAVI_GV80_FRC5_BUMP_MAX_SPEED_LIMIT = 60.0  # 제한속도 60 km/h 이상 간선도로에서는 FRC 5 방지턱 차단
VEHICLE_NAVI_GV80_BUMP_RECONFIRM_DELTA = 20.0       # 단일 버스트(3프레임)와 구분하기 위한 최소 접근 재확인 거리차(m)
VEHICLE_NAVI_GV80_RESET_TURN_STEER_DEG = 60.0       # 0x4B4 리셋 시 직전 3초 최대 |조향각| >= 60°일 때만 회전 리셋 판정
VEHICLE_NAVI_GV80_RESET_STEER_WINDOW_FRAMES = round(3.0 / DT_CTRL)  # 3초 (100Hz 기준 300프레임)
VEHICLE_NAVI_GV80_BUMP_PAIR_CHAIN_GAP = 60.0        # 회전 리셋 시 생존 방지턱 뒤 60m 이내 연속 쌍은 함께 보존
VEHICLE_NAVI_GV80_BUMP_PAIR_MAX_KEEP = 180.0        # 연속 쌍 보존 절대 상한 거리
VEHICLE_NAVI_SCHOOL_ZONE_PRE_DISTANCE = 150.0       # 0x4B8 kind=9 스쿨존 시작점 사전 감속 진입 거리(m)
VEHICLE_NAVI_MAX_CURVES = 128
VEHICLE_NAVI_CURVE_MAX_STORED_SPEED = 150.0  # R >= 800 m straight/ultra-gentle samples never trigger decel
VEHICLE_NAVI_CURVE_MAX_DISTANCE = 8190.0  # 13-bit offset; 8191 is the invalid sentinel
VEHICLE_NAVI_CURVE_RADIUS_SCALE = 3.8  # Empirical Hyundai/Kia CAN-FD scale: R ~= 3.8 * |v0 - 511| m (calibrated against EV4 IMU)
VEHICLE_NAVI_CURVE_DISTANCE_FACTOR = 2.0
VEHICLE_NAVI_CURVE_SHORT_SPOT_MAX_DISTANCE = 10.0
VEHICLE_NAVI_CURVE_SHORT_SPOT_MAX_SPEED = 60.0
VEHICLE_NAVI_CURVE_TARGET_LAT_ACCEL = 1.9
# Matches external-navi carrot_man.py V_CURVE_LOOKUP_BP / V_CRUVE_LOOKUP_VALS
VEHICLE_NAVI_CURVE_LOOKUP_BP = (
  0.0, 1.0 / 800.0, 1.0 / 670.0, 1.0 / 560.0, 1.0 / 440.0, 1.0 / 360.0,
  1.0 / 265.0, 1.0 / 190.0, 1.0 / 135.0, 1.0 / 85.0, 1.0 / 55.0, 1.0 / 30.0, 1.0 / 25.0,
)
VEHICLE_NAVI_CURVE_LOOKUP_VALS = (
  300.0, 150.0, 120.0, 110.0, 100.0, 90.0, 80.0, 70.0, 60.0, 50.0, 40.0, 15.0, 5.0,
)
VEHICLE_NAVI_CURVE_ALLOWED_LINK_CLASSES = VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES  # Freeway (1), IC (2), JC (3)
VEHICLE_NAVI_CURVE_SEGMENT_TIMEOUT_NS = 600_000_000_000  # 0x099/0x4B9 ADASIS SEGMENT is event-driven (~300s refresh); 0x364/0x4A3 2s gates liveness
VEHICLE_NAVI_RAMP_FRWINFO_VALUES = (1, 2, 3, 4)  # Fork warning within ~500 m
VEHICLE_NAVI_RAMP_HOLD_NS = 6_000_000_000  # Keep armed ramp preview across blinker-off -> ramp-entry handoff
VEHICLE_NAVI_RAMP_TBT_JUNCTION_TOLERANCE = 200.0  # Allow TBT rounding and taper/turn-point offsets
VEHICLE_NAVI_RAMP_TBT_HOLD_POSITION_TOLERANCE = 60.0
VEHICLE_NAVI_RAMP_TBT_MAX_DISTANCE = 500.0  # Arm ramp curves automatically when 0x2A3 TBT exit matches within 500 m
# Taking an exit makes the stock navi reset its horizon (0x099 CalculatedRoute=2) and resend the new path's 0x094
# curves from just ahead of the car (0000039c 11/30 21:52: the JC loop's 44 km/h target first appeared 20-40 m before
# it). The armed 0x098 ramp profile already described that loop 155-225 m ahead, so when the reset follows a confirmed
# exit, keep those ramp curves as the new path's curves instead of discarding them.
VEHICLE_NAVI_RAMP_PROMOTE_TBT_NEAR_M = 60.0  # TBT exit counted down to within this distance ...
VEHICLE_NAVI_RAMP_PROMOTE_WINDOW_M = 200.0  # ... no more than this far back when the horizon reset arrives
VEHICLE_NAVI_RAMP_ENTRY_NEAR_M = 25.0
# Some exits (0000039c 11/30 21:55 JC loop, 000003a2 CarPlay exits) carry no 0x094 lane zone or 0x09A stub, so the
# TBT exit could never be matched and the 0x098 ramp profile (which already held the loop, 60 km/h 155-225 m ahead)
# was never armed or carried over the exit's horizon reset; the new path then showed the loop only ~20 m before it.
# On the MPP horizon path 9 is the other branch at the next diverge: when the route's TBT says exit there, Frwinfo
# warns of that diverge and the ramp profile starts at the TBT point, that branch is the exit.
VEHICLE_NAVI_RAMP_TBT_ONLY_MAX_DISTANCE = 300.0
# Section-average enforcement needs the end camera. When the route's next maneuver leaves the road (turn, fork/exit,
# U-turn or arrival) at least this far before a known EV4 section end, the section cap is not applied at all; the
# start/end cameras keep their spot-speed control through the existing section-ignored path.
VEHICLE_NAVI_ROUTE_EXIT_TURN_INFOS = (1, 2, 3, 4, 7, 8)
VEHICLE_NAVI_SECTION_ROUTE_EXIT_MARGIN_M = 200.0
VEHICLE_NAVI_RAMP_TBT_ONLY_START_BEFORE_M = 100.0  # first ramp curve may start this far before the TBT point ...
VEHICLE_NAVI_RAMP_TBT_ONLY_START_AFTER_M = 250.0   # ... or this far after it
VEHICLE_NAVI_RAMP_TBT_ONLY_PASSED_EXIT_M = 300.0
VEHICLE_NAVI_RAMP_ENTRY_YAW_RAD_S = 0.018  # About 1 deg/s, toward the matched exit
VEHICLE_NAVI_RAMP_PROMOTED_TIMEOUT_NS = 12_000_000_000
VEHICLE_NAVI_HDA_TIMEOUT_NS = 2_000_000_000
VEHICLE_NAVI_STUB_EXIT_BRANCH_TYPE = 0x49
VEHICLE_NAVI_STUB_MERGE_BRANCH_TYPE = 0x01
VEHICLE_NAVI_JUNCTION_MAX_DISTANCE = 2500.0
VEHICLE_NAVI_MAX_JUNCTIONS = 16
EV4_SECTION_DISTANCE_SCALE = 20.0
EV4_SECTION_END_CAMERA_APPROACH_M = 1000.0
CANFD_NAVI_CAMERA_ACTIVE_BIT = 0x40
CANFD_NAVI_STATUS_TIMEOUT_NS = 1_000_000_000
STANDSTILL_THRESHOLD = 12 * 0.03125 * CV.KPH_TO_MS
CANFD_AVH_RELEASE_GRACE_FRAMES = round(0.5 / DT_CTRL)
CANFD_AVH_LAMP_ACTIVE = 2

BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel, Buttons.LFA_BUTTON: ButtonType.lfaButton}

GearShifter = structs.CarState.GearShifter

NAVI_CURVE_LAYOUTS = {
  CANFD_NAVI_PROSHORT_MSG: (0x094, 32), CANFD_NAVI_RAMP_MSG: (0x098, 16),
  CANFD_NAVI_STUB_MSG: (0x09A, 24), CANFD_NAVI_SEGMENT_MSG: (0x099, 24),
  LEGACY_NAVI_PROSHORT_MSG: (0x4BA, 8), LEGACY_NAVI_PROSHORT_4B7_MSG: (0x4B7, 8),
  LEGACY_NAVI_RAMP_4B0_MSG: (0x4B0, 8), LEGACY_NAVI_RAMP_4DC_MSG: (0x4DC, 8), LEGACY_NAVI_STUB_MSG: (0x4BF, 8),
  "NEW_MSG_4B9": (0x4B9, 8), "HDA_INFO_4A3": (0x4A3, 8), CANFD_HDA_INFO_MSG: (0x364, 16),
}

READY_COUNT_OK = 200
STOCK_ADOPT_FRAMES = int(30. / DT_CTRL)  # restart hand-over window after the device starts
CANFD_CAMERA_TX_MESSAGES = (
  ("LFA", "lfa", 121), ("LFA_ALT", "lfa_alt", 121),
  ("LFAHDA_CLUSTER", "lfahda_cluster", 121),
  ("ADRV_0x161", "adrv_0x161", 122), ("ADRV_0x200", "adrv_0x200", 122),
  ("ADRV_0x1ea", "adrv_0x1ea", 122), ("ADRV_0x160", "adrv_0x160", 122),
  ("CCNC_0x162", "ccnc_0x162", 122),
)
CANFD_CAMERA_FIRST_FRAME_MAX_AGE_NS = 150_000_000
TRAILER_DISCONNECT_GRACE_FRAMES = int(5.0 / DT_CTRL)
EV_MODE_STATUS_TIMEOUT_NS = 500_000_000
# 0x162 SIGNS=24 (roundabout) is a 5 s pulse, not "inside" (17/17 rises, 10-30); turns ran -5..+17 s from the rise.
# Highway pre-notices came at 80-118 km/h with no turn, hence the speed gate (02_logs/measurements.md §33)
ROUNDABOUT_HOLD_FRAMES = int(20.0 / DT_CTRL)
ROUNDABOUT_MAX_SPEED = 60 * CV.KPH_TO_MS
# Stock navigation's no-lane-change notice (0x162 SIGNS 16, always with 0x380 byte10 0x10) came 2..58 s before 72 of 83
# tunnels in October (05_can/navi_lanechange_ban.md 10-30); the short city underpasses got none
TUNNEL_NOTICE_FRAMES = int(60.0 / DT_CTRL)
# 11-08 85 segments: the only LinkClass 1 run off a motorway was 1.4 s (city -> IC ramp, limit 30)
MOTORWAY_CONFIRM_FRAMES = int(3.0 / DT_CTRL)
LEGACY_LFA_BUTTON_ADDR = 0x391
LEGACY_CRUISE_BUTTON_ALT_ADDR = 0x3EF
LEGACY_LFA_BUTTON_ALT_ADDR = 0x416


def is_canfd_avh_active(avh_state: int) -> bool:
  return avh_state in (1, 2)


def is_canfd_parking_brake_active(parking_brake_state: int) -> bool:
  return parking_brake_state == 1


def update_canfd_auto_hold_interlock_state(avh_state: int, avh_lamp: int, oem_hold_latched: bool,
                                           release_grace_frames: int) -> tuple[bool, int]:
  """Track an OEM AutoHold without confusing SCC-induced hydraulic holds.

  AVH_Sta reports the hydraulic service-brake state and is also asserted by
  openpilot longitudinal control. AVH_LAMP identifies the OEM AutoHold state:
  2 is actively holding and 3 is ready/releasing. Start the interlock only from
  the active lamp state, then retain it through AVH release and short dropouts.
  """
  if avh_lamp == CANFD_AVH_LAMP_ACTIVE:
    oem_hold_latched = True
    release_grace_frames = CANFD_AVH_RELEASE_GRACE_FRAMES
  elif oem_hold_latched and avh_state == 2:
    release_grace_frames = CANFD_AVH_RELEASE_GRACE_FRAMES
  elif oem_hold_latched:
    release_grace_frames = max(0, release_grace_frames - 1)
    if release_grace_frames == 0:
      oem_hold_latched = False
  else:
    release_grace_frames = 0

  return oem_hold_latched, release_grace_frames


def _get_legacy_button_capabilities(fingerprint: dict[int, int], *, clu11_cruise: bool = False) -> tuple[bool, bool, bool]:
  return (
    LEGACY_LFA_BUTTON_ADDR in fingerprint,
    not clu11_cruise and LEGACY_CRUISE_BUTTON_ALT_ADDR in fingerprint,
    LEGACY_LFA_BUTTON_ALT_ADDR in fingerprint,
  )


def _get_ev_mode_state(cp: CANParser) -> tuple[bool, bool]:
  timestamps = cp.ts_nanos.get(EV_MODE_STATUS_MSG)
  if timestamps is None:
    return False, False

  timestamp = timestamps.get(EV_MODE_STATUS_SIGNAL, 0)
  dat = cp.dat.get(EV_MODE_STATUS_ADDR, b"")
  # The update timestamp advances even when the whole ECAN bus is silent.
  # last_nonempty_nanos would leave the final decoded state valid forever.
  age = cp._last_update_nanos - timestamp
  valid = timestamp > 0 and len(dat) == EV_MODE_STATUS_DLC and not cp.bus_timeout and 0 <= age <= EV_MODE_STATUS_TIMEOUT_NS
  active = valid and int(cp.vl[EV_MODE_STATUS_MSG][EV_MODE_STATUS_SIGNAL]) in EV_MODE_ACTIVE_VALUES
  return active, valid


def _cluster_road_limit(cp, cp_cam, speed_limit):
  # A cached SCC11 does not mean the car is still displaying AUTO.
  now = cp._last_update_nanos
  nav_ts = cp.ts_nanos.get("Navi_HU", {}).get("SpeedLim_Nav_Clu", 0)
  scc_ts = cp_cam.ts_nanos.get("SCC11", {}).get("Navi_SCC_Camera_Act", 0)
  if (nav_ts > 0 and 0 <= now - nav_ts < 2_000_000_000 and len(cp.dat.get(0x544, b"")) == 8 and
      scc_ts > 0 and 0 <= now - scc_ts <= 200_000_000 and len(cp_cam.dat.get(0x420, b"")) == 8 and
      0 < speed_limit < 255):
    return int(speed_limit)
  return 0


def is_canfd_navi_camera_active(values) -> bool:
  return bool(int(values.get("CAMERA_STATUS", 0)) & CANFD_NAVI_CAMERA_ACTIVE_BIT)


NUMERIC_TO_TZ = {
    840: "America/New_York",   # 미국 (US) → 동부 시간대
    124: "America/Toronto",    # 캐나다 (CA) → 동부 시간대
    250: "Europe/Paris",       # 프랑스 (FR)
    276: "Europe/Berlin",      # 독일 (DE)
    826: "Europe/London",      # 영국 (GB)
    392: "Asia/Tokyo",         # 일본 (JP)
    156: "Asia/Shanghai",      # 중국 (CN)
    410: "Asia/Seoul",         # 한국 (KR)
     36: "Australia/Sydney",   # 호주 (AU)
    356: "Asia/Kolkata",       # 인도 (IN)
}

class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)

    self.gear_msg_canfd = "GEAR" if CP.extFlags & HyundaiExtFlags.CANFD_GEARS_69 else \
                          "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"

    self.use_accelerator = self.gear_msg_canfd == "ACCELERATOR"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0

    # for generic CAN parsing
    self.fca11 = None
    self.casper_scc_monitor = CasperSccMonitor() if CP.carFingerprint == CAR.HYUNDAI_CASPER_EV else None
    self.scc11 = None
    self.navi_road_limit = 0  # 순정 내비 도로 제한속도(Navi_HU), 0이면 없음
    self.navi_limit_holding = False  # 카메라 때문에 제한속도로 붙잡는 중(계기판 AUTO 녹색)
    self.scc12 = None
    self.scc13 = None
    self.scc14 = None
    self.lkas11 = None
    self.clu11 = None

    # for CANFD parsing
    self.scc_control = None
    self.canfdSccHoldActive = False
    self.lfa = None
    self.lfa_alt = None
    self.lfahda_cluster = None
    self.adrv_0x161 = None
    self.adrv_0x200 = None
    self.adrv_0x1ea = None
    self.adrv_0x160 = None
    self.ccnc_0x162 = None
    self.ccnc_signs_prev, self.roundabout_frames = 0, 0
    self.tunnel_notice_frames, self.tunnel_banned = 0, False
    self.motorway_frames = 0
    self.canfd_wrapped_navi = CP.carFingerprint == CAR.KIA_PV5
    self.canfd_ev4_navi = CP.carFingerprint == CAR.KIA_EV4
    self.navi_turn = NaviTurn(self.canfd_wrapped_navi or self.canfd_ev4_navi)
    self.carnival_navi = CarnivalNavi() if CP.carFingerprint == CAR.KIA_CARNIVAL_4TH_GEN else None
    self.canfd_wrapped_navi_full = self.canfd_ev4_navi
    self.hda_info_msg = CANFD_HDA_INFO_MSG if (self.canfd_wrapped_navi or self.canfd_ev4_navi) else "HDA_INFO_4A3"
    self.navi_position_msg = CANFD_NAVI_POSITION_MSG if (self.canfd_wrapped_navi or self.canfd_ev4_navi) else "NEW_MSG_4B4"
    self.navi_segment_msg = CANFD_NAVI_SEGMENT_MSG if self.canfd_ev4_navi else "NEW_MSG_4B9"
    self.navi_profile_msg = CANFD_NAVI_PROFILE_MSG if (self.canfd_wrapped_navi or self.canfd_ev4_navi) else "NEW_MSG_4BE"
    self.navi_proshort_msg = CANFD_NAVI_PROSHORT_MSG if (self.canfd_wrapped_navi or self.canfd_ev4_navi) else LEGACY_NAVI_PROSHORT_MSG
    self.navi_ramp_msg = CANFD_NAVI_RAMP_MSG if (self.canfd_wrapped_navi or self.canfd_ev4_navi) else None
    if CP.carFingerprint == CAR.GENESIS_GV80_PE:
      self.navi_ramp_msg = LEGACY_NAVI_RAMP_4DC_MSG
    self.navi_stub_msg = CANFD_NAVI_STUB_MSG if (self.canfd_wrapped_navi or self.canfd_ev4_navi) else LEGACY_NAVI_STUB_MSG
    self.vehicleNaviZoneControlSupported = not self.canfd_wrapped_navi  # Legacy kind-7 profile zones only
    self.hda_info_4a3 = None
    self.navi_position_4b4 = None
    self.navi_position_4de = None
    self.navi_segment_4b9 = None
    self.navi_segment_4b5 = None
    self.navi_curve_segment_099 = None
    self.navi_profile_4be = None
    self.navi_profile_4b8 = None
    self.navi_status_380 = None
    self.navi_proshort_094 = None
    self.navi_proshort_4b7 = None
    self.navi_ramp_098 = None
    self.navi_ramp_4b0 = None
    self.navi_stub_09a = None
    self.navi_tbt_2a3 = None
    self.vehicleNaviTbtAnchorKey = None
    self._tbt_decode_key = self._tbt_decoded = None
    self.vehicleNaviTbtAnchorDist = 0.0
    self.vehicleNaviTbtAnchorOdom = 0.0
    self.vehicleNaviCarPlayTbtKey = None
    self.vehicleNaviCarPlayTbtTimestamp = 0
    self.vehicleNaviCarPlayTbtConfirmAfter = 0
    self.vehicleNaviProshortTimestamp = 0
    self.vehicleNaviProshort4b7Timestamp = 0
    self.vehicleNaviCurveSegmentTimestamp = 0
    self.vehicleNaviRampTimestamp = 0
    self.vehicleNaviRamp4b0Timestamp = 0
    self.vehicleNaviStubTimestamp = 0
    self.vehicleNaviCurves = []
    self.vehicleNaviRampCurves = []
    self.vehicleNaviJunctions = []
    self.vehicleNaviExitPoints = []
    self.vehicleNaviPassedExit = None
    self.vehicleNaviRampHoldSide = 0
    self.vehicleNaviRampHoldUntilNanos = 0
    self.vehicleNaviRampHoldTbtPosition = None
    self.vehicleNaviRampHoldTbtAnchor = None
    self.vehicleNaviPromotedCurves = []
    self.vehicleNaviRampHandoff = None
    self.vehicleNaviPromotedAt = None
    self.vehicleNaviTbtExitNearOdom = None
    self.vehicleNaviCurveRouteActive = False
    self.vehicleNaviCurveRouteState = 3
    self.vehicleNaviCurvePathIndex = None
    self.ev4Section = None  # {"start", "end", "speed", "entered", "end_snapped", "start_cam_seen", "hda_seen_before_start"}
    self.ev4NextSection = None
    self.ev4SectionMismatchNanos = None
    self.ev4SectionNotice = None
    self.ev4SectionControlSpeed = 0.0
    self.ev4NaviStatus = None
    self.ev4_map_cam_active = False
    self.ev4_map_cam_speed = 0.0
    self.vehicleNaviSpeedZoneUsesPosition = False
    self.vehicleNaviPrevLinkClass = None
    self.vehicleNaviMergePending = False
    self.vehicleNaviMergeDistance = 0.0
    self.vehicleNaviMergeNanos = 0
    self.vehicleNaviCamWarnActive = False
    self.vehicleNaviCamWarnSpeed = 0.0
    self.vehicleNaviCamWarnStartDist = 0.0
    self.vehicleNaviCamWarnStartNanos = 0
    self.vehicleNaviLastCamPassDist = None
    self.vehicleNaviLastCamPassSpeed = 0.0
    self.vehicleNaviLastCamPassNanos = 0
    self.vehicleNaviSectionRouteExit = False
    self.vehicleNaviSectionMergeIgnored = False
    self.vehicleNaviPrevRangeSectionActive = False
    self.pv5_section_start_prev = False
    self.pv5_completed_camera_speed = 0
    self.tcs = None
    self.mdps = None
    # CanfdBlinkerKick handoff (carcontroller.aprk_blinkers): last stock SPAS1/SPAS2 frame on ECAN and last positive
    # UDS reply (50 03) from the parking ECU on ECAN or ACAN, in CAN nanos
    self.can_nanos = self.aprk_stock_nanos = self.aprk_ack_nanos = 0
    self.aprk_watch = False
    # last stock 0x400 BVM_VIEW frame with a camera window on (VIEW != 0), in CAN nanos: carcontroller yields its own
    # 0x400 to it (stock_bvm_active)
    self.bvm_stock_nanos = 0
    # GV80 only: the car's own SPAS2, echoed back with just BLINKER_CONTROL changed (GV80 sends no stock SPAS1)
    self.spas2 = None
    self.steer_touch_2af = None
    self.steering_touch = HyundaiSteeringTouch()
    self.vehicle_gps = VehicleGPS()
    self.cruise_buttons_msg = None
    self.cam_0x362 = None
    self.cam_0x2a4 = None
    self.manual_speed_limit_assist = None
    self.accelerator = None
    self.blinkers = None
    self.blinkers_alt = None
    self.blinker_stalks = None
    self.left_stalk_prev = self.right_stalk_prev = False
    self.left_blinker_stalk_count = self.right_blinker_stalk_count = 0
    self.doors_seatbelts = None
    self.cruise_buttons_alt2 = None
    self.blindspots_front_corner_1 = None
    self.brake_light_412 = None
    self.imu_01_10ms = None
    self.cp_bsm_front = None
    self.steering_rate_sign = SteeringRateSign()

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)
    self.op_params = Params()
    # Diagnostic only: retain this onroad session's observed camera-bus SCC.
    self.camera_scc_hint_enabled = self.op_params.get_int("HyundaiCameraSCC") == 0 and not (CP.flags & HyundaiFlags.CAMERA_SCC)
    self.camera_scc_hint = False
    self.op_params.put_bool("HyundaiCameraSccHint", False)

    self.main_enabled = True if self.op_params.get_int("AutoEngage") == 2 else False
    # MODE 버튼으로 순정 리미트(SLD)를 고르면 openpilot 크루즈 메인도 끈다(일반 CAN, 옵션·기본 꺼짐).
    self.mode_limiter_sync = self.op_params.get_int("ModeLimiterSync") == 1
    self.sld_main_down = False
    # Stock cruise hand-over: the device (re)started while the camera's stock SCC was cruising (e.g. it rebooted
    # mid-drive). Keep stock driving and engage openpilot at the stock set speed instead of cutting it off with ACCMode 0.
    # Always on for camera-SCC CAN-FD with openpilot longitudinal (no key since 11-15); see _update_stock_adopt.
    self.stock_adopt_pending = (bool(CP.flags & HyundaiFlags.CANFD) and bool(CP.flags & HyundaiFlags.CAMERA_SCC)
                                and CP.openpilotLongitudinalControl)
    self.stock_adopt_kph = 0.
    self.stock_adopt_frames = 0
    self.pedal_interceptor_params = get_pedal_interceptor_params(CP)
    self.pedal_interceptor_state = PedalInterceptorState() if self.pedal_interceptor_params is not None else None
    self.pedal_interceptor_cruise_blocked = True
    self.manual_main_off_latched = False
    self.gear_shifter = GearShifter.drive # Gear_init for Nexo ?? unknown 21.02.23.LSW

    self.totalDistance = 0.0
    self.speedLimitDistance = 0
    distance_time_tenths = self.op_params.get_int("VehicleSpeedCameraDistanceTime")
    self.vehicleSpeedCameraDistanceTime = self._vehicle_speed_camera_distance_time(distance_time_tenths)
    self.vehicleNaviCanControl = self._vehicle_navi_can_control_mode(self.op_params.get_int("VehicleNaviCanControl"))
    self.vehicleNaviSchoolZoneControl = self.op_params.get_bool("VehicleNaviSchoolZoneControl")
    self.roundabout_hold_enabled = self.op_params.get_bool("RoundaboutLaneChangeHold")
    self.tunnel_hold_enabled = self.op_params.get_bool("TunnelLaneChangeHold")
    self.vehicleSpeedCameraParamsCounter = 0
    self.vehicleNaviEvents = []
    self.ev4DeferredBumps = []
    self._read_vehicle_navi_curve_params()
    # joongyu01/speedcam: stock-navigation camera-kind policy (mobile zones, +-button skip, section average)
    self.speedcam_policy = SpeedcamPolicy()
    self.speedcam_accel_swallow = False
    self.speedcam_engaged = False            # set by card from carControl.enabled
    self.speedcam_gas_count = 0
    self.speedcam_gas_tok_consumed = False   # read by card, tells cruise.py to ignore this gas tap
    self.speedcam_input_consumed = False
    self.speedcam_v_cruise = 0.0             # set by card from the cruise set speed
    self.speedcam_decel_count = 0
    self.speedcam_decel_hold = False         # cruise - held back from cruise.py while a section is unlocked
    self.speedcam_decel_long_fired = False   # that held press reached the long press (section relocked)
    self.speedcam_time = 0.0
    self.section_clu_ratio = 0.0
    self.section_average = SectionAverage()
    self._read_speedcam_params()
    self.vehicleNaviSegmentTimestamp = 0
    self.vehicleNaviSegment4b5Timestamp = 0
    self.vehicleNaviSegment4b5Active = False
    self.vehicleNaviPosition4deSeen = False
    self.vehicleNaviSegment4b5Seen = False
    self.vehicleNaviSegment4b9Seen = False
    self.vehicleNaviGv80HorizonTimestamp = 0
    self.vehicleNaviRoadHorizon = []  # (시작 거리, 도로등급) 목록: 0x4B4/0x4B5 호라이즌 현재 도로등급 추적용
    self.vehicleNaviGv80SteerHistory = deque(maxlen=VEHICLE_NAVI_GV80_RESET_STEER_WINDOW_FRAMES)
    self.vehicleNaviGv80FarBumpTargets = deque(maxlen=32)
    self.vehicleNaviProfileTimestamp = 0
    self.vehicleNaviProfile4b8Timestamp = 0
    self.vehicleNaviAvailable = False
    self.vehicleNaviRouteResetTimestamp = 0
    self.vehicleNaviRouteState = 0
    self.vehicleNaviRoutePathIndex = None
    self.vehicleNaviRoadClass = 7
    self.vehicleNaviSegmentRoadHorizon = []  # (start_distance, functional_road_class) for 0x099/0x4B9 lookahead segments
    self.vehicleNaviCameraTarget = None
    self.vehicleNaviCameraStatusEvent = None
    self.vehicleNaviCameraStatusSpeed = 0.0
    self.vehicleNaviCameraStatusTarget = None
    self.vehicleNaviSpeedZoneActive = False
    self.vehicleNaviSpeedZoneSpeed = 0.0
    self.vehicleNaviSpeedZoneUsesNaviStatus = False
    self.vehicleNaviSpeedZoneLostNanos = None
    self.vehicleNaviSchoolZoneActive = False
    self.vehicleNaviSchoolZoneStartDistance = 0.0
    self.vehicleNaviSchoolZoneUsesCameraStatus = False
    self.vehicleNaviSchoolZoneUsesNaviStatus = False
    self.vehicleNaviSchoolZoneLostNanos = None
    self.pcmCruiseGap = 0

    self.MainMode_ACC = False
    self.ACCMode = 0
    self.LFA_ICON = 0
    self.paddle_button_prev = 0
    self.paddle_hold_frames = 0
    self.canfdOemBrakeHoldLatched = False
    self.canfdAvhReleaseGraceFrames = 0

    self.lf_distance = 0
    self.rf_distance = 0
    self.lr_distance = 0
    self.rr_distance = 0
    #self.lf_lateral = 0
    #self.rf_lateral = 0

    fingerprints_str = Params().get("FingerPrints")
    fingerprints = ast.literal_eval(fingerprints_str)
    #print("fingerprints =", fingerprints)
    ecu_disabled = False
    if self.CP.openpilotLongitudinalControl and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
      ecu_disabled = True


    clu11_cruise = any(cfg.safetyParam & HyundaiSafetyFlags.CLU11_CRUISE_BUTTONS for cfg in CP.safetyConfigs)
    self.HAS_LFA_BUTTON, self.CRUISE_BUTTON_ALT, self.CRUISE_BUTTON_LFA = (
      _get_legacy_button_capabilities(fingerprints[0], clu11_cruise=clu11_cruise)
    )

    cam_bus = CanBus(CP).CAM
    pt_bus = CanBus(CP).ECAN
    alt_bus = CanBus(CP).ACAN
    self.GEAR = True if 69 in fingerprints[pt_bus] else False
    self.GEAR_ALT = True if 64 in fingerprints[pt_bus] else False
    self.TPMS = True if 0x3a0 in fingerprints[pt_bus] else False
    self.LOCAL_TIME = True if 1264 in fingerprints[pt_bus] else False

    self.cp_bsm = None
    self.time_zone = None
    self.time_zones = {}
    if self.LOCAL_TIME and CP.flags & HyundaiFlags.CANFD:
      # HDA can report "unknown" at startup. Keep zone-file I/O out of update.
      for code, name in NUMERIC_TO_TZ.items():
        try:
          self.time_zones[code] = ZoneInfo(name)
        except ZoneInfoNotFoundError:
          continue
      # Exercise timestamp's non-UTC conversion before the first LOCAL_TIME frame.
      datetime(2000, 1, 1, tzinfo=timezone(timedelta(hours=1))).timestamp()

    self.cp = None
    self.cp_cam = None
    self.cp_alt = None
    self.controls_ready_count = 0

    # trailer detection
    self.trailer_connected = False
    self.trailer_timeout_cnt = 0
    self.trailer_connected_prev = False
    self.trailer_status = None

  def _get_legacy_cruise_buttons(self, cp):
    if self.CRUISE_BUTTON_LFA and cp.vl["CRUISE_BUTTON_LFA"]["CruiseSwLfa"] > 0:
      return [Buttons.LFA_BUTTON]
    if self.HAS_LFA_BUTTON and cp.vl["BCM_PO_11"]["LFA_Pressed"] == 1:
      return [Buttons.LFA_BUTTON]
    if self.CRUISE_BUTTON_ALT:
      return [cp.vl["CRUISE_BUTTON_ALT"]["CruiseSwState"]]
    return cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"]

  def _get_legacy_main_buttons(self, cp):
    if self.CRUISE_BUTTON_ALT:
      return cp.vl_all["CRUISE_BUTTON_ALT"]["CruiseSwMain"]
    return cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"]

  def _update_legacy_main_enabled(self, cp, prev_main_button, main_button):
    # Some MODE switches select the stock limiter with a separate CLU11 pulse.
    # Track it even when main wins, so a held button cannot cancel on the next frame.
    limiter_pressed = False
    if self.mode_limiter_sync and self.CP.openpilotLongitudinalControl and not self.CRUISE_BUTTON_ALT:
      for value in cp.vl_all["CLU11"]["CF_Clu_SldMainSW"]:
        limiter_pressed |= bool(value) and not self.sld_main_down
        self.sld_main_down = bool(value)

    if prev_main_button == 0 and main_button != 0:
      self.main_enabled = not self.main_enabled
    elif limiter_pressed:
      self.main_enabled = False

  def _update_canfd_main_enabled(self, cruise_button, main_button_released):
    if cruise_button in (Buttons.RES_ACCEL, Buttons.SET_DECEL) and self.CP.openpilotLongitudinalControl:
      self.main_enabled = True
      self.manual_main_off_latched = False

    if main_button_released:
      self.main_enabled = not self.main_enabled
      self.manual_main_off_latched = not self.main_enabled
      print(f"main_enabled = {self.main_enabled}")

    # CameraSCC MAIN can be requested automatically for cluster objects. Driver
    # intent comes from AutoEngage initialization and the physical buttons above.
    # Importing that OEM state would raise cruiseState.available and arm steering.
    if (self.CP.openpilotLongitudinalControl and not self.CP.flags & HyundaiFlags.CAMERA_SCC
        and self.MainMode_ACC and not self.manual_main_off_latched):
      self.main_enabled = True

  def _update_stock_adopt(self, camera_scc_seen, stock_set_speed_ms, off_requested=False):
    """Restart hand-over of the camera's cruising stock SCC.

    While pending, carcontroller sends no SCC_CONTROL (panda keeps forwarding the camera's own frame, so the car keeps
    cruising as before the restart) and cruise.py requests an engage every 0.5 s at stock_adopt_kph, subject to the
    normal interlocks and the cancel latch. The wait ends, and normal SCC_CONTROL (ACCMode 0 until openpilot engages)
    resumes, when:
      - off_requested: the driver's CANCEL / pause or any MAIN button activity on the car's buttons, or a cancel / off
        request inside openpilot (cancel latch or activateCruise < 0 from the previous frame: Bluetooth remote cancel,
        Carrot CRUISE OFF). The driver wants cruise off, so openpilot must not take it over, and our ACCMode 0 also
        stops the stock cruise for the requests the camera never receives (remote, Carrot, NORMAL_CRUISE_MAIN_BTN,
        which create_ccnc_messages does not forward).
      - stock not cruising (MAIN off, or ACCMode not 1 enabled / 2 gas override) when the camera frame is first seen:
        a normal start, never a hand-over.
      - STOCK_ADOPT_FRAMES (30 s) after start: a normal start from then on (carrot-wip does this from the first frame).
    Once openpilot engages, carcontroller clears stock_adopt_pending and normal control continues."""
    self.stock_adopt_kph = 0.
    if not self.stock_adopt_pending:
      return
    if off_requested:
      self.stock_adopt_pending = False
      return
    self.stock_adopt_frames += 1
    if self.stock_adopt_frames > STOCK_ADOPT_FRAMES:
      self.stock_adopt_pending = False  # too late to be a restart hand-over: normal startup
      return
    if not camera_scc_seen:
      return
    if not (self.MainMode_ACC and self.ACCMode in (1, 2)):  # 1 enabled, 2 driver override (gas)
      self.stock_adopt_pending = False  # stock is not cruising: normal startup
      return
    self.main_enabled = True
    self.manual_main_off_latched = False
    self.stock_adopt_kph = stock_set_speed_ms * CV.MS_TO_KPH

  def _update_camera_scc_hint(self, cp_cam, canfd):
    if self.camera_scc_hint_enabled and not self.camera_scc_hint:
      name = "SCC_CONTROL" if canfd else "SCC12"
      msg = cp_cam.dbc.name_to_msg.get(name)
      if msg is not None and msg.address in cp_cam.seen_addresses:
        self.camera_scc_hint = True
        self.op_params.put_bool_nonblocking("HyundaiCameraSccHint", True)

  def _discover_canfd_camera_tx_messages(self, parser):
    # Startup CAN interruptions must not permanently disable host copies.
    # Keep the original earliest registration time, but retry missing messages
    # throughout the session. Absent variants must not add CAN validity checks.
    for name, attr, ready_count in CANFD_CAMERA_TX_MESSAGES:
      if self.controls_ready_count < ready_count or getattr(self, attr) is not None:
        continue
      msg = parser.dbc.name_to_msg.get(name)
      if msg is None or msg.address not in parser.seen_addresses:
        continue
      if msg.address not in parser.addresses:
        parser._add_message(name)

      # _add_message creates a zero-filled dictionary. Do not expose it to TX;
      # wait for a real frame accepted by the existing CRC/counter checks.
      timestamp = self._vehicle_navi_message_timestamp(parser, name)
      age = parser._last_update_nanos - timestamp
      if (timestamp > 0 and 0 <= age <= CANFD_CAMERA_FIRST_FRAME_MAX_AGE_NS and
          len(parser.dat.get(msg.address, b"")) == msg.size):
        setattr(self, attr, parser.vl[name])
        carlog.info(f"CAN-FD camera TX template ready: {name} bus={parser.bus} ready_count={self.controls_ready_count}")

  def monitor_fingerprint(self, can_parsers, canfd):
    # Keep observing after startup fingerprint registration has finished.
    # Reading seen_addresses does not register extra CAN validity checks.
    self._update_camera_scc_hint(can_parsers[Bus.cam], canfd)
    if self.controls_ready_count <= READY_COUNT_OK:
      if Params().get_bool("ControlsReady"):
        self.controls_ready_count += 1

      self.cp = can_parsers[Bus.pt]
      self.cp_cam = can_parsers[Bus.cam]
      self.cp_alt = can_parsers[Bus.alt] if Bus.alt in can_parsers else None

      def add_if_seen(parser, name, ignore_counter = False):
        msg = parser.dbc.name_to_msg.get(name)
        if not msg:
          print(f"{name} not in DBC")
          return
        if msg.address not in parser.seen_addresses:
          return
        if msg.address in parser.addresses:
          return
        parser._add_message(name, ignore_counter = ignore_counter)   # ← 이름으로 등록

      def add_and_cache(parser, name: str, attr: str, ignore_counter: bool = False):
        add_if_seen(parser, name, ignore_counter)
        if name in parser.vl:   # 등록 성공했을 때만
          setattr(self, attr, parser.vl[name])
          return True
        return False

      if self.controls_ready_count == 50:
        self.cp.controls_ready = self.cp_cam.controls_ready = True
        if self.cp_alt is not None:
          self.cp_alt.controls_ready = True
      elif self.controls_ready_count == 100:
        self.cp.enable_capture = self.cp_cam.enable_capture = False
        if self.cp_alt is not None:
          self.cp_alt.enable_capture = False
      elif self.controls_ready_count == 101:
        print("cp_cam.seen_addresses =", self.cp_cam.seen_addresses)
      elif self.controls_ready_count == 102:
        print("cp.seen_addresses =", self.cp.seen_addresses)
      elif self.controls_ready_count == 103:
        if self.cp_alt is not None:
          print("cp_alt.seen_addresses =", self.cp_alt.seen_addresses)
        else:
          print("cp_alt.seen_addresses = None")
      if not canfd:
        if self.controls_ready_count == 104:
          if not add_and_cache(self.cp_cam, "FCA11", "fca11"):
            add_and_cache(self.cp, "FCA11", "fca11")
          add_and_cache(self.cp_cam, "LKAS11", "lkas11")
          add_and_cache(self.cp, "CLU11", "clu11")
        elif self.controls_ready_count == 105:
          cp_cruise = self.cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else self.cp
          scc_messages_expected = not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC
          if scc_messages_expected:
            add_and_cache(cp_cruise, "SCC11", "scc11")
            add_and_cache(cp_cruise, "SCC12", "scc12")
            add_and_cache(cp_cruise, "SCC13", "scc13")
            add_and_cache(cp_cruise, "SCC14", "scc14")
      else: # canfd
        if self.controls_ready_count == 120:
          cp_cruise = self.cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else self.cp
          add_and_cache(cp_cruise, "SCC_CONTROL", "scc_control")
        elif self.controls_ready_count == 121:
          add_and_cache(self.cp, "TCS", "tcs")
          add_and_cache(self.cp, "MDPS", "mdps")
        elif self.controls_ready_count == 123:
          if self.canfd_wrapped_navi:
            add_and_cache(self.cp, CANFD_HDA_INFO_MSG, "hda_info_4a3")
            add_and_cache(self.cp, CANFD_NAVI_POSITION_MSG, "navi_position_4b4")
            add_and_cache(self.cp, CANFD_NAVI_PROFILE_MSG, "navi_profile_4be")
            add_and_cache(self.cp, CANFD_NAVI_SEGMENT_MSG, "navi_curve_segment_099")
            add_and_cache(self.cp, CANFD_NAVI_PROSHORT_MSG, "navi_proshort_094")
            add_and_cache(self.cp, CANFD_NAVI_RAMP_MSG, "navi_ramp_098")
            add_and_cache(self.cp, CANFD_NAVI_STUB_MSG, "navi_stub_09a")
            add_and_cache(self.cp, CANFD_NAVI_TBT_MSG, "navi_tbt_2a3")
            if self.cp_alt is not None:
              add_and_cache(self.cp_alt, CANFD_NAVI_STATUS_MSG, "navi_status_380")
          else:
            add_and_cache(self.cp, self.hda_info_msg, "hda_info_4a3")
            add_and_cache(self.cp, self.navi_position_msg, "navi_position_4b4")
            add_and_cache(self.cp, self.navi_segment_msg, "navi_segment_4b9")
            add_and_cache(self.cp, self.navi_profile_msg, "navi_profile_4be")
            if self.canfd_ev4_navi:
              if self.cp_alt is not None:
                add_and_cache(self.cp_alt, CANFD_NAVI_STATUS_MSG, "navi_status_380")
              add_and_cache(self.cp, CANFD_NAVI_PROSHORT_MSG, "navi_proshort_094")
              add_and_cache(self.cp, CANFD_NAVI_RAMP_MSG, "navi_ramp_098")
              add_and_cache(self.cp, CANFD_NAVI_STUB_MSG, "navi_stub_09a")
              add_and_cache(self.cp, CANFD_NAVI_TBT_MSG, "navi_tbt_2a3")
            else:
              if self.navi_ramp_msg is not None:
                add_and_cache(self.cp, self.navi_ramp_msg, "navi_ramp_098")
              add_and_cache(self.cp, LEGACY_NAVI_SEGMENT_4B5_MSG, "navi_segment_4b5")
              add_and_cache(self.cp, LEGACY_NAVI_POSITION_4DE_MSG, "navi_position_4de")
              add_and_cache(self.cp, LEGACY_NAVI_PROSHORT_MSG, "navi_proshort_094")
              add_and_cache(self.cp, LEGACY_NAVI_PROSHORT_4B7_MSG, "navi_proshort_4b7")
              add_and_cache(self.cp, LEGACY_NAVI_RAMP_4B0_MSG, "navi_ramp_4b0")
              add_and_cache(self.cp, LEGACY_NAVI_STUB_MSG, "navi_stub_09a")
          add_and_cache(self.cp, LEGACY_NAVI_PROFILE_4B8_MSG, "navi_profile_4b8")
          add_and_cache(self.cp, "STEER_TOUCH_2AF", "steer_touch_2af")
        elif self.controls_ready_count == 124:
          add_and_cache(self.cp, self.cruise_btns_msg_canfd, "cruise_buttons_msg")
          if not add_and_cache(self.cp_cam, "CAM_0x362", "cam_0x362") and self.cp_alt is not None:
            add_and_cache(self.cp_alt, "CAM_0x362", "cam_0x362")
          if not add_and_cache(self.cp_alt, "CAM_0x2a4", "cam_0x2a4") and self.cp_cam is not None:
            add_and_cache(self.cp_cam, "CAM_0x2a4", "cam_0x2a4")
        elif self.controls_ready_count == 125:
          add_and_cache(self.cp, "MANUAL_SPEED_LIMIT_ASSIST", "manual_speed_limit_assist", ignore_counter = True)
          if self.gear_msg_canfd == "ACCELERATOR":
            add_and_cache(self.cp, "ACCELERATOR", "accelerator", ignore_counter = True)
          add_and_cache(self.cp, "BLINKERS", "blinkers")
          add_and_cache(self.cp, "BLINKERS_ALT", "blinkers_alt")
          # Turn-signal lever pulses (0.04-0.2 s per press, ~5 Hz) on the PT bus only: the alt bus carries an
          # unrelated 24-byte frame with the same 0x3C1 id (Ioniq 5 PE, 2026-09-19 drive).
          add_and_cache(self.cp, "BLINKER_STALKS", "blinker_stalks", ignore_counter=True)
          add_and_cache(self.cp, "DOORS_SEATBELTS", "doors_seatbelts")
          for parser in (self.cp, self.cp_cam):
            if add_and_cache(parser, "BLINDSPOTS_FRONT_CORNER_1", "blindspots_front_corner_1", ignore_counter=True):
              self.cp_bsm_front = parser
              break
          add_and_cache(self.cp, "BRAKE_LIGHT_412", "brake_light_412", ignore_counter=True)
          add_and_cache(self.cp, "IMU_01_10MS", "imu_01_10ms", ignore_counter=True)
        elif self.controls_ready_count == 126:
          add_and_cache(self.cp, "CRUISE_BUTTONS_ALT2", "cruise_buttons_alt2", ignore_counter = True)
          add_and_cache(self.cp, "TRAILER_STATUS", "trailer_status", ignore_counter = True)

    if canfd and self.CP.flags & HyundaiFlags.CANFD:
      self._discover_canfd_camera_tx_messages(can_parsers[Bus.cam])





  def update(self, can_parsers) -> structs.CarState:
    self.monitor_fingerprint(can_parsers, self.CP.flags & HyundaiFlags.CANFD)
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_alt = can_parsers[Bus.alt] if Bus.alt in can_parsers else None

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    # every classic CAN model: CGW1 is in the common DBC (PalisadeBlinkerTest, CGW1 kick; Palisade only until 11-14).
    # The parked check needs the message the gear really comes from (same choice as the gear selection below)
    flags = self.CP.flags
    gear_msg = ("ELECT_GEAR" if flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV) else "EMS20" if flags & HyundaiFlags.FCEV else
                "CLU15" if flags & HyundaiFlags.CLUSTER_GEARS else "TCU12" if flags & HyundaiFlags.TCU_GEARS else "LVR12")
    self.cgw_test_raw = cp.dat.get(0x541, b"")
    self.cgw_test_timestamps = tuple(max(cp.ts_nanos.get(name, {}).values(), default=0)
                                     for name in ("CGW1", gear_msg, "WHL_SPD11"))

    ret = structs.CarState()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    if cp.ts_nanos["EMS21"]["SCR_UREA_LEVEL"] > 0:
      ret.ureaGauge = float(np.clip(cp.vl["EMS21"]["SCR_UREA_LEVEL"] / 100.0, 0.0, 1.0))

    ret.wheelSpeeds = self.get_wheel_speeds(
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.vEgoRaw = (ret.wheelSpeeds.fl + ret.wheelSpeeds.fr + ret.wheelSpeeds.rl + ret.wheelSpeeds.rr) / 4.
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.wheelSpeeds.fl <= STANDSTILL_THRESHOLD and ret.wheelSpeeds.rr <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    #ret.vEgoCluster = self.cluster_speed * speed_conv

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.yawRate = cp.vl["ESP12"]["YAW_RATE"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = self.main_enabled and self.controls_ready_count >= READY_COUNT_OK #cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    elif not self.CP.flags & HyundaiFlags.CC_ONLY_CAR:
      self.main_enabled = ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

      ret.pcmCruiseGap = cp_cruise.vl["SCC11"]["TauGapSet"]

    if self.pedal_interceptor_params is not None:
      pedal_interceptor_params = self.pedal_interceptor_params
      self.pedal_interceptor_state.update(can_parsers[Bus.party], pedal_interceptor_params)
      message, signal = pedal_interceptor_params.cruise_ready
      address, bit = pedal_interceptor_params.cruise_enabled_bit
      payload = cp.dat.get(address, b"")
      ret.cruiseState.enabled = len(payload) == 8 and bool(int.from_bytes(payload, "little") & (1 << bit))
      cruise_valid = (cp.ts_nanos[message][signal] > 0 and len(payload) == 8 and
                      cp.message_states[address].valid(cp._last_update_nanos, False))
      self.pedal_interceptor_cruise_blocked = (not cruise_valid or bool(cp.vl[message][signal]) or ret.cruiseState.enabled)
      # OEM Cruise ready/engaged takes priority. Keep Carrot's independent
      # main-switch/controls-initialization gate as well.
      ret.cruiseState.available = ret.cruiseState.available and not self.pedal_interceptor_cruise_blocked
      message, signal = pedal_interceptor_params.cruise_speed
      ret.cruiseState.speed = cp.vl[message][signal] * speed_conv

    # TODO: Find brake pressure
    ret.brake = 0
    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR or self.pedal_interceptor_params is not None:
      ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
      ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
      ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
      ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
      ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
      ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED
      ret.brakeLights = bool(cp.vl["TCS13"]["BrakeLight"] or ret.brakePressed)

    if self.pedal_interceptor_state is not None:
      # ACCEnable describes a nonexistent SCC in this adapter. Brake/hold,
      # parking, ESP, main/READY and CAN health continue through Carrot's paths.
      ret.accFaulted = self.pedal_interceptor_state.faulted

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gas = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] / 254.
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gas = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] / 254.
      else:
        ret.gas = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] / 254.
      ret.gasPressed = ret.gas > 0
    else:
      ret.gas = cp.vl["EMS12"]["PV_AV_CAN"] / 100.
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    if self.pedal_interceptor_state is not None and self.pedal_interceptor_state.valid:
      ret.gasPressed = self.pedal_interceptor_state.gas_pressed

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
      ret.gearStep = cp.vl["ELECT_GEAR"]["Elect_Gear_Step"]
      if self.CP.carFingerprint == CAR.HYUNDAI_CASPER_EV:
        ret.gearStep = 0
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
      if self.CP.carFingerprint == CAR.KIA_K7:
        ret.gearStep = cp.vl["LVR11"]["CF_Lvr_GearInf"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]
      ret.gearStep = cp.vl["LVR11"]["CF_Lvr_GearInf"]

    if not self.CP.carFingerprint in (CAR.HYUNDAI_NEXO):
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))
    else:
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
      gear_disp = cp.vl["ELECT_GEAR"]

      gear_shifter = GearShifter.unknown

      if gear == 1546:  # Thank you for Neokii  # fix PolorBear 22.06.05
        gear_shifter = GearShifter.drive
      elif gear == 2314:
        gear_shifter = GearShifter.neutral
      elif gear == 2569:
        gear_shifter = GearShifter.park
      elif gear == 2566:
        gear_shifter = GearShifter.reverse

      if gear_shifter != GearShifter.unknown and self.gear_shifter != gear_shifter:
        self.gear_shifter = gear_shifter

      ret.gearShifter = self.gear_shifter

    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR and (not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC):
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      if self.CP.carFingerprint == CAR.HYUNDAI_CASPER_EV and aeb_src == "FCA11":
        self.casper_scc_monitor.update(cp_cruise, ret)
        if ret.stockFcaFault:
          aeb_warning = False
          aeb_braking = False
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.enableBsm:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    self.cruise_buttons.extend(self._get_legacy_cruise_buttons(cp))
    prev_main_buttons = self.main_buttons[-1]
    self.main_buttons.extend(self._get_legacy_main_buttons(cp))
    self.mdps12 = copy.copy(cp.vl["MDPS12"])

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise})]


    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR:
      tpms_unit = cp.vl["TPMS11"]["UNIT"] * 0.725 if int(cp.vl["TPMS11"]["UNIT"]) > 0 else 1.
      ret.tpms.fl = tpms_unit * cp.vl["TPMS11"]["PRESSURE_FL"]
      ret.tpms.fr = tpms_unit * cp.vl["TPMS11"]["PRESSURE_FR"]
      ret.tpms.rl = tpms_unit * cp.vl["TPMS11"]["PRESSURE_RL"]
      ret.tpms.rr = tpms_unit * cp.vl["TPMS11"]["PRESSURE_RR"]

    cluSpeed = cp.vl["CLU11"]["CF_Clu_Vanz"]
    decimal = cp.vl["CLU11"]["CF_Clu_VanzDecimal"]
    if 0. < decimal < 0.5:
      cluSpeed += decimal

    ret.vEgoCluster = cluSpeed * speed_conv
    vEgoClu, aEgoClu = self.update_clu_speed_kf(ret.vEgoCluster)
    ret.vCluRatio = (ret.vEgo / vEgoClu) if (vEgoClu > 3. and ret.vEgo > 3.) else 1.0

    if self.CP.extFlags & HyundaiExtFlags.NAVI_CLUSTER.value:
      speedLimit = cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"]
      speedLimitCam = cp.vl["Navi_HU"]["SpeedLim_Nav_Cam"]
      ret.speedLimit = speedLimit if speedLimit < 255 and speedLimitCam == 1 else 0
      speed_limit_cam = speedLimitCam == 1
      if self.CP.extFlags & HyundaiExtFlags.NAVI_LIMIT_DISPLAY:
        self.navi_road_limit = _cluster_road_limit(cp, cp_cam, speedLimit)
    else:
      ret.speedLimit = 0
      ret.speedLimitDistance = 0
      speed_limit_cam = False

    self.update_speed_limit(ret, speed_limit_cam)

    self._update_legacy_main_enabled(cp, prev_main_buttons, self.main_buttons[-1])

    ret.vehicleGps = self.vehicle_gps.update(cp, ret.vEgoRaw, ret.gearShifter == GearShifter.reverse)
    return ret

  @staticmethod
  def _vehicle_speed_camera_distance_time(raw_value):
    return min(200, max(10, raw_value)) / 10.0

  @staticmethod
  def _vehicle_navi_can_control_mode(raw_value):
    return min(3, max(0, raw_value))

  def _vehicle_navi_camera_status_lead_time(self):
    # Virtual camera endpoint behind a fresh warning, in seconds of the warning speed (km/h -> m).
    if getattr(self, "canfd_ev4_navi", False):
      return max(self.vehicleSpeedCameraDistanceTime, VEHICLE_NAVI_EV4_CAMERA_WARNING_LEAD_S)
    return self.vehicleSpeedCameraDistanceTime

  def _update_vehicle_speed_camera_params(self):
    self.vehicleSpeedCameraParamsCounter += 1
    if self.vehicleSpeedCameraParamsCounter < VEHICLE_SPEED_CAMERA_PARAM_UPDATE_FRAMES:
      return False

    self.vehicleSpeedCameraParamsCounter = 0
    distance_time_tenths = self.op_params.get_int("VehicleSpeedCameraDistanceTime")
    distance_time = self._vehicle_speed_camera_distance_time(distance_time_tenths)
    changed = distance_time != self.vehicleSpeedCameraDistanceTime
    self.vehicleSpeedCameraDistanceTime = distance_time
    if changed and self.vehicleNaviCameraStatusTarget is not None:
      self.vehicleNaviCameraStatusTarget = self.totalDistance + self.vehicleNaviCameraStatusSpeed * self._vehicle_navi_camera_status_lead_time()
    vehicle_navi_can_control = self._vehicle_navi_can_control_mode(self.op_params.get_int("VehicleNaviCanControl"))
    if vehicle_navi_can_control != self.vehicleNaviCanControl:
      self.vehicleNaviCanControl = vehicle_navi_can_control
      self.ev4DeferredBumps = []
      if not vehicle_navi_can_control:
        self._clear_vehicle_navi_events()
        self._clear_vehicle_navi_speed_zone()
      elif vehicle_navi_can_control >= 2:
        self._clear_vehicle_navi_route_filtered_events()
    vehicle_navi_school_zone_control = self.op_params.get_bool("VehicleNaviSchoolZoneControl")
    if vehicle_navi_school_zone_control != self.vehicleNaviSchoolZoneControl:
      self.vehicleNaviSchoolZoneControl = vehicle_navi_school_zone_control
      if not vehicle_navi_school_zone_control:
        self._clear_vehicle_navi_school_zone()
    self.roundabout_hold_enabled = self.op_params.get_bool("RoundaboutLaneChangeHold")
    self.tunnel_hold_enabled = self.op_params.get_bool("TunnelLaneChangeHold")
    self._read_vehicle_navi_curve_params()
    self._read_speedcam_params()
    return changed

  def _read_op_int(self, key, default):
    try:
      return self.op_params.get_int(key)
    except (KeyError, AssertionError, TypeError, ValueError):
      return default

  def _read_op_bool(self, key, default):
    try:
      return bool(self.op_params.get_bool(key))
    except (KeyError, AssertionError, TypeError, ValueError):
      return default

  def _read_vehicle_navi_curve_params(self):
    raw_factor = self._read_op_int("VehicleNaviCurveSpeedFactor", 100)
    if raw_factor <= 0:
      raw_factor = 100
    raw_lower = self._read_op_int("AutoCurveSpeedLowerLimit", 30)
    if raw_lower <= 0:
      raw_lower = 30
    raw_decel = self._read_op_int("AutoNaviSpeedDecelRate", 120)
    if raw_decel <= 0:
      raw_decel = 120
    raw_ctrl_end = self._read_op_int("VehicleNaviCurveCtrlEnd", 3)
    self.vehicleNaviCurveSpeedFactor = min(3.0, max(0.5, raw_factor * 0.01))
    self.vehicleNaviCurveLowerLimit = max(5.0, float(raw_lower))
    self.vehicleNaviCurveDecelRate = max(0.01, raw_decel * 0.01)
    self.vehicleNaviCurveControlEnd = max(0.0, float(raw_ctrl_end))
    self.vehicleNaviRampCurveControl = self._read_op_bool("VehicleNaviRampCurveControl", True)

  def _read_speedcam_params(self):
    # AutoNaviSpeedCtrlMode 3 (+mobile cameras) also decelerates for stock mobile zones (0x4BE kind 3).
    self.speedcamMobileZoneDecel = self.op_params.get_int("AutoNaviSpeedCtrlMode") >= 3
    # Deceleration cancel request (+ / gas tap): one master toggle with a toggle per kind in its details.
    cancel = self.op_params.get_bool("VehicleNaviDecelCancel")
    self.speedcamSkipBox = cancel and self.op_params.get_bool("VehicleNaviDecelCancelBox")
    self.speedcamSkipMobileZone = cancel and self.op_params.get_bool("VehicleNaviDecelCancelMobileZone")
    self.speedcamCancelBump = cancel and self.op_params.get_bool("VehicleNaviDecelCancelBump")
    self.speedcamSkipUnknown = cancel and self.op_params.get_bool("VehicleNaviDecelCancelUnknown")
    self.speedcam_policy.early_lead = cancel and self.op_params.get_bool("VehicleNaviDecelCancelEarlyWarning")
    # carrot_serv's stock-navigation bump source, mirrored to tell when a bump is actually decelerating.
    self.speedcamBumpDecel = self.op_params.get_int("AutoNaviSpeedCtrlMode") >= 2
    self.speedcamBumpSpeed = float(self.op_params.get_int("AutoNaviSpeedBumpSpeed"))
    self.speedcamBumpTime = float(self.op_params.get_int("AutoNaviSpeedBumpTime"))
    self.speedcamBumpEndDistance = min(5000, max(0, self.op_params.get_int("AutoNaviSpeedBumpEndDistance"))) * 0.01
    self.speedcamDecelRate = self.op_params.get_int("AutoNaviSpeedDecelRate") * 0.01
    self.speedcamSectionAvgControl = self.op_params.get_bool("VehicleNaviSectionAvgControl")
    # The existing section cap is limit x AutoNaviSpeedSafetyFactor (carrot_serv); unlock only above it.
    self.speedcamSafetyFactor = self.op_params.get_int("AutoNaviSpeedSafetyFactor") * 0.01
    # joongyu01: carrot_serv converts section targets with GpsSpeedRatio (speed_calib.camera_target_kph); see _apply_section_average
    self.speedcamGpsRatio = self.op_params.get_float("GpsSpeedRatio") if self.op_params.get_bool("GpsSpeedCalib") else 0.0
    self.speedcamLongPressFrames = self.op_params.get_int("CruiseButtonLongDelay")  # cruise.py long press

  def _update_speedcam_decel_long_press(self):
    """True once when cruise - has been held past cruise.py's long-press threshold (the -10 step)."""
    if self.cruise_buttons[-1] != Buttons.SET_DECEL:
      self.speedcam_decel_count = 0
      return False
    self.speedcam_decel_count += 1
    return self.speedcam_decel_count == self.speedcamLongPressFrames + 1

  def _update_speedcam_gas_tok(self, gas_pressed):
    """Mirror cruise.py's gas tap: pressed for fewer than SPEEDCAM_GAS_TOK_FRAMES, reported on release."""
    if gas_pressed:
      self.speedcam_gas_count += 1
      return False
    gas_tok = 0 < self.speedcam_gas_count < SPEEDCAM_GAS_TOK_FRAMES
    self.speedcam_gas_count = 0
    return gas_tok

  def _apply_speedcam_policy(self, ret, speed_limit_cam, warning_active, warning_speed, accel_rising, gas_tok=False):
    """Suppress a stock camera warning for ignored mobile zones or a +-button / gas-tap skip."""
    self.speedcam_gas_tok_consumed = False
    self.speedcam_input_consumed = False
    if self.canfd_wrapped_navi or not self.vehicleNaviCanControl:
      self.speedcam_policy.reset_warning()
      return speed_limit_cam
    # Only while engaged: otherwise + and a gas tap keep their resume/engage roles.
    can_skip = self.speedcam_engaged and ret.vEgo > SPEEDCAM_SKIP_MIN_SPEED
    suppress, consume = self.speedcam_policy.update(
      warning_active, int(round(warning_speed)), self.totalDistance, can_skip and (accel_rising or gas_tok),
      self.speedcamMobileZoneDecel, self.speedcamSkipBox, self.speedcamSkipMobileZone,
      # inside a section its cameras are the section's: + stays the section unlock
      self.speedcamSkipUnknown and not getattr(ret, "vehicleNaviSectionActive", False))
    if consume:
      self._consume_speedcam_input(accel_rising, gas_tok)
    return False if suppress else speed_limit_cam

  def _speedcam_bump_target_kph(self, distance):
    """carrot_serv.calculate_current_speed for the bump source (cluster km/h)."""
    safe = self.speedcamBumpSpeed / 3.6
    decel_dist = distance - safe * self.speedcamBumpTime
    if decel_dist <= 0:
      return self.speedcamBumpSpeed
    return max(self.speedcamBumpSpeed, min(250.0, math.sqrt(safe ** 2 + 2 * self.speedcamDecelRate * decel_dist) * 3.6))

  def _apply_speedcam_bump_cancel(self, ret, accel_rising, gas_tok):
    """Deceleration cancel request for stock-navigation speed bumps: while the nearest bump is
    actually slowing the car (its target below the set speed), + or a gas tap cancels that bump."""
    if self.canfd_wrapped_navi or not self.vehicleNaviCanControl:
      return
    live = [event for event in self.vehicleNaviEvents
            if event["type"] == "bump" and event["target"] > self.totalDistance and not event.get("cancelled")]
    if self._is_alt_legacy_navi_arch():
      v_ego = float(getattr(ret, "vEgo", 0.0))
      speed_limit = float(getattr(ret, "speedLimit", 0.0))
      on_controlled_access_road = self._vehicle_navi_is_controlled_access_road()
      live = [event for event in live
              if self._gv80_bump_event_allowed(event, v_ego, on_controlled_access_road, speed_limit)]
    ret.speedBumpDistance = live[0]["target"] - self.totalDistance if live else 0.0
    if (not live or not self.speedcamCancelBump or not self.speedcamBumpDecel or self.speedcam_input_consumed or
        not (accel_rising or gas_tok) or not self.speedcam_engaged or ret.vEgo <= SPEEDCAM_SKIP_MIN_SPEED):
      return
    distance = ret.speedBumpDistance
    if distance <= self.speedcamBumpEndDistance or self._speedcam_bump_target_kph(distance) >= self.speedcam_v_cruise:
      return  # carrot_serv is not slowing for this bump: + and the gas tap keep their roles
    live[0]["cancelled"] = True
    ret.speedBumpDistance = live[1]["target"] - self.totalDistance if len(live) > 1 else 0.0
    self._consume_speedcam_input(accel_rising, gas_tok)

  def _consume_speedcam_input(self, accel_rising, gas_tok):
    # The input spent on a camera skip or section unlock must not also raise the set speed (+1 / gas tap +10).
    self.speedcam_input_consumed = True
    self.speedcam_accel_swallow = accel_rising
    self.speedcam_gas_tok_consumed = gas_tok and not accel_rising

  def _apply_section_average(self, ret, accel_rising, gas_tok, decel_long_press):
    """Always-on flexible section-average speed control.

    Target running average is the safety-factored limit (section_speed * speedcamSafetyFactor,
    cluster speed). Time banked below that target is spent automatically up to the cruise set
    speed while preserving spot deceleration for start, intermediate, and end cameras.
    """
    self.speedcam_time += DT_CTRL
    if ret.vEgo > 3.0 and 0.5 < ret.vCluRatio < 1.2:
      self.section_clu_ratio = ret.vCluRatio
    cached_clu_ratio = getattr(self, "section_clu_ratio", 0.0)
    clu_ratio = (cached_clu_ratio if cached_clu_ratio > 0.5
                 else (ret.vCluRatio if ret.vCluRatio > 0.5 else 1.0))

    active = (self.speedcamSectionAvgControl and self.vehicleNaviCanControl and
              ret.vehicleNaviSectionActive and ret.vehicleNaviSpeed > 0)
    section_speed = int(round(ret.vehicleNaviSpeed)) if active else 0
    safety_factor = max(self.speedcamSafetyFactor, 0.5)
    target_ego_kph = section_speed * safety_factor * clu_ratio if active else 0.0

    section = self.section_average
    section.update(active, target_ego_kph, self.speedcam_time, self.totalDistance,
                   section_key=section_speed, auto_unlock=True)
    if not active:
      return

    ev4_sec = getattr(self, "ev4Section", None)
    ev4_rem = None
    if ev4_sec is not None and ev4_sec.get("entered") and ev4_sec.get("end", 0.0) > self.totalDistance:
      ev4_rem = ev4_sec["end"] - self.totalDistance

    allowance_ego = section.allowance_kph(self.speedcam_time, self.totalDistance, remaining_distance=ev4_rem)
    if allowance_ego > 0.0:
      desired_cluster_kph = allowance_ego / clu_ratio
      if 0.0 < self.speedcam_v_cruise < 250.0:
        desired_cluster_kph = min(desired_cluster_kph, self.speedcam_v_cruise)
      navi_speed = desired_cluster_kph / safety_factor
      if navi_speed > section_speed:
        # joongyu01: this unlocked target is already cluster km/h, but carrot_serv treats every section target as true speed
        # and divides by GpsSpeedRatio x vCluRatio (GpsSpeedCalib on). Pre-multiply so that conversion cancels; else ~6% fast.
        gps_ratio = getattr(self, "speedcamGpsRatio", 0.0)
        if gps_ratio > 0.0 and ret.vCluRatio > 0.5:
          navi_speed *= gps_ratio * ret.vCluRatio
        ret.vehicleNaviSpeed = float(navi_speed)

    # Preserve spot deceleration for start, intermediate, and end cameras so cameras are passed
    # at limit * safety_factor while allowing flexible speed inside the section.
    ret_speed_limit = float(getattr(ret, "speedLimit", 0.0))
    other_camera_active = (ret_speed_limit > 0 and abs(ret_speed_limit - section_speed) >= 1.0 and
                           ret.speedLimitDistance > 0.0)
    if not other_camera_active:
      ahead = [event["target"] - self.totalDistance for event in self.vehicleNaviEvents
               if event["type"] == "camera" and event["speed"] == section_speed and event["target"] > self.totalDistance]
      if ev4_rem is not None and ev4_rem <= EV4_SECTION_END_CAMERA_APPROACH_M:
        ahead.append(ev4_rem)
      if self.canfd_ev4_navi:
        if ahead:
          best = min(ahead)
          if ret.speedLimitDistance <= 0.0 or best < ret.speedLimitDistance:
            ret.speedLimitDistance = best
          if ret_speed_limit <= 0.0 and hasattr(ret, "speedLimit"):
            ret.speedLimit = section_speed
      else:
        ret.speedLimitDistance = min(ahead) if ahead else 0.0

  def _swallow_speedcam_accel(self, button_events):
    if not self.speedcam_accel_swallow:
      return button_events
    kept = []
    for event in button_events:
      if event.type == ButtonType.accelCruise:
        if not event.pressed:
          self.speedcam_accel_swallow = False
        continue
      kept.append(event)
    return kept

  def _update_blinker_stalks(self, ret):
    """Turn-signal lever (BLINKER_STALKS): presses (rising edges) into carState.*BlinkerStalkCount, position into blinkerLever."""
    if self.blinker_stalks is not None:
      left_stalk, right_stalk = bool(self.blinker_stalks["LEFT_BLINKER"]), bool(self.blinker_stalks["RIGHT_BLINKER"])
      if left_stalk and not self.left_stalk_prev:
        self.left_blinker_stalk_count = (self.left_blinker_stalk_count + 1) % 256
      if right_stalk and not self.right_stalk_prev:
        self.right_blinker_stalk_count = (self.right_blinker_stalk_count + 1) % 256
      self.left_stalk_prev, self.right_stalk_prev = left_stalk, right_stalk
      # *_TAP is set only in the one-touch detent; a latch passes through it for ~0.1 s (2026-10-04 lever test)
      tap = self.blinker_stalks["LEFT_BLINKER_TAP"] or self.blinker_stalks["RIGHT_BLINKER_TAP"]
      ret.blinkerLever = 1 if tap else 2 if (left_stalk or right_stalk) else 0
    ret.leftBlinkerStalkCount = self.left_blinker_stalk_count
    ret.rightBlinkerStalkCount = self.right_blinker_stalk_count

  def _hold_speedcam_decel(self, button_events, decel_long_press):
    """Always-on flexible section mode does not intercept cruise -; pass all events straight to cruise.py."""
    self.speedcam_decel_hold = False
    self.speedcam_decel_long_fired = False
    return button_events

  def _clear_vehicle_navi_events(self, *, keep_entered_section=False):
    self.vehicleNaviEvents = []
    self.ev4DeferredBumps = []
    ev4_section = getattr(self, "ev4Section", None)
    if not (keep_entered_section and ev4_section is not None and ev4_section.get("entered")):
      self.ev4Section = None
      self.ev4SectionMismatchNanos = None
    self.ev4NextSection = None
    self.vehicleNaviCameraTarget = None
    self.vehicleNaviCameraStatusEvent = None
    self.speedcam_policy.clear()
    if hasattr(self, "vehicleNaviGv80FarBumpTargets"):
      self.vehicleNaviGv80FarBumpTargets.clear()

  def _clear_vehicle_navi_curves(self):
    self.vehicleNaviCurves = []
    self.vehicleNaviRampCurves = []
    self.vehicleNaviJunctions = []
    self.vehicleNaviExitPoints = []
    self.vehicleNaviPassedExit = None
    self.vehicleNaviRampHoldSide = 0
    self.vehicleNaviRampHoldUntilNanos = 0
    self.vehicleNaviRampHoldTbtPosition = None
    self.vehicleNaviRampHoldTbtAnchor = None
    self.vehicleNaviRampHandoff = None
    self.vehicleNaviTbtExitNearOdom = None

  @staticmethod
  def _decode_hyundai_navi_curvature(value):
    """Decode Hyundai CAN-FD PROSHORT ptype=1 10-bit radius code: R ~= 3.8 * |v0 - 511| m (+left / -right)."""
    value = int(value)
    if not 0 <= value < 1023 or value == 511:
      return None
    coded = value - 511
    radius = abs(coded) * VEHICLE_NAVI_CURVE_RADIUS_SCALE
    return (1.0 / radius) if coded > 0 else (-1.0 / radius)

  @staticmethod
  def _decode_vehicle_navi_curve(values):
    if int(values.get("PROSHORT_PROFILE_TYPE", 0)) != 1:
      return None
    offset = int(values.get("PROSHORT_OFFSET", 8191))
    path_index = int(values.get("PROSHORT_PATH_INDEX", 63))
    distance = int(values.get("PROSHORT_DISTANCE", 1023))
    raw_curvature = int(values.get("PROSHORT_VALUE_0", 1023))
    if not 0 <= offset <= VEHICLE_NAVI_CURVE_MAX_DISTANCE or path_index in (0, 63):
      return None
    curvature = CarState._decode_hyundai_navi_curvature(raw_curvature)
    if curvature is None:
      return None
    return {
      "offset": offset,
      "path_index": path_index,
      "span": distance * VEHICLE_NAVI_CURVE_DISTANCE_FACTOR if 0 <= distance < 1023 else 0.0,
      "curvature": curvature,
      "raw_curvature": raw_curvature,
    }

  @staticmethod
  def _vehicle_navi_curve_reference_speed(curvature):
    abs_curv = abs(curvature)
    if abs_curv < 1e-7:
      return 250.0
    bp = VEHICLE_NAVI_CURVE_LOOKUP_BP
    vals = VEHICLE_NAVI_CURVE_LOOKUP_VALS
    if abs_curv >= bp[-1]:
      return vals[-1]
    for i in range(1, len(bp)):
      if abs_curv <= bp[i]:
        t = (abs_curv - bp[i - 1]) / (bp[i] - bp[i - 1])
        speed = vals[i - 1] + t * (vals[i] - vals[i - 1])
        return min(250.0, max(5.0, speed))
    return min(250.0, max(5.0, vals[-1]))

  def _add_vehicle_navi_curve(self, target_list, curve, *, is_ramp=False):
    target = self.totalDistance + curve["offset"]
    reference_speed = self._vehicle_navi_curve_reference_speed(curve["curvature"])
    # Straight / ultra-gentle highway samples (R >= 800 m, ref >= 150 km/h) never constrain speed;
    # storing them clogged the 64-slot buffer and evicted distant IC/JC loop ramps on arrival (000003a8 Dunnae IC).
    if reference_speed >= VEHICLE_NAVI_CURVE_MAX_STORED_SPEED:
      return
    # Ignore isolated sub-10 m turn-node discontinuities on main road, while keeping dense 10 m (dist=5) ramp samples on 0x098.
    short_spot = not is_ramp and 0.0 < curve["span"] < VEHICLE_NAVI_CURVE_SHORT_SPOT_MAX_DISTANCE
    if short_spot and reference_speed <= VEHICLE_NAVI_CURVE_SHORT_SPOT_MAX_SPEED:
      return
    nearest = min(target_list, key=lambda item: abs(item["target"] - target), default=None)
    if nearest is not None and abs(nearest["target"] - target) <= 2.0:
      nearest.update(target=target, span=curve["span"], curvature=curve["curvature"], speed=reference_speed)
    else:
      target_list.append({
        "target": target,
        "span": curve["span"],
        "curvature": curve["curvature"],
        "speed": reference_speed,
      })
    target_list.sort(key=lambda item: item["target"])
    while len(target_list) > VEHICLE_NAVI_MAX_CURVES:
      # Evict the gentlest (highest reference speed, farthest on ties) entry so sharp upcoming ramps are never dropped.
      drop_idx = max(range(len(target_list)), key=lambda i: (target_list[i]["speed"], target_list[i]["target"]))
      target_list.pop(drop_idx)

  @staticmethod
  def _decode_vehicle_navi_junction_zone(values):
    if int(values.get("PROSHORT_PROFILE_TYPE", 31)) != 16:
      return None
    v0 = int(values.get("PROSHORT_VALUE_0", 1023))
    if v0 not in (1, 2):
      return None
    offset = int(values.get("PROSHORT_OFFSET", 8191))
    if not 0 <= offset <= VEHICLE_NAVI_JUNCTION_MAX_DISTANCE:
      return None
    distance = int(values.get("PROSHORT_DISTANCE", 0))
    v1 = int(values.get("PROSHORT_VALUE_1", 0))
    return {
      "offset": offset,
      "path_index": int(values.get("PROSHORT_PATH_INDEX", 63)),
      "type": v0,
      "length": float(max(0, distance)) if 0 <= distance < 1023 else 0.0,
      "lane": (v1 >> 1) if 0 <= v1 < 1023 and (v1 >> 1) <= 255 else 0,
      "side": 0,
      "source": "taper",
    }

  @staticmethod
  def _decode_vehicle_navi_stub(values):
    offset = int(values.get("STUB_OFFSET", 8191))
    if not 0 <= offset <= VEHICLE_NAVI_JUNCTION_MAX_DISTANCE:
      return None
    btype = int(values.get("STUB_BRANCH_TYPE", 0xff))
    if btype not in (VEHICLE_NAVI_STUB_EXIT_BRANCH_TYPE, VEHICLE_NAVI_STUB_MERGE_BRANCH_TYPE):
      return None
    path_index = int(values.get("STUB_PATH_INDEX", 63))
    if path_index in (0, 63):
      return None
    turn_angle = float(values.get("STUB_TURN_ANGLE", 0.0))
    jtype = 1 if btype == VEHICLE_NAVI_STUB_EXIT_BRANCH_TYPE else 2
    if turn_angle > 0.0:
      side = 2
    elif turn_angle < 0.0:
      side = 1
    else:
      side = 0
    return {
      "offset": offset,
      "path_index": path_index,
      "type": jtype,
      "length": 0.0,
      "lane": 0,
      "side": side,
      "source": "stub",
    }

  def _record_vehicle_navi_exit_point(self, junction):
    # Keep raw exit branch points (stubs) and exit tapers with their own positions. The merged junction list
    # below folds a stub into a nearby taper and drops the branch position, so the earlier-exit lane-change
    # guard could not tell where an earlier exit actually leaves (Manjong JCT).
    if junction["type"] != 1:
      return
    source = 1 if junction["source"] == "stub" else 2
    position = self.totalDistance + junction["offset"]
    if not hasattr(self, "vehicleNaviExitPoints"):
      self.vehicleNaviExitPoints = []
    for point in self.vehicleNaviExitPoints:
      if point["source"] == source and abs(point["position"] - position) < 60.0:
        point["position"] = position
        point["length"] = junction["length"]
        if junction["side"] in (1, 2):
          point["side"] = junction["side"]
        return
    self.vehicleNaviExitPoints.append({"source": source, "side": junction["side"], "position": position,
                                       "length": junction["length"]})
    self.vehicleNaviExitPoints.sort(key=lambda item: item["position"])
    del self.vehicleNaviExitPoints[VEHICLE_NAVI_MAX_JUNCTIONS:]

  def _add_vehicle_navi_junction(self, junction):
    self._record_vehicle_navi_exit_point(junction)
    target = self.totalDistance + junction["offset"]
    length = junction["length"]
    end = target + max(30.0 if junction["source"] == "stub" else 0.0, length)
    jtype = junction["type"]
    if junction["source"] == "stub":
      nearby_tapers = [j for j in self.vehicleNaviJunctions
                       if j["type"] == jtype and j["source"] == "taper" and abs(j["start"] - target) <= 350.0]
      if nearby_tapers:
        nearest_taper = min(nearby_tapers, key=lambda j: abs(j["start"] - target))
        if junction["side"] in (1, 2):
          nearest_taper["side"] = junction["side"]
        return
      nearby_stubs = [j for j in self.vehicleNaviJunctions
                      if j["type"] == jtype and j["source"] == "stub" and abs(j["start"] - target) <= 50.0]
      if nearby_stubs:
        nearby_stubs[0].update(start=target, end=end, side=junction["side"] or nearby_stubs[0]["side"])
        return
    else:
      nearby_stubs = [j for j in self.vehicleNaviJunctions
                      if j["type"] == jtype and j["source"] == "stub" and abs(j["start"] - target) <= 350.0]
      inherited_side = next((j["side"] for j in sorted(nearby_stubs, key=lambda item: abs(item["start"] - target))
                             if j["side"] in (1, 2)), 0)
      if nearby_stubs:
        stub_set = set(map(id, nearby_stubs))
        self.vehicleNaviJunctions = [j for j in self.vehicleNaviJunctions if id(j) not in stub_set]
      nearby_tapers = [j for j in self.vehicleNaviJunctions
                       if j["type"] == jtype and j["source"] == "taper" and abs(j["start"] - target) <= 50.0]
      if nearby_tapers:
        nearby_tapers[0].update(
          start=target,
          end=max(nearby_tapers[0]["end"], end),
          lane=junction["lane"] or nearby_tapers[0]["lane"],
          side=inherited_side or nearby_tapers[0]["side"],
        )
        return
      junction = {**junction, "side": inherited_side or junction["side"]}

    self.vehicleNaviJunctions.append({
      "start": target,
      "end": end,
      "type": jtype,
      "side": junction["side"],
      "lane": junction["lane"],
      "source": junction["source"],
    })
    self.vehicleNaviJunctions.sort(key=lambda item: item["start"])
    del self.vehicleNaviJunctions[VEHICLE_NAVI_MAX_JUNCTIONS:]

  def _apply_vehicle_navi_curve_segment(self, segment, timestamp):
    self.vehicleNaviCurveSegmentTimestamp = timestamp
    route = segment["calculated_route"]
    path_index = segment["path_index"]
    if path_index in (0, 63) and route in (0, 1):
      route = 3
    if route == 1:
      if self.vehicleNaviCurveRouteState != 1 or self.vehicleNaviCurvePathIndex != path_index:
        self._clear_vehicle_navi_curves()
      self.vehicleNaviCurveRouteState = 1
      self.vehicleNaviCurveRouteActive = True
      self.vehicleNaviCurvePathIndex = path_index
    elif route == 0:
      if self.vehicleNaviCurveRouteState != 0 or self.vehicleNaviCurvePathIndex != path_index:
        self._clear_vehicle_navi_curves()
      self.vehicleNaviCurveRouteState = 0
      self.vehicleNaviCurveRouteActive = False
      self.vehicleNaviCurvePathIndex = path_index
    elif route == 2:
      promoted = self._vehicle_navi_ramp_curves_for_taken_exit(timestamp)
      self.vehicleNaviRouteResetTimestamp = timestamp
      self.vehicleNaviCurveRouteState = 2
      self.vehicleNaviCurveRouteActive = False
      self.vehicleNaviCurvePathIndex = None
      self._clear_vehicle_navi_curves()
      if promoted:
        self.vehicleNaviPromotedCurves = promoted
        self.vehicleNaviPromotedAt = (timestamp, self.totalDistance)
    else:
      self.vehicleNaviRouteResetTimestamp = timestamp
      self.vehicleNaviCurveRouteState = 3
      self.vehicleNaviCurveRouteActive = False
      self.vehicleNaviCurvePathIndex = None
      self._clear_vehicle_navi_curves()
      self.vehicleNaviPromotedCurves = []

  def _vehicle_navi_ramp_handoff_active(self, timestamp):
    handoff = getattr(self, "vehicleNaviRampHandoff", None)
    return (handoff is not None and 0 <= timestamp - handoff[0] <= VEHICLE_NAVI_RAMP_HOLD_NS and
            0 <= self.totalDistance - handoff[1] <= VEHICLE_NAVI_RAMP_PROMOTE_WINDOW_M)

  def _vehicle_navi_ramp_curves_for_taken_exit(self, timestamp):
    # Promote the armed ramp profile only when the car is demonstrably taking that exit: the ramp preview is armed
    # for a side (TBT exit or matching blinker) and the TBT exit itself was counted down to the diverge point.
    armed = self.vehicleNaviRampHoldSide in (1, 2) and (timestamp <= 0 or timestamp <= self.vehicleNaviRampHoldUntilNanos)
    near = getattr(self, "vehicleNaviTbtExitNearOdom", None)
    near_armed_exit = armed and near is not None and 0.0 <= self.totalDistance - near <= VEHICLE_NAVI_RAMP_PROMOTE_WINDOW_M
    if not (near_armed_exit or self._vehicle_navi_ramp_handoff_active(timestamp)):
      return []
    return [dict(curve) for curve in self.vehicleNaviRampCurves
            if curve["target"] + curve.get("span", 0.0) >= self.totalDistance]

  @staticmethod
  def _decode_ev4_navi_section(values):
    """EV4 0x094 section announcement -> (offset m, length m, limit kph, path index), else None."""
    if int(values.get("PROSHORT_PROFILE_TYPE", 31)) != 16 or int(values.get("PROSHORT_VALUE_0", 1023)) != 0:
      return None
    value_1 = int(values.get("PROSHORT_VALUE_1", 0))
    speed_code = value_1 >> 5
    offset = int(values.get("PROSHORT_OFFSET", 8191))
    length = int(values.get("PROSHORT_DISTANCE", 0)) * EV4_SECTION_DISTANCE_SCALE
    if value_1 & 0x1f or not 7 < speed_code <= 31:  # 35..150 km/h
      return None
    if not 0 < offset <= VEHICLE_NAVI_MAX_EVENT_DISTANCE or length <= 0:
      return None
    return offset, length, (speed_code - 1) * 5, int(values.get("PROSHORT_PATH_INDEX", 0))

  def _consume_vehicle_navi_proshort_values(self, values, timestamp, *, allow_ev4_section=False):
    if timestamp <= self.vehicleNaviRouteResetTimestamp:
      return
    ptype = int(values.get("PROSHORT_PROFILE_TYPE", 0))
    if ptype == 1:
      curve = self._decode_vehicle_navi_curve(values)
      if curve is not None:
        path_matches = self.vehicleNaviCurvePathIndex is None or curve["path_index"] == self.vehicleNaviCurvePathIndex
        if path_matches:
          self._add_vehicle_navi_curve(self.vehicleNaviCurves, curve, is_ramp=False)
    elif ptype == 16:
      junction = self._decode_vehicle_navi_junction_zone(values)
      if junction is not None:
        path_matches = self.vehicleNaviCurvePathIndex is None or junction["path_index"] == self.vehicleNaviCurvePathIndex
        if path_matches:
          self._add_vehicle_navi_junction(junction)
      elif allow_ev4_section and self.canfd_wrapped_navi_full:
        section = self._decode_ev4_navi_section(values)
        if section is not None:
          accepted = self._vehicle_navi_profile_allowed("camera", {"path_index": section[3]})
          self._log_ev4_section_notice(section, timestamp, accepted)
          if accepted:
            self._latch_ev4_navi_section(section)

  def _consume_vehicle_navi_proshort(self, cp):
    if self.navi_proshort_094 is not None and self.navi_proshort_msg in cp.ts_nanos:
      timestamp = self._vehicle_navi_curve_timestamp(cp, self.navi_proshort_msg)
      if timestamp > self.vehicleNaviProshortTimestamp:
        self.vehicleNaviProshortTimestamp = timestamp
        self._consume_vehicle_navi_proshort_values(self.navi_proshort_094, timestamp, allow_ev4_section=True)

    # Alternate 8-byte PROSHORT address (0x4B7, e.g., GV80): same bit layout as 0x4BA/0x094.
    if (self._is_alt_legacy_navi_arch() and
        len(cp.dat.get(0x4B7, b"")) == 8 and self.navi_proshort_4b7 is not None and
        LEGACY_NAVI_PROSHORT_4B7_MSG in cp.ts_nanos):
      timestamp_4b7 = self._vehicle_navi_curve_timestamp(cp, LEGACY_NAVI_PROSHORT_4B7_MSG)
      if timestamp_4b7 > self.vehicleNaviProshort4b7Timestamp:
        self.vehicleNaviProshort4b7Timestamp = timestamp_4b7
        self._consume_vehicle_navi_proshort_values(self.navi_proshort_4b7, timestamp_4b7, allow_ev4_section=False)

  def _consume_vehicle_navi_ramp_and_stub(self, cp):
    if self.navi_ramp_msg is not None and self.navi_ramp_098 is not None and self.navi_ramp_msg in cp.ts_nanos:
      timestamp = self._vehicle_navi_curve_timestamp(cp, self.navi_ramp_msg)
      if timestamp > self.vehicleNaviRampTimestamp:
        self.vehicleNaviRampTimestamp = timestamp
        if timestamp > self.vehicleNaviRouteResetTimestamp:
          curve = self._decode_vehicle_navi_curve(self.navi_ramp_098)
          if curve is not None and curve["path_index"] == 9 and self.vehicleNaviCurvePathIndex == 8:
            self._add_vehicle_navi_curve(self.vehicleNaviRampCurves, curve, is_ramp=True)

    # Alternate 8-byte ramp PROSHORT address (0x4B0, path=9, e.g., GV80): same layout as 0x098.
    if (self._is_alt_legacy_navi_arch() and
        len(cp.dat.get(0x4B0, b"")) == 8 and self.navi_ramp_4b0 is not None and
        LEGACY_NAVI_RAMP_4B0_MSG in cp.ts_nanos):
      timestamp_4b0 = self._vehicle_navi_curve_timestamp(cp, LEGACY_NAVI_RAMP_4B0_MSG)
      if timestamp_4b0 > self.vehicleNaviRamp4b0Timestamp:
        self.vehicleNaviRamp4b0Timestamp = timestamp_4b0
        if timestamp_4b0 > self.vehicleNaviRouteResetTimestamp:
          curve = self._decode_vehicle_navi_curve(self.navi_ramp_4b0)
          if curve is not None and curve["path_index"] == 9 and self.vehicleNaviCurvePathIndex == 8:
            self._add_vehicle_navi_curve(self.vehicleNaviRampCurves, curve, is_ramp=True)

    if self.navi_stub_09a is not None:
      # A navigation burst can end in MPP/empty padding. vl contains only that
      # last frame; consume every accepted receipt without promoting MPP to TBT.
      latest = self.vehicleNaviStubTimestamp
      for timestamp, values in self._vehicle_navi_stub_batch(cp, self.navi_stub_msg):
        if timestamp <= max(self.vehicleNaviStubTimestamp, self.vehicleNaviRouteResetTimestamp):
          continue
        latest = max(latest, timestamp)
        stub = self._decode_vehicle_navi_stub(values)
        if stub is not None and (self.vehicleNaviCurvePathIndex is None or stub["path_index"] == self.vehicleNaviCurvePathIndex):
          self._add_vehicle_navi_junction(stub)
      self.vehicleNaviStubTimestamp = latest

  @staticmethod
  def _vehicle_navi_stub_batch(cp, name):
    address, size = (0x09A, 24) if name == CANFD_NAVI_STUB_MSG else (0x4BF, 8)
    state = cp.message_states.get(address)
    values = cp.vl_all.get(name, {})
    count = len(values.get("STUB_OFFSET", ()))
    # Parser timestamps and vl_all contain only accepted frames, in the same
    # order. Do not align a truncated timestamp ring with a larger value batch.
    if state is None or state.size != size or count == 0 or count > len(state.timestamps):
      return
    if any(len(v) != count for v in values.values()):
      return
    now = cp._last_update_nanos
    for i, timestamp in enumerate(list(state.timestamps)[-count:]):
      if timestamp > 0 and 0 <= now - timestamp <= VEHICLE_NAVI_HDA_TIMEOUT_NS:
        yield timestamp, {key: samples[i] for key, samples in values.items()}

  def _vehicle_navi_hda_state(self, cp):
    if self.hda_info_4a3 is None or self.hda_info_msg not in cp.ts_nanos:
      return 0, 0, False
    ts = self._vehicle_navi_curve_timestamp(cp, self.hda_info_msg)
    now = getattr(cp, "_last_update_nanos", ts)
    if ts <= 0 or not (0 <= now - ts <= VEHICLE_NAVI_HDA_TIMEOUT_NS):
      return 0, 0, False
    return int(self.hda_info_4a3.get("LinkClass", 0)), int(self.hda_info_4a3.get("Frwinfo", 0)), True

  def _update_vehicle_navi_junction_output(self, ret, link_class, frw_info, hda_fresh):
    self.vehicleNaviExitPoints = [p for p in getattr(self, "vehicleNaviExitPoints", [])
                                  if p["position"] + p["length"] >= self.totalDistance - 60.0]
    ret.vehicleNaviExitPoints = [{"source": p["source"], "side": p["side"], "distance": float(p["position"] - self.totalDistance),
                                  "length": float(p["length"])} for p in self.vehicleNaviExitPoints]
    passed_exits = [j for j in self.vehicleNaviJunctions
                    if j["end"] < self.totalDistance and j["type"] == 1 and j["side"] in (1, 2)]
    if passed_exits:
      last = max(passed_exits, key=lambda j: j["end"])
      self.vehicleNaviPassedExit = (last["side"], last["end"])
    self.vehicleNaviJunctions = [j for j in self.vehicleNaviJunctions if j["end"] >= self.totalDistance]
    road_ok = hda_fresh and link_class in VEHICLE_NAVI_CURVE_ALLOWED_LINK_CLASSES
    if road_ok and self.vehicleNaviCurveRouteState in (0, 1):
      candidates = [j for j in self.vehicleNaviJunctions if j["start"] - self.totalDistance <= 600.0]
      if candidates:
        best = min(candidates, key=lambda j: (max(0.0, j["start"] - self.totalDistance), 0 if j["source"] == "taper" else 1))
        ret.vehicleNaviJunctionType = best["type"]
        ret.vehicleNaviJunctionSide = best["side"]
        ret.vehicleNaviJunctionDistance = float(max(0.0, best["start"] - self.totalDistance))
        ret.vehicleNaviJunctionLane = best["lane"]
        return
    if hda_fresh and link_class in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES and frw_info in VEHICLE_NAVI_RAMP_FRWINFO_VALUES:
      ret.vehicleNaviJunctionType = 1
      ret.vehicleNaviJunctionSide = 0
      ret.vehicleNaviJunctionDistance = 500.0
      ret.vehicleNaviJunctionLane = 0

  def _update_vehicle_navi_curve_output(self, ret, link_class, frw_info, hda_fresh, now_ns=0, *, tbt_pending=False):
    self.vehicleNaviCurves = [
      curve for curve in self.vehicleNaviCurves if curve["target"] + curve.get("span", 0.0) >= self.totalDistance
    ]
    self.vehicleNaviRampCurves = [
      curve for curve in self.vehicleNaviRampCurves if curve["target"] + curve.get("span", 0.0) >= self.totalDistance
    ]
    self.vehicleNaviPromotedCurves = [
      curve for curve in getattr(self, "vehicleNaviPromotedCurves", [])
      if curve["target"] + curve.get("span", 0.0) >= self.totalDistance
    ]
    curve_road_allowed = hda_fresh and link_class in VEHICLE_NAVI_CURVE_ALLOWED_LINK_CLASSES
    ret.vehicleNaviCurveRoadAllowed = curve_road_allowed
    ret.vehicleNaviCurveRouteActive = self.vehicleNaviCurveRouteActive
    ret.vehicleNaviCurveRouteState = self.vehicleNaviCurveRouteState
    ret.vehicleNaviFrwInfo = frw_info if curve_road_allowed else 0
    promoted_at = getattr(self, "vehicleNaviPromotedAt", None)
    if (not curve_road_allowed or not self.vehicleNaviRampCurveControl or
        (promoted_at is not None and (now_ns - promoted_at[0] > VEHICLE_NAVI_RAMP_PROMOTED_TIMEOUT_NS or
                                     self.totalDistance - promoted_at[1] > VEHICLE_NAVI_RAMP_PROMOTE_WINDOW_M))):
      self.vehicleNaviPromotedCurves = []
    if not curve_road_allowed or self.vehicleNaviCurveRouteState not in (0, 1):
      self.vehicleNaviRampHoldSide = 0
      self.vehicleNaviRampHoldUntilNanos = 0
      self.vehicleNaviRampHandoff = None
      if curve_road_allowed and self.vehicleNaviCurveRouteState == 2 and self.vehicleNaviPromotedCurves:
        # Between the exit's horizon reset and the new path's 0x099/0x094, the promoted ramp profile is all we know.
        self._emit_vehicle_navi_curve(ret, [(curve, True) for curve in self.vehicleNaviPromotedCurves])
      return

    candidates_raw = [(curve, False) for curve in self.vehicleNaviCurves]
    candidates_raw.extend((curve, True) for curve in self.vehicleNaviPromotedCurves)
    left_blinker = bool(getattr(ret, "leftBlinker", False))
    right_blinker = bool(getattr(ret, "rightBlinker", False))
    both_blinkers = left_blinker and right_blinker
    single_blinker = left_blinker != right_blinker
    blinker_side = 1 if left_blinker else (2 if right_blinker else 0)
    upcoming_exits = [j for j in self.vehicleNaviJunctions
                      if j["type"] == 1 and j["end"] >= self.totalDistance and j["start"] - self.totalDistance <= 600.0]
    expected_exit = next((j for j in upcoming_exits if j["side"] in (1, 2)), None)
    expected_exit_side = expected_exit["side"] if expected_exit is not None else 0

    tbt_turn_info = int(getattr(ret, "vehicleNaviTurnInfo", 0))
    tbt_turn_dist = float(getattr(ret, "vehicleNaviTurnDistance", 0.0))
    tbt_exit_side = 1 if tbt_turn_info == 3 else (2 if tbt_turn_info == 4 else 0)
    tbt_has_guidance = tbt_turn_info > 0
    # FrwInfo alone cannot identify the exit associated with a short TBT prompt.
    tbt_matches_exit = (
      expected_exit is not None and tbt_exit_side == expected_exit_side and
      0 <= tbt_turn_dist <= VEHICLE_NAVI_RAMP_TBT_MAX_DISTANCE and
      abs(tbt_turn_dist - max(0.0, expected_exit["start"] - self.totalDistance)) <= VEHICLE_NAVI_RAMP_TBT_JUNCTION_TOLERANCE
    )
    if not tbt_matches_exit and expected_exit is None and tbt_exit_side in (1, 2):
      # No lane zone/stub for this exit: accept the TBT exit when the MPP ramp profile starts at its diverge.
      tbt_point = self.totalDistance + tbt_turn_dist
      ramp_starts_at_tbt = any(tbt_point - VEHICLE_NAVI_RAMP_TBT_ONLY_START_BEFORE_M <= curve["target"] <=
                               tbt_point + VEHICLE_NAVI_RAMP_TBT_ONLY_START_AFTER_M for curve in self.vehicleNaviRampCurves)
      # The junction list is pruned after this runs, so an exit ending in this very frame is still in it.
      passed = [(j["side"], j["end"]) for j in self.vehicleNaviJunctions
                if j["type"] == 1 and j["side"] in (1, 2) and j["end"] < self.totalDistance]
      if getattr(self, "vehicleNaviPassedExit", None) is not None:
        passed.append(self.vehicleNaviPassedExit)
      other_side_exit_just_passed = any(side != tbt_exit_side and
                                        self.totalDistance - end <= VEHICLE_NAVI_RAMP_TBT_ONLY_PASSED_EXIT_M
                                        for side, end in passed)
      tbt_matches_exit = (self.vehicleNaviCurveRouteState == 0 and frw_info in VEHICLE_NAVI_RAMP_FRWINFO_VALUES and
                          0 <= tbt_turn_dist <= VEHICLE_NAVI_RAMP_TBT_ONLY_MAX_DISTANCE and ramp_starts_at_tbt and
                          not other_side_exit_just_passed)
    # Suppress highway lane-change blinker false triggers when active 0x2A3 TBT is guiding straight (9) or elsewhere.
    tbt_suppresses_blinker = tbt_pending or (tbt_has_guidance and not tbt_matches_exit)

    in_ramp_zone = frw_info in VEHICLE_NAVI_RAMP_FRWINFO_VALUES
    # On the EV4 mainline a matching blinker can also be a lane change. Wait
    # for a ramp link before using the blinker alone to admit a ramp profile.
    on_ramp = link_class in (2, 3)
    blinker_matches_exit = ((on_ramp or not self.canfd_ev4_navi) and not tbt_suppresses_blinker and single_blinker and
                            expected_exit_side in (1, 2) and blinker_side == expected_exit_side)

    # Compare odometer-relative turn points so the countdown alone cannot invalidate the hold.
    tbt_position = self.totalDistance + tbt_turn_dist
    tbt_anchor = (self.vehicleNaviTbtAnchorKey, self.vehicleNaviTbtAnchorOdom) if self.vehicleNaviTbtAnchorKey is not None else None
    same_held_tbt_exit = (
      self.vehicleNaviRampHoldTbtPosition is not None and
      tbt_exit_side == self.vehicleNaviRampHoldSide and
      (abs(tbt_position - self.vehicleNaviRampHoldTbtPosition) <= VEHICLE_NAVI_RAMP_TBT_HOLD_POSITION_TOLERANCE or
       (tbt_anchor is not None and tbt_anchor == self.vehicleNaviRampHoldTbtAnchor))
    )

    manual_hold_left_ramp = self.canfd_ev4_navi and not on_ramp and self.vehicleNaviRampHoldTbtPosition is None
    if not self.vehicleNaviRampCurveControl or both_blinkers or manual_hold_left_ramp:
      self.vehicleNaviRampHoldSide = 0
      self.vehicleNaviRampHoldUntilNanos = 0
      self.vehicleNaviRampHandoff = None
    elif self.vehicleNaviRampHoldSide in (1, 2):
      if (single_blinker and blinker_side != self.vehicleNaviRampHoldSide and not same_held_tbt_exit) or (
          expected_exit_side in (1, 2) and expected_exit_side != self.vehicleNaviRampHoldSide):
        self.vehicleNaviRampHoldSide = 0
        self.vehicleNaviRampHoldUntilNanos = 0
        self.vehicleNaviRampHandoff = None

    direct_arm = bool(self.vehicleNaviRampCurveControl and not both_blinkers and in_ramp_zone and
                      (tbt_matches_exit or blinker_matches_exit))
    if direct_arm:
      if not same_held_tbt_exit:
        self.vehicleNaviRampHandoff = None
        self.vehicleNaviTbtExitNearOdom = None
      self.vehicleNaviRampHoldTbtPosition = tbt_position if tbt_matches_exit else None
      self.vehicleNaviRampHoldTbtAnchor = tbt_anchor if tbt_matches_exit else None
      self.vehicleNaviRampHoldSide = tbt_exit_side if tbt_matches_exit else blinker_side
      self.vehicleNaviRampHoldUntilNanos = (now_ns + VEHICLE_NAVI_RAMP_HOLD_NS) if now_ns > 0 else 0
      ramp_armed = True
    else:
      hold_active = bool(self.vehicleNaviRampCurveControl and self.vehicleNaviRampHoldSide in (1, 2) and
                         now_ns > 0 and now_ns <= self.vehicleNaviRampHoldUntilNanos)
      if not hold_active and not self._vehicle_navi_ramp_handoff_active(now_ns):
        self.vehicleNaviRampHoldSide = 0
        self.vehicleNaviRampHoldUntilNanos = 0
        self.vehicleNaviRampHandoff = None
      ramp_armed = hold_active

    # Some loop connectors still report LinkClass 1. A near countdown to the
    # same armed exit, followed by yaw toward it as the fork warning clears,
    # bridges the time until the next horizon arrives.
    yaw = float(getattr(ret, "yawRate", 0.0))
    turning_toward_exit = yaw * (1.0 if tbt_exit_side == 1 else -1.0) >= VEHICLE_NAVI_RAMP_ENTRY_YAW_RAD_S
    if ramp_armed and same_held_tbt_exit and 0 <= tbt_turn_dist <= VEHICLE_NAVI_RAMP_PROMOTE_TBT_NEAR_M:
      self.vehicleNaviTbtExitNearOdom = self.totalDistance
    if (self.canfd_ev4_navi and ramp_armed and same_held_tbt_exit and
        0 <= tbt_turn_dist <= VEHICLE_NAVI_RAMP_ENTRY_NEAR_M and
        (on_ramp or (not in_ramp_zone and turning_toward_exit)) and self.vehicleNaviRampHandoff is None):
      self.vehicleNaviRampHandoff = (now_ns, self.totalDistance)
    if ramp_armed or self._vehicle_navi_ramp_handoff_active(now_ns):
      candidates_raw.extend((curve, True) for curve in self.vehicleNaviRampCurves)
    self._emit_vehicle_navi_curve(ret, candidates_raw)

  def _emit_vehicle_navi_curve(self, ret, candidates_raw):
    candidates = []
    for curve, is_ramp in candidates_raw:
      if curve["speed"] >= 250.0:
        continue
      distance = max(0.0, curve["target"] - self.totalDistance)
      target_speed = max(self.vehicleNaviCurveLowerLimit, curve["speed"] * self.vehicleNaviCurveSpeedFactor)
      safe_speed = target_speed / CV.MS_TO_KPH
      decel_distance = max(0.0, distance - safe_speed * self.vehicleNaviCurveControlEnd)
      preview_speed = math.sqrt(safe_speed ** 2 + 2.0 * self.vehicleNaviCurveDecelRate * decel_distance) * CV.MS_TO_KPH
      candidates.append((preview_speed, distance, target_speed, curve, is_ramp))

    if candidates:
      _, distance, target_speed, curve, is_ramp = min(candidates, key=lambda item: item[0])
      ret.vehicleNaviCurveDistance = distance
      ret.vehicleNaviCurveSpeed = curve["speed"]
      ret.vehicleNaviCurveTargetSpeed = target_speed
      ret.vehicleNaviCurveCurvature = curve["curvature"]
      ret.vehicleNaviCurveIsRamp = is_ramp

  @staticmethod
  def _decode_vehicle_navi_tbt(values, link_class=0):
    """Decode Hyundai/Kia CAN-FD 0x2A3 (HU_CLU_PE_02) TBT into Carrot xTurnInfo (1..8) and meters."""
    display_type = int(values.get("TBT_DISPLAY_TYPE", 0))
    side_street = int(values.get("TBT_SIDE_STREET", 0))
    is_carplay_tbt = side_street == 0xFFFF
    direction = int(values.get("TBT_DIRECTION", 0))
    bar_level = int(values.get("TBT_BAR_GRAPH_LEVEL", 0))
    raw_dist = int(values.get("TBT_DISTANCE_TURN_POINT", 0xFFFF))
    scale = int(values.get("TBT_SCALE", 0))
    dec = int(values.get("TBT_DIST_DECIMAL", 0))
    next_raw = int(values.get("TBT_NEXT_DISTANCE", 0xFFFF))
    next_scale = int(values.get("TBT_NEXT_SCALE", 0xF))
    next_dec = int(values.get("TBT_NEXT_DIST_DECIMAL", 0))

    # 0x08=compass(no route), 0x09=recalculating, 0x03=arrived, 0x02=off-route/unmapped
    if display_type in VEHICLE_NAVI_TBT_INACTIVE_TYPES or raw_dist == 0xFFFF or scale not in (0, 1):
      return None

    if scale == 1:
      if dec > 9:
        return None
      dist_m = raw_dist * 1000.0 + dec * 100.0
      step_m = 100.0
    else:
      dist_m = float(raw_dist)
      if is_carplay_tbt:
        step_m = 5.0
      else:
        step_m = 100.0 if raw_dist >= 300 else (10.0 if raw_dist >= 10 else 5.0)

    if next_raw == 0xFFFF or next_scale not in (0, 1) or (next_scale == 1 and next_dec > 9):
      next_dist_m = 0.0
    elif next_scale == 1:
      next_dist_m = next_raw * 1000.0 + next_dec * 100.0
    else:
      next_dist_m = float(next_raw)

    # Verified EV4/ccNC 0x2A3 TBT_DISPLAY_TYPE -> Carrot xTurnInfo mapping (fail-closed on unknown codes).
    # Verified straight/underpass/overpass/waypoint/highway-continuation codes emit turn_info=9
    # (straight NOO guidance only; ATC steering/decel stays completely off, no false TG/turn icons).
    # In CarPlay TMap projection (TBT_SIDE_STREET == 0xFFFF), 0x41 means straight continuation (NOT left fork),
    # so we emit turn_info=9, and 0x93/0x95 are right IC/JC exit/curved ramps (turn_info=4).
    if display_type == 0x46:  # city turn left
      turn_info = 1
    elif display_type == 0x47:  # slight left / left branch
      turn_info = 3 if link_class in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES else 1
    elif not is_carplay_tbt and display_type in VEHICLE_NAVI_STOCK_ROUNDABOUT_TYPES:
      turn_info = 10
    elif is_carplay_tbt and display_type in (0x44, 0x45, 0x66):
      # TMap roundabout guidance: right bypass, left exit, or traverse. Publish
      # the maneuver for navigation without arming ordinary turn/fork control.
      turn_info = 10
    elif display_type in (0x43, 0x63):  # city turn right (0x63: compound right-then-left, verified 000003a8 seg7)
      turn_info = 2
    elif display_type == 0x51 or (display_type == 0x2C and direction == 0x0C):
      # Stock-navi overpass right side-road exit (0x51 far -> 0x2C dir=0x0C close, verified 000003a6 seg2..7):
      # fork right on controlled-access roads, city slight-right branch on surface roads (same pattern as 0x47).
      turn_info = 4 if link_class in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES else 2
    elif display_type == 0x41:  # CarPlay TMap straight continuation vs stock-navi highway fork left
      turn_info = 9 if is_carplay_tbt else 3
    elif display_type == 0x42:  # highway JC/IC fork right; on surface roads CarPlay TMap uses 0x42 for slight right
      turn_info = 2 if (is_carplay_tbt and link_class not in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES) else 4
    elif display_type in (0x93, 0x95, 0xA1, 0xA4, 0x11):  # highway JC/IC fork right, entry/exit/loop ramp right
      turn_info = 4
    elif display_type == 0x0D:  # close-range highway/ramp branch graphic (direction = 7.5 deg steps clockwise)
      # TBT_BAR_GRAPH_LEVEL is a distance progress bar (0..15), NOT fork side: 000003a6 seg43 sent
      # dir=0x2D (-22.5 deg, left fork after 0x47) with bar_level=3, which previously flipped left -> right.
      if direction == 0x00:
        turn_info = 3
      elif 0x20 <= direction <= 0x2F:  # left-side branch (verified 0x2A=-45 deg, 0x2D=-22.5 deg after 0x47)
        turn_info = 3 if link_class in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES else 1
      elif direction == 0x03:  # right-side branch (+22.5 deg after 0x42/0xA1/0x30)
        turn_info = 4
      else:
        turn_info = 9
    elif display_type in (0xB2, 0x30):  # tollgate (TG)
      turn_info = 6
    elif display_type == 0x48:  # U-turn (Carrot xTurnInfo=7: straight + stop-speed, no left-turn steering)
      # On a freeway/IC/JC link a 0x48 is a ~180 deg loop connector, never a stop-and-turn U-turn: 0000039c (11/30
      # 21:55) braked to a 1 km/h target and 7 km/h actual on an IC ramp. Keep NOO guidance and let curve control
      # (vNAVI 0x094/0x098, vision) set the loop speed.
      turn_info = 9 if link_class in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES else 7
    elif display_type in (0x70, 0x72):  # destination approach (Carrot xTurnInfo=8: arrive)
      turn_info = 8
    elif display_type in (0x2C, 0x2E, 0x4C, 0x54, 0x58, 0x5B, 0x73, 0x77, 0xB7):
      # Stock-navi straight / underpass / overpass / tunnel / waypoint / highway continuation:
      # keep ATC completely off while exposing straight NOO guidance (same as CarPlay 0x41).
      turn_info = 9
    else:
      return None

    return {
      "turn_info": turn_info,
      "dist_m": dist_m,
      "step_m": step_m,
      "next_dist_m": next_dist_m,
      "display_type": display_type,
      "carplay": is_carplay_tbt,
    }

  @staticmethod
  def _stock_vehicle_navi_tbt_bias(raw_dist, v_ego):
    """Expected true-minus-displayed distance right after a stock-navi 0x2A3 value steps down."""
    if raw_dist >= 1000.0:
      return VEHICLE_NAVI_TBT_STOCK_KM_BIAS_M
    if raw_dist >= 300.0:
      return max(VEHICLE_NAVI_TBT_STOCK_100M_MIN_BIAS_M,
                 VEHICLE_NAVI_TBT_STOCK_100M_BIAS_M - VEHICLE_NAVI_TBT_STOCK_100M_LAG_S * max(0.0, v_ego))
    if raw_dist >= 10.0:
      return VEHICLE_NAVI_TBT_STOCK_10M_BIAS_M
    return 0.0

  def _vehicle_navi_carplay_tbt_pending(self, values, timestamp):
    display_type = int(values.get("TBT_DISPLAY_TYPE", 0))
    distance = int(values.get("TBT_DISTANCE_TURN_POINT", 0xFFFF))
    key = (display_type, distance) if (
      int(values.get("TBT_SIDE_STREET", 0)) == 0xFFFF and int(values.get("TBT_SCALE", 0)) == 0 and
      display_type not in VEHICLE_NAVI_TBT_INACTIVE_TYPES and 0 <= distance <= VEHICLE_NAVI_TBT_CARPLAY_TRANSITION_DISTANCE_M
    ) else None

    previous = self.vehicleNaviCarPlayTbtKey
    if key != previous:
      # A reused short distance belongs to the previous icon until the distance changes or
      # another CAN frame confirms it. Track unknown icons too: they can precede a known turn.
      reused_distance = (key is not None and previous is not None and key[1] == previous[1] and
                         0 < timestamp - self.vehicleNaviCarPlayTbtTimestamp <= VEHICLE_NAVI_TBT_TIMEOUT_NS)
      self.vehicleNaviCarPlayTbtConfirmAfter = timestamp + VEHICLE_NAVI_TBT_CARPLAY_TRANSITION_CONFIRM_NS if reused_distance else 0
      self.vehicleNaviCarPlayTbtKey = key
    self.vehicleNaviCarPlayTbtTimestamp = timestamp
    return key is not None and timestamp < self.vehicleNaviCarPlayTbtConfirmAfter

  def _update_vehicle_navi_tbt(self, cp, ret, link_class):
    # Other CAN-FD models can carry the same ECAN TBT protocol. Keep its
    # optional receiver separate from their existing 32-byte camera DBC.
    dedicated = getattr(self, "vehicle_navi_tbt_parser", None)
    if dedicated is not None:
      cp = dedicated
      navi_tbt = cp.vl[CANFD_NAVI_TBT_MSG]
    else:
      navi_tbt = getattr(self, "navi_tbt_2a3", None)
    if navi_tbt is None or CANFD_NAVI_TBT_MSG not in cp.ts_nanos:
      self.vehicleNaviTbtAnchorKey = None
      self.vehicleNaviCarPlayTbtKey = None
      return False
    dat = cp.dat.get(0x2A3, b"")
    if len(dat) != 24 or dat[3:8] != b"\x00\x00\x00\x00\x00" or dat[22:24] != b"\x00\x00":
      self.vehicleNaviTbtAnchorKey = None
      self.vehicleNaviCarPlayTbtKey = None
      return False
    ts = self._vehicle_navi_message_timestamp(cp, CANFD_NAVI_TBT_MSG)
    now = getattr(cp, "_last_update_nanos", ts)
    if ts <= 0 or not (0 <= now - ts <= VEHICLE_NAVI_TBT_TIMEOUT_NS):
      self.vehicleNaviTbtAnchorKey = None
      self.vehicleNaviCarPlayTbtKey = None
      return False
    pending = self._vehicle_navi_carplay_tbt_pending(navi_tbt, ts)
    ret.vehicleNaviTurnSource = 1  # Explicit TBT owns even unknown/cancel/pending icons.
    # Only decoding is receipt-bound. Freshness, CarPlay pending, odometry
    # and roundabout transitions still run on every control tick.
    decode_key = (ts, dat, link_class)
    if decode_key != self._tbt_decode_key:
      self._tbt_decoded = self._decode_vehicle_navi_tbt(navi_tbt, link_class)
      self._tbt_decode_key = decode_key
    decoded = self._tbt_decoded
    if decoded is not None and decoded["display_type"] in VEHICLE_NAVI_STOCK_ROUNDABOUT_TYPES and not self.canfd_ev4_navi:
      decoded = None
    if pending or decoded is None:
      self.vehicleNaviTbtAnchorKey = None
      # Keep the raw icon available to CarrotServ's existing hold for a prior city turn.
      ret.vehicleNaviTurnDisplayType = int(navi_tbt.get("TBT_DISPLAY_TYPE", 0))
      return pending
    raw_dist = decoded["dist_m"]
    previous = self.vehicleNaviTbtAnchorKey
    if previous is not None and previous[3] != decoded["carplay"]:
      previous = None
    if not decoded["carplay"] and decoded["display_type"] == 0x43 and previous is not None and previous[0] == 10:
      # EV4 000003ac: stock guidance switches from 0x60/0x69 to a short 0x43 at the roundabout entry.
      # Keep the same exit guidance through the link-class transition. A distance jump starts a new turn.
      entering = (previous[1] in VEHICLE_NAVI_STOCK_ROUNDABOUT_TYPES and
                  previous[2] <= VEHICLE_NAVI_ROUNDABOUT_ENTRY_MAX_M and link_class == VEHICLE_NAVI_ROUNDABOUT_LINK_CLASS)
      exiting = previous[1] == 0x43 and raw_dist < previous[2] + VEHICLE_NAVI_ROUNDABOUT_NEW_TURN_JUMP_M
      if raw_dist <= VEHICLE_NAVI_ROUNDABOUT_EXIT_MAX_M and (entering or exiting):
        decoded = {**decoded, "turn_info": 10}
    key = (decoded["turn_info"], decoded["display_type"], int(round(raw_dist)), decoded["carplay"])
    if key != previous:
      # Only a genuine step-down of the same maneuver marks a rounding boundary; a fresh or changed maneuver
      # (or CarPlay's 1 m countdown) is anchored at the displayed value.
      stepped_down = previous is not None and previous[:2] == key[:2] and previous[2] > key[2]
      bias = 0.0
      if stepped_down and not decoded["carplay"] and self.canfd_ev4_navi:
        bias = self._stock_vehicle_navi_tbt_bias(raw_dist, float(getattr(ret, "vEgo", 0.0)))
      self.vehicleNaviTbtAnchorKey = key
      self.vehicleNaviTbtAnchorDist = raw_dist + bias
      self.vehicleNaviTbtAnchorOdom = self.totalDistance
    traveled = max(0.0, self.totalDistance - self.vehicleNaviTbtAnchorOdom)
    floor_dist = max(0.0, raw_dist - decoded["step_m"])
    if decoded["carplay"] and traveled > max(VEHICLE_NAVI_TBT_CARPLAY_STALE_MIN_M, 2.0 * decoded["step_m"]):
      floor_dist = 0.0  # frozen CarPlay distance: the displayed value no longer bounds the real one
    interp_dist = max(floor_dist, self.vehicleNaviTbtAnchorDist - traveled)
    ret.vehicleNaviTurnInfo = decoded["turn_info"]
    ret.vehicleNaviTurnDistance = float(interp_dist)
    ret.vehicleNaviTurnNextDistance = float(decoded["next_dist_m"])
    ret.vehicleNaviTurnDisplayType = decoded["display_type"]
    ret.vehicleNaviAvailable = True
    return False

  def _vehicle_navi_section_route_exits_early(self, ret):
    # The route leaves a known EV4 section before its end camera: no average can be measured, so no cap.
    section = getattr(self, "ev4Section", None)
    if section is None or "end" not in section:
      return False
    turn_info = int(getattr(ret, "vehicleNaviTurnInfo", -1))
    if turn_info not in VEHICLE_NAVI_ROUTE_EXIT_TURN_INFOS:
      return False
    turn_point = self.totalDistance + max(0.0, float(getattr(ret, "vehicleNaviTurnDistance", 0.0)))
    return turn_point <= section["end"] - VEHICLE_NAVI_SECTION_ROUTE_EXIT_MARGIN_M

  def _clear_vehicle_navi_route_filtered_events(self):
    if self.vehicleNaviCanControl < 2:
      return

    filtered_types = ("bump",) if self.vehicleNaviCanControl == 2 else ("camera", "bump")
    self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents if event["type"] not in filtered_types]
    if self.vehicleNaviCameraStatusEvent is not None and self.vehicleNaviCameraStatusEvent not in self.vehicleNaviEvents:
      self.vehicleNaviCameraStatusEvent = None
      self.vehicleNaviCameraTarget = None
    if self.vehicleNaviCanControl == 3:
      self._clear_vehicle_navi_speed_zone()

  def _clear_vehicle_navi_school_zone(self):
    self.vehicleNaviSchoolZoneActive = False
    self.vehicleNaviSchoolZoneStartDistance = self.totalDistance
    self.vehicleNaviSchoolZoneUsesCameraStatus = False
    self.vehicleNaviSchoolZoneUsesNaviStatus = False
    self.vehicleNaviSchoolZoneLostNanos = None

  def _update_ev4_navi_status(self, cp, cp_alt):
    # EV4 never reports MapSource=2 for school zones on E-CAN 0x364. Its A-CAN
    # 0x380/24B shows the cluster limit (byte 12) and warning code (byte 10).
    previous = getattr(self, "ev4NaviStatus", None)
    self.ev4NaviStatus = None
    if not self.canfd_ev4_navi or not self.is_metric:
      return
    if not self._pv5_navi_message_fresh(cp, cp_alt, CANFD_NAVI_STATUS_MSG, 0x380, 24):
      return
    raw = cp_alt.dat.get(0x380, b"")
    self.ev4NaviStatus = (raw[12], raw[10])
    if raw[10] == EV4_NAVI_SECTION_ALERT and self.ev4NaviStatus != previous:
      now_ns = cp._last_update_nanos
      cam_pass_ns = getattr(self, "vehicleNaviLastCamPassNanos", 0)
      notice = getattr(self, "ev4SectionNotice", None)
      self._log_ev4_section("status_alert", now_ns, speed_kph=raw[12],
                           camera_end_ns=cam_pass_ns or None, camera_speed_kph=getattr(self, "vehicleNaviLastCamPassSpeed", 0.0),
                           merge_pending=getattr(self, "vehicleNaviMergePending", False),
                           last_merge_ns=getattr(self, "vehicleNaviMergeNanos", 0) or None,
                           last_notice_ns=notice[2] if notice is not None else None,
                           has_candidate=self.ev4Section is not None)

  def _log_ev4_section(self, action, now_ns, **fields):
    cloudlog.event("ev4_vnavi_section", action=action, can_mono_ns=now_ns,
                   distance_m=round(self.totalDistance, 1), **fields)

  def _log_ev4_section_notice(self, section, timestamp, accepted):
    offset, length, speed, path = section
    key = (length, speed, path, accepted)
    start = self.totalDistance + offset
    previous = getattr(self, "ev4SectionNotice", None)
    if previous is None or previous[0] != key or abs(previous[1] - start) > EV4_SECTION_START_SYNC_MARGIN:
      self._log_ev4_section("announcement", timestamp, start_in_m=offset, length_m=length,
                           speed_kph=speed, path_index=path, accepted=accepted)
    self.ev4SectionNotice = (key, start, timestamp)

  def _log_ev4_section_control(self, now_ns, speed):
    previous = getattr(self, "ev4SectionControlSpeed", 0.0)
    if speed != previous:
      self._log_ev4_section("control_started" if speed else "control_ended", now_ns,
                           speed_kph=speed or previous)
      self.ev4SectionControlSpeed = speed

  def _clear_vehicle_navi_speed_zone(self):
    self.vehicleNaviSpeedZoneActive = False
    self.vehicleNaviSpeedZoneSpeed = 0.0
    self.vehicleNaviSpeedZoneUsesPosition = False
    self.vehicleNaviSpeedZoneUsesNaviStatus = False
    self.vehicleNaviSpeedZoneLostNanos = None
    self.vehicleNaviSectionMergeIgnored = False

  def _update_vehicle_navi_merge_and_cam_state(self, link_class, hda_fresh, cam_active, cam_speed, now_ns):
    if hda_fresh:
      prev_lc = getattr(self, "vehicleNaviPrevLinkClass", None)
      if prev_lc is not None and prev_lc != link_class:
        ramp_to_main = prev_lc in (2, 3) and link_class not in (2, 3)
        non_freeway_to_freeway = prev_lc in (0, 4, 5) and link_class == 1
        if self.canfd_ev4_navi:
          self._log_ev4_section("link_changed", now_ns, from_class=prev_lc, to_class=link_class,
                               merge=ramp_to_main or non_freeway_to_freeway, left_freeway=prev_lc == 1 and link_class != 1)
        if ramp_to_main or non_freeway_to_freeway:
          self.vehicleNaviMergePending = True
          self.vehicleNaviMergeDistance = self.totalDistance
          self.vehicleNaviMergeNanos = now_ns
          self.vehicleNaviLastCamPassDist = None
          self.vehicleNaviLastCamPassSpeed = 0.0
          self.vehicleNaviLastCamPassNanos = 0
          if cam_active:
            self.vehicleNaviCamWarnStartDist = self.totalDistance
            self.vehicleNaviCamWarnStartNanos = now_ns
      self.vehicleNaviPrevLinkClass = link_class

    if getattr(self, "vehicleNaviMergePending", False):
      dist_since_merge = self.totalDistance - getattr(self, "vehicleNaviMergeDistance", self.totalDistance)
      ns_since_merge = (now_ns - getattr(self, "vehicleNaviMergeNanos", now_ns)) if now_ns > 0 and getattr(self, "vehicleNaviMergeNanos", 0) > 0 else 0
      if dist_since_merge > VEHICLE_NAVI_MERGE_SECTION_WINDOW_M or ns_since_merge > VEHICLE_NAVI_MERGE_SECTION_WINDOW_NS:
        self.vehicleNaviMergePending = False

    prev_cam_active = getattr(self, "vehicleNaviCamWarnActive", False)
    prev_cam_speed = getattr(self, "vehicleNaviCamWarnSpeed", 0.0)
    if cam_active:
      if not prev_cam_active or (cam_speed > 0 and prev_cam_speed > 0 and abs(cam_speed - prev_cam_speed) >= 1.0):
        self.vehicleNaviCamWarnStartDist = self.totalDistance
        self.vehicleNaviCamWarnStartNanos = now_ns
      self.vehicleNaviCamWarnActive = True
      if cam_speed > 0:
        self.vehicleNaviCamWarnSpeed = cam_speed
    elif prev_cam_active:
      if self.canfd_ev4_navi:
        # A falling warning is evidence to correlate with the route, not proof of passage.
        self._log_ev4_section("camera_warning_ended", now_ns, speed_kph=prev_cam_speed,
                             hda_fresh=hda_fresh, link_class=link_class, merge_pending=getattr(self, "vehicleNaviMergePending", False))
      self.vehicleNaviLastCamPassDist = self.totalDistance
      self.vehicleNaviLastCamPassSpeed = prev_cam_speed
      self.vehicleNaviLastCamPassNanos = now_ns
      self.vehicleNaviCamWarnActive = False
      self.vehicleNaviCamWarnSpeed = 0.0
      if getattr(self, "vehicleNaviMergePending", False):
        self.vehicleNaviMergePending = False

  def _vehicle_navi_start_cam_passed_recently(self, section_speed, now_ns):
    last_dist = getattr(self, "vehicleNaviLastCamPassDist", None)
    if last_dist is None:
      return False
    dist_since = self.totalDistance - last_dist
    if not (0.0 <= dist_since <= EV4_SECTION_START_CAM_CONFIRM_DIST):
      return False
    last_ns = getattr(self, "vehicleNaviLastCamPassNanos", 0)
    if now_ns > 0 and last_ns > 0 and not (0 <= now_ns - last_ns <= EV4_SECTION_START_CAM_CONFIRM_NS):
      return False
    last_speed = getattr(self, "vehicleNaviLastCamPassSpeed", 0.0)
    return last_speed <= 0 or section_speed <= 0 or abs(last_speed - section_speed) < 1.0

  def _vehicle_navi_start_cam_approached(self, section_speed, now_ns):
    if self._vehicle_navi_start_cam_passed_recently(section_speed, now_ns):
      return True
    if not getattr(self, "vehicleNaviCamWarnActive", False):
      return False
    warn_speed = getattr(self, "vehicleNaviCamWarnSpeed", 0.0)
    if warn_speed > 0 and section_speed > 0 and abs(warn_speed - section_speed) >= 1.0:
      return False
    warn_dist = self.totalDistance - getattr(self, "vehicleNaviCamWarnStartDist", self.totalDistance)
    warn_ns = (now_ns - getattr(self, "vehicleNaviCamWarnStartNanos", now_ns)) if now_ns > 0 and getattr(self, "vehicleNaviCamWarnStartNanos", 0) > 0 else 0
    return warn_dist >= VEHICLE_NAVI_START_CAM_MIN_APPROACH_M or warn_ns >= VEHICLE_NAVI_START_CAM_MIN_APPROACH_NS

  def _vehicle_navi_recent_merge_without_start_cam(self, section_speed, now_ns):
    if not getattr(self, "vehicleNaviMergePending", False):
      return False
    return not self._vehicle_navi_start_cam_approached(section_speed, now_ns)

  def _finish_ev4_navi_section(self):
    finished_speed = self.ev4Section["speed"] if self.ev4Section is not None else 0.0
    self.ev4Section = self.ev4NextSection
    self.ev4NextSection = None
    self.ev4SectionMismatchNanos = None
    if (finished_speed > 0 and self.vehicleNaviSpeedZoneActive and
        getattr(self, "vehicleNaviSpeedZoneUsesNaviStatus", False) and
        abs(self.vehicleNaviSpeedZoneSpeed - finished_speed) < 1.0):
      self._clear_vehicle_navi_speed_zone()

  def _latch_ev4_navi_section(self, section):
    offset, length, speed, _ = section
    start = self.totalDistance + offset
    same_pending = (self.ev4Section is not None and not self.ev4Section.get("entered") and
                    self.ev4Section["speed"] == speed and abs(self.ev4Section["start"] - start) <= 200.0)
    cam_now_matching = (getattr(self, "ev4_map_cam_active", False) and
                        (self.ev4_map_cam_speed == 0 or abs(self.ev4_map_cam_speed - speed) < 1.0))
    candidate = {
      "start": start,
      "end": start + length,
      "speed": speed,
      "entered": False,
      "end_snapped": False,
      "start_cam_seen": (self.ev4Section.get("start_cam_seen", False) if same_pending else False) or cam_now_matching,
      "hda_seen_before_start": self.ev4Section.get("hda_seen_before_start", False) if same_pending else False,
    }
    if (self.ev4Section is not None and
        (self.ev4Section.get("entered") or self.totalDistance >= self.ev4Section["start"]) and
        start > self.ev4Section["end"] - 100.0):
      self.ev4NextSection = candidate
    else:
      self.ev4Section = candidate
      self.ev4NextSection = None
      self.ev4SectionMismatchNanos = None

  def _update_ev4_navi_section(self, cp, ret=None, speed_limit_cam=False):
    """Latch a 0x094 section announcement and report whether the car is inside it now."""
    if not self.canfd_ev4_navi:
      return False
    hda_cam_active = bool(speed_limit_cam)
    hda_cam_speed = float(getattr(ret, "speedLimit", 0.0)) if ret is not None else 0.0
    hda_road_limit = 0.0
    hda_fresh = False
    hda_now = getattr(cp, "_last_update_nanos", 0)
    if self.hda_info_4a3 is not None and self.hda_info_msg in getattr(cp, "ts_nanos", {}):
      hda_ts = self._vehicle_navi_message_timestamp(cp, self.hda_info_msg)
      hda_now = getattr(cp, "_last_update_nanos", hda_ts)
      if hda_ts > 0 and 0 <= hda_now - hda_ts <= VEHICLE_NAVI_HDA_TIMEOUT_NS:
        hda_fresh = True
        raw_spd = int(self.hda_info_4a3.get("SPEED_LIMIT", 0))
        if 0 < raw_spd < 255:
          hda_road_limit = raw_spd * (1.0 if self.is_metric else CV.MPH_TO_KPH)
        if not hda_cam_active and int(self.hda_info_4a3.get("MapSource", 0)) == 2:
          hda_cam_active = True
          if hda_cam_speed <= 0:
            hda_cam_speed = hda_road_limit

    map_cam_falling = self.ev4_map_cam_active and not hda_cam_active
    prev_cam_speed = self.ev4_map_cam_speed
    self.ev4_map_cam_active = hda_cam_active
    if hda_cam_active and hda_cam_speed > 0:
      self.ev4_map_cam_speed = hda_cam_speed
    elif not hda_cam_active:
      self.ev4_map_cam_speed = 0.0

    timestamp = self._vehicle_navi_message_timestamp(cp, CANFD_NAVI_PROSHORT_MSG)
    if self.navi_proshort_094 is not None and timestamp > self.vehicleNaviProshortTimestamp:
      self.vehicleNaviProshortTimestamp = timestamp
      section = self._decode_ev4_navi_section(self.navi_proshort_094)
      if section is not None:
        accepted = timestamp > self.vehicleNaviRouteResetTimestamp and self._vehicle_navi_profile_allowed("camera", {"path_index": section[3]})
        self._log_ev4_section_notice(section, timestamp, accepted)
        if accepted:
          self._latch_ev4_navi_section(section)

    if self.ev4Section is None:
      return False
    if not self.vehicleNaviCanControl:
      self.ev4Section = None
      self.ev4NextSection = None
      self.ev4SectionMismatchNanos = None
      return False
    while self.ev4Section is not None and self.totalDistance >= self.ev4Section["end"]:
      self._finish_ev4_navi_section()
    if self.ev4Section is None:
      return False

    if not self.ev4Section.get("entered"):
      if (hda_fresh and
          self.ev4Section["start"] - EV4_SECTION_START_CAM_APPROACH_MARGIN <= self.totalDistance < self.ev4Section["start"]):
        self.ev4Section["hda_seen_before_start"] = True
      if hda_cam_active and (hda_cam_speed == 0 or abs(hda_cam_speed - self.ev4Section["speed"]) < 1.0):
        self.ev4Section["start_cam_seen"] = True

    if map_cam_falling and (prev_cam_speed == 0 or abs(prev_cam_speed - self.ev4Section["speed"]) < 1.0):
      if ((self.ev4Section.get("entered") or self.totalDistance >= self.ev4Section["start"]) and
          abs(self.totalDistance - self.ev4Section["end"]) <= EV4_SECTION_END_SYNC_MARGIN):
        self._finish_ev4_navi_section()
        if self.ev4Section is None:
          return False
      elif (not self.ev4Section.get("entered") and
            abs(self.totalDistance - self.ev4Section["start"]) <= EV4_SECTION_START_SYNC_MARGIN):
        delta = self.totalDistance - self.ev4Section["start"]
        self.ev4Section["start"] = self.totalDistance
        self.ev4Section["start_cam_seen"] = True
        self.ev4Section["entered"] = True
        if not self.ev4Section.get("end_snapped"):
          self.ev4Section["end"] += delta

    if self.totalDistance < self.ev4Section["start"]:
      # The announcement often arrives on the approach road or ramp, whose
      # limit differs (40/70/90 before 90/80 sections on 2026-11-22).
      return False
    if not self.ev4Section.get("entered"):
      # If live 0x364 was observed approaching the start gate without ever showing
      # the start camera warning (MapSource=2), or the car merged without passing
      # a start camera, do not activate section-average control.
      if (self.ev4Section.get("hda_seen_before_start") and not self.ev4Section.get("start_cam_seen")) or \
         (not self.ev4Section.get("start_cam_seen") and
          self._vehicle_navi_recent_merge_without_start_cam(self.ev4Section["speed"], hda_now)):
        if self.totalDistance >= self.ev4Section["start"] + EV4_SECTION_START_SYNC_MARGIN:
          self._finish_ev4_navi_section()
        return False
    self.ev4Section["entered"] = True
    status_limit = self.ev4NaviStatus[0] if self.ev4NaviStatus is not None else 0
    limit = status_limit if status_limit > 0 else hda_road_limit
    if limit and abs(limit - self.ev4Section["speed"]) >= 1.0:
      now = cp._last_update_nanos
      if self.ev4SectionMismatchNanos is None:
        self.ev4SectionMismatchNanos = now
      elif now - self.ev4SectionMismatchNanos >= EV4_SECTION_LIMIT_MISMATCH_NS:
        self._finish_ev4_navi_section()
      return False
    self.ev4SectionMismatchNanos = None
    return True

  def _ev4_navi_status_zone_ended(self, speed, lost_attr, now):
    status = self.ev4NaviStatus
    if status is None or status[0] not in (0, speed):
      return True
    if status[0] == speed or status[1] != 0:
      setattr(self, lost_attr, None)
      return False
    lost = getattr(self, lost_attr)
    if lost is None:
      setattr(self, lost_attr, now)
      return False
    return now - lost >= VEHICLE_NAVI_SCHOOL_ZONE_EV4_RELEASE_NS

  def _is_alt_legacy_navi_arch(self):
    # 표준 세그먼트(0x4B9)를 쓰지 않고 대체 POSITION(0x4DE) 또는 세그먼트(0x4B5)를
    # 수신하는 현대·기아·제네시스 CAN FD 순정내비 아키텍처 여부.
    return (not self.canfd_wrapped_navi and not self.canfd_ev4_navi and
            not self.vehicleNaviSegment4b9Seen and
            (self.vehicleNaviPosition4deSeen or self.vehicleNaviSegment4b5Seen))

  def _gv80_update_road_horizon(self, start_distance, road_class):
    # 0x4B4/0x4B5 호라이즌(전방 구간별 도로등급)에 한 구간을 반영한다. 새 구간 시작점보다
    # 뒤(15m 여유)에 있는 옛 항목은 새 항목이 대체하므로 버리되, 현재 위치를
    # 커버하는 가장 최근 항목은 새 구간이 시작되기 전까지 현재 등급의 근거라
    # 버리지 않는다. 새 구간은 항상 현재 위치보다 앞에서 시작하므로, 커버
    # 항목을 지우면 그 사이 구간에서 현재 등급이 불명(None)이 된다.
    if road_class <= 0:
      return
    cover = None
    for entry in self.vehicleNaviRoadHorizon:
      if entry[0] <= self.totalDistance:
        cover = entry
    horizon = [entry for entry in self.vehicleNaviRoadHorizon if entry[0] < start_distance - 15.0]
    if cover is not None and cover not in horizon:
      horizon.append(cover)
    horizon.append((start_distance, road_class))
    horizon.sort(key=lambda entry: entry[0])
    behind = [i for i, entry in enumerate(horizon) if entry[0] <= self.totalDistance]
    if len(behind) > 1:
      horizon = horizon[behind[-1]:]
    if len(horizon) > 32:
      # 앞쪽(현재 위치와 가까운 미래)부터 남긴다. 먼 미래를 남기고 가까운
      # 등급 경계를 버리면, 그 경계를 지날 때 현재 등급을 잘못 읽는다.
      horizon = horizon[:32]
    self.vehicleNaviRoadHorizon = horizon

  def _gv80_current_road_class(self):
    # 현재 주행 지점의 도로등급. 커버하는 호라이즌 항목이 없으면 None(불명).
    current = None
    for start_distance, road_class in self.vehicleNaviRoadHorizon:
      if start_distance > self.totalDistance:
        break
      current = road_class
    return current

  def _gv80_bump_output_allowed(self):
    # 방지턱 출력 게이트: 지금 달리는 도로가 생활·이면도로(등급 6)이거나
    # 스쿨존일 때만 허용한다. 큰 도로(등급 1·4·5)의 종류6은 전수 유령이었고
    # 실물은 전부 등급 6·스쿨존에서만 나왔다 (2026-11-22~23 전수 검증).
    if self.vehicleNaviSchoolZoneActive:
      return True
    return self._gv80_current_road_class() == 6

  def _gv80_bump_event_allowed(self, event, v_ego, on_controlled_access_road, speed_limit=0.0):
    # 기본 허용(등급 6 또는 스쿨존) 외에, 보조간선/해안도로 등 등급 5(FRC 5)에서는
    # 비고속·비자동차전용도로·제한속도 60 미만이며 250m 이내로 근접 재확인(reconfirmed)된
    # 실물 방지턱만 허용한다. 단일 버스트 유령(9/9건)을 차단하고 재확인 실물(3/3건)만 통과
    # (2026-11-26 217세그먼트 IMU 충격 실측).
    if self._gv80_bump_output_allowed():
      return True
    if on_controlled_access_road or self._gv80_current_road_class() != 5:
      return False
    if speed_limit >= VEHICLE_NAVI_GV80_FRC5_BUMP_MAX_SPEED_LIMIT:
      return False
    if not event.get("reconfirmed", False):
      return False
    min_offset = event.get("min_offset", event["target"] - self.totalDistance)
    return (v_ego <= VEHICLE_NAVI_GV80_FRC5_BUMP_MAX_SPEED and
            min_offset <= VEHICLE_NAVI_GV80_FRC5_BUMP_MAX_MIN_OFFSET)

  def _gv80_prune_bumps_on_reset(self, road_class_4b4):
    # 0x4B4 path_index == 0 리셋 시 직진·완만 주행(직전 3초 최대 |조향각| < 60°)이고
    # 큰 도로(FRC 1~4) 진입이 아니면 호라이즌 재동기화로 보고 방지턱 큐를 보존한다.
    # 실제 교차로 회전·유턴 또는 큰 도로 진입 시에는 120m 이내 방지턱과 그 뒤 60m 이내로
    # 연쇄 연결된 연속 쌍(최대 180m)만 보존하고 옛 경로의 먼 잔여물은 버린다.
    steer_hist = getattr(self, "vehicleNaviGv80SteerHistory", None)
    max_abs_steer = max(steer_hist, default=0.0) if steer_hist else 0.0
    major_road_entry = 1 <= road_class_4b4 <= 4
    if max_abs_steer < VEHICLE_NAVI_GV80_RESET_TURN_STEER_DEG and not major_road_entry:
      return

    keep_ids = set()
    last_kept_target = None
    for event in self.vehicleNaviEvents:
      if event["type"] != "bump":
        continue
      dist = event["target"] - self.totalDistance
      if dist <= VEHICLE_NAVI_GV80_BUMP_RESET_KEEP_DISTANCE:
        keep_ids.add(id(event))
        last_kept_target = event["target"]
      elif (last_kept_target is not None and
            event["target"] - last_kept_target <= VEHICLE_NAVI_GV80_BUMP_PAIR_CHAIN_GAP and
            dist <= VEHICLE_NAVI_GV80_BUMP_PAIR_MAX_KEEP):
        keep_ids.add(id(event))
        last_kept_target = event["target"]

    self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents
                              if event["type"] != "bump" or id(event) in keep_ids]

  def _pv5_navi_message_fresh(self, cp, parser, name, address, size):
    if parser is None:
      return False
    timestamp = self._vehicle_navi_message_timestamp(parser, name)
    age = cp._last_update_nanos - timestamp
    return (timestamp > 0 and 0 <= age <= CANFD_NAVI_STATUS_TIMEOUT_NS and
            not parser.bus_timeout and len(parser.dat.get(address, b"")) == size)

  def _cluster_speed_limit(self, cp, cp_cam):
    # The road-limit sign the cluster shows (CCNC 0x162 SPEEDLIMIT, 0 = blank). 0x4A3 carries no road limit on
    # LinkClass 0/5 roads, where this sign is the only one (12-14 rlogs). The cached dict keeps its last values when
    # 0x162 stops, so require a fresh frame.
    if self.ccnc_0x162 is None or not self._pv5_navi_message_fresh(cp, cp_cam, "CCNC_0x162", 0x162, 32):
      return 0.
    raw = self.ccnc_0x162.get("SPEEDLIMIT", 0)
    return float(raw if self.is_metric else raw * CV.MPH_TO_KPH) if 0 < raw < 255 else 0.

  def _update_pv5_camera_warning(self, cp, cp_alt):
    # A-CAN 0x380 bit 6 pulses for about five seconds; neither its falling
    # edge nor byte value 0x04 proves passage. Finish an associated distance
    # event by traveled distance, then consume its map warning so it cannot
    # restart a virtual distance or claim the next same-speed preview.
    event = self.vehicleNaviCameraStatusEvent
    if event is not None and event["target"] <= self.totalDistance:
      self.pv5_completed_camera_speed = event["speed"]
      self.vehicleNaviEvents = [candidate for candidate in self.vehicleNaviEvents if candidate is not event]
      self.vehicleNaviCameraStatusEvent = None

    fresh = (self._pv5_navi_message_fresh(cp, cp, CANFD_HDA_INFO_MSG, 0x364, 16) and
             self._pv5_navi_message_fresh(cp, cp_alt, CANFD_NAVI_STATUS_MSG, 0x380, 24) and
             self.hda_info_4a3 is not None and self.navi_status_380 is not None)
    speed = self.hda_info_4a3["SPEED_LIMIT"] * (1 if self.is_metric else CV.MPH_TO_KPH) if fresh else 0
    map_warning = fresh and int(self.hda_info_4a3["MapSource"]) == 2 and 0 < self.hda_info_4a3["SPEED_LIMIT"] < 255
    previous_speed = self.vehicleNaviCameraStatusSpeed or self.pv5_completed_camera_speed
    if not map_warning or (previous_speed and speed != previous_speed):
      # PV5 has no decoded current-route/path signal. Stored distance alone
      # cannot authorize control after navigation cancels or changes its warning.
      # Flush every camera, including future previews, and consume the cached
      # profile so it cannot reinsert the old route's distance in this update.
      self.vehicleNaviEvents = [candidate for candidate in self.vehicleNaviEvents if candidate["type"] != "camera"]
      self.vehicleNaviCameraStatusEvent = None
      self.vehicleNaviCameraTarget = None
      self.vehicleNaviCameraStatusTarget = None
      self.vehicleNaviCameraStatusSpeed = 0
      profile_event = (self._classify_vehicle_navi_profile(self._decode_vehicle_navi_profile(self.navi_profile_4be))
                       if self.navi_profile_4be is not None else None)
      if profile_event is not None and profile_event[0] == "camera":
        self.vehicleNaviProfileTimestamp = max(self.vehicleNaviProfileTimestamp,
                                             self._vehicle_navi_message_timestamp(cp, self.navi_profile_msg))

    if not fresh:
      return False
    if not map_warning or speed != self.pv5_completed_camera_speed:
      self.pv5_completed_camera_speed = 0
    return map_warning and self.pv5_completed_camera_speed == 0

  def _update_pv5_navi_section(self, cp, cp_alt):
    # PV5 byte 10 bit 4 pulses at entry and again within the section (about
    # five seconds in the 2026-09-07 logs). Latch only its
    # rising edge, and require fresh, agreeing navigation limits to retain it.
    status_valid = self._pv5_navi_message_fresh(cp, cp_alt, CANFD_NAVI_STATUS_MSG, 0x380, 24)
    hda_valid = self._pv5_navi_message_fresh(cp, cp, CANFD_HDA_INFO_MSG, 0x364, 16)
    if not status_valid or not hda_valid or self.navi_status_380 is None or self.hda_info_4a3 is None:
      self._clear_vehicle_navi_speed_zone()
      # After a dropout, observe an alert-low frame before accepting a new
      # rising edge. A repeated old high must not resurrect a released cap.
      self.pv5_section_start_prev = True
      return

    start = bool(self.navi_status_380["SECTION_ALERT"])
    rising = start and not self.pv5_section_start_prev
    self.pv5_section_start_prev = start
    speed = int(self.navi_status_380["SPEED_LIMIT"])
    valid_limit = (30 < speed <= 150 and speed % 5 == 0 and
                   speed == int(self.hda_info_4a3["SPEED_LIMIT"]) and
                   int(self.hda_info_4a3["MapSource"]) == 2)
    if not self.vehicleNaviCanControl or not valid_limit:
      self._clear_vehicle_navi_speed_zone()
      return

    speed_kph = speed if self.is_metric else speed * CV.MPH_TO_KPH
    if self.vehicleNaviSpeedZoneActive and speed_kph != self.vehicleNaviSpeedZoneSpeed:
      self._clear_vehicle_navi_speed_zone()
    if rising:
      now_ns = getattr(cp, "_last_update_nanos", 0)
      if not self.vehicleNaviSpeedZoneActive:
        self.vehicleNaviSectionMergeIgnored = self._vehicle_navi_recent_merge_without_start_cam(speed_kph, now_ns)
        if not self.vehicleNaviSectionMergeIgnored:
          self.vehicleNaviMergePending = False
      self.vehicleNaviSpeedZoneActive = True
      self.vehicleNaviSpeedZoneSpeed = speed_kph

  @staticmethod
  def _vehicle_navi_curve_timestamp(cp, name):
    address, size = NAVI_CURVE_LAYOUTS[name]
    if len(cp.dat.get(address, b"")) != size:
      return 0
    stamp = CarState._vehicle_navi_message_timestamp(cp, name)
    now = getattr(cp, "_last_update_nanos", 0)
    return stamp if stamp > 0 and 0 <= now - stamp <= VEHICLE_NAVI_HDA_TIMEOUT_NS else 0

  @staticmethod
  def _vehicle_navi_message_timestamp(cp, name):
    return max(cp.ts_nanos.get(name, {}).values(), default=0)

  @staticmethod
  def _decode_vehicle_navi_segment(values):
    raw = sum(int(values.get(f"BYTE_{i + 1}", 0)) << (i * 8) for i in range(8))
    return {
      "offset": raw & 0x1fff,
      "path_index": (raw >> 13) & 0x3f,
      "calculated_route": (raw >> 22) & 0x3,
      "functional_road_class": (raw >> 24) & 0x7,
    }

  def _update_vehicle_navi_segment_road_horizon(self, segment, *, reset=False, path_changed=False):
    # 0x099/0x4B9 ADASIS SEGMENT streams future horizon segments up to ~2 km ahead (offset m).
    # Track functional_road_class by distance so a distant expressway segment (e.g. offset=1248 m, FRC=1)
    # does not mark the car's current surface road as controlled-access and purge upcoming speed bumps.
    road_class = segment["functional_road_class"]
    offset = segment["offset"]
    horizon = getattr(self, "vehicleNaviSegmentRoadHorizon", None)
    if horizon is None:
      horizon = []
      self.vehicleNaviSegmentRoadHorizon = horizon
    if reset:
      self.vehicleNaviSegmentRoadHorizon = [(self.totalDistance, road_class)] if road_class != 7 else []
      self.vehicleNaviRoadClass = road_class if road_class != 7 else 7
      return
    if path_changed:
      self.vehicleNaviSegmentRoadHorizon = []
      self.vehicleNaviRoadClass = 7
      horizon = self.vehicleNaviSegmentRoadHorizon
    if road_class == 7 or offset == VEHICLE_NAVI_POSITION_INVALID_OFFSET:
      return
    start_distance = self.totalDistance + max(0.0, float(offset))
    cover = None
    for entry in horizon:
      if entry[0] <= self.totalDistance:
        cover = entry
    new_horizon = [entry for entry in horizon if abs(entry[0] - start_distance) >= 15.0]
    if cover is not None and cover[0] < start_distance and cover not in new_horizon:
      new_horizon.append(cover)
    new_horizon.append((start_distance, road_class))
    new_horizon.sort(key=lambda entry: entry[0])
    behind = [i for i, entry in enumerate(new_horizon) if entry[0] <= self.totalDistance]
    if len(behind) > 1:
      new_horizon = new_horizon[behind[-1]:]
    if len(new_horizon) > 32:
      new_horizon = new_horizon[:32]
    self.vehicleNaviSegmentRoadHorizon = new_horizon

  def _sync_vehicle_navi_segment_road_class(self):
    horizon = getattr(self, "vehicleNaviSegmentRoadHorizon", None)
    if not horizon:
      return
    behind = [i for i, entry in enumerate(horizon) if entry[0] <= self.totalDistance]
    if not behind:
      return
    if len(behind) > 1:
      horizon[:] = horizon[behind[-1]:]
    self.vehicleNaviRoadClass = horizon[0][1]

  def _vehicle_navi_is_controlled_access_road(self):
    link_class = int(self.hda_info_4a3.get("LinkClass", 0)) if self.hda_info_4a3 is not None else 0
    return (link_class in VEHICLE_NAVI_CONTROLLED_ACCESS_LINK_CLASSES or
            self.vehicleNaviRoadClass in VEHICLE_NAVI_CONTROLLED_ACCESS_ROAD_CLASSES)

  @staticmethod
  def _decode_canfd_profile_slot1(raw):
    if not raw or len(raw) < 24:
      return None
    slot1 = raw[16:24]
    if slot1 in (b"\xff" * 8, b"\x00" * 8):
      return None
    u = int.from_bytes(slot1, "little")
    return {
      "PROLONG_VALUE": u & 0xffffffff,
      "PROLONG_OFFSET": (u >> 32) & 0x1fff,
      "PROLONG_CYCLIC_COUNTER": (u >> 45) & 0x3,
      "PROLONG_UPDATE": (u >> 47) & 0x1,
      "PROLONG_PATH_INDEX": (u >> 48) & 0x3f,
      "PROLONG_PROFILE_TYPE": (u >> 54) & 0x1f,
    }

  @staticmethod
  def _decode_vehicle_navi_profile(values):
    return {
      "value": int(values.get("PROLONG_VALUE", 0xffffffff)),
      "offset": int(values.get("PROLONG_OFFSET", 8191)),
      "counter": int(values.get("PROLONG_CYCLIC_COUNTER", 0)),
      "update": int(values.get("PROLONG_UPDATE", 0)),
      "path_index": int(values.get("PROLONG_PATH_INDEX", 0)),
      "profile_type": int(values.get("PROLONG_PROFILE_TYPE", 31)),
    }

  def _vehicle_navi_profile_on_active_path(self, profile):
    path_index = profile["path_index"]
    if path_index == 63:
      return False
    if self.vehicleNaviRoutePathIndex is not None:
      return path_index in (0, self.vehicleNaviRoutePathIndex)
    # On EV4/ccNC wrapped ADASIS (0x093), path_index=8 is the MPP mainline and
    # path_index>=9 are off-ramp/side-road branch sub-paths.
    if (self.canfd_ev4_navi or self.canfd_wrapped_navi) and path_index > 8:
      return False
    return True

  def _vehicle_navi_profile_allowed(self, event_type, profile):
    if not self.vehicleNaviCanControl:
      return False

    # Mode 1 accepts mainline/MPP profiles while rejecting off-path branch stubs
    # (e.g. path_index=9 off-ramp cameras). Mode 2 route-gates bumps, and mode 3
    # route-gates cameras and bumps to an active calculated route reported by the
    # segment message (0x4B9; or 0x4B5 on the 0x4B5/0x4B8/0x4DE navi family).
    route_required = (self.vehicleNaviCanControl == 3 or
                      (self.vehicleNaviCanControl == 2 and event_type == "bump"))
    if not route_required:
      return self._vehicle_navi_profile_on_active_path(profile)
    return (self.vehicleNaviRouteState == 1 and
            profile["path_index"] == self.vehicleNaviRoutePathIndex)

  @staticmethod
  def _classify_vehicle_navi_profile(profile):
    if profile["profile_type"] != 16:
      return None

    value = profile["value"]
    if 0 < value <= 0x1ff:
      kind = value & 0xf
      speed_code = value >> 4
      if kind == 7 and profile["offset"] == 0 and 1 < speed_code <= 31:
        return "speed_limit_zone", (speed_code - 1) * 5, kind

    if not 0 < profile["offset"] <= VEHICLE_NAVI_MAX_EVENT_DISTANCE:
      return None
    if value == 6:
      return "bump", 0, 6
    if value == 9:
      return "school_zone", 30, 9

    if not 0 < value <= 0x1ff:
      return None
    kind = value & 0xf
    speed_code = value >> 4
    if kind not in VEHICLE_NAVI_CAMERA_KINDS or not 1 < speed_code <= 31:
      return None
    return "camera", (speed_code - 1) * 5, kind

  def _handle_vehicle_navi_profile(self, values, timestamp, ret, speed_limit_cam, on_controlled_access_road,
                                   hda_fresh=False, now_ns=0):
    profile = self._decode_vehicle_navi_profile(values)
    if (not self.canfd_wrapped_navi and profile["profile_type"] == 16 and
        timestamp > self.vehicleNaviRouteResetTimestamp and
        self._vehicle_navi_profile_on_active_path(profile)):
      self.speedcam_policy.add_preview(profile["value"], profile["offset"], self.totalDistance)
    event = self._classify_vehicle_navi_profile(profile)
    if event is not None and timestamp > self.vehicleNaviRouteResetTimestamp:
      if event[0] == "speed_limit_zone":
        if self.vehicleNaviZoneControlSupported:
          # 0x4B5/0x4DE 계열의 종류7은 구간단속이 아니라 일반 제한속도 변경 알림이라 구간
          # 래치에 쓰지 않는다. 구간 판정에는 유효한 0x4DE POSITION이 필요하다.
          # 아래 스쿨존(30) 판정은 그대로 둔다.
          if not self._is_alt_legacy_navi_arch() and self._vehicle_navi_profile_allowed("camera", profile) and event[1] > 30:
            # EV4 has no active 0x363 range average or persistent 0x364 warning;
            # a 0x380 section alert at this same limit confirms kind-7 instead.
            # When live 0x364 is streaming, also require confirmed start-gate passage
            # (or an already entered 0x094 section) so non-section caution alerts and
            # mid-section merges cannot falsely latch section enforcement.
            status_confirmed = (self.canfd_ev4_navi and
                                getattr(self, "ev4NaviStatus", None) == (event[1], EV4_NAVI_SECTION_ALERT))
            if status_confirmed and hda_fresh:
              ev4_sec = getattr(self, "ev4Section", None)
              ev4_entered = (ev4_sec is not None and ev4_sec.get("entered") and
                             abs(ev4_sec["speed"] - event[1]) < 1.0)
              start_cam_passed = (not getattr(self, "vehicleNaviCamWarnActive", False) and
                                  self._vehicle_navi_start_cam_passed_recently(event[1], now_ns))
              if not (ev4_entered or start_cam_passed) or self._vehicle_navi_recent_merge_without_start_cam(event[1], now_ns):
                status_confirmed = False
            if status_confirmed or not (getattr(self, "vehicleNaviSpeedZoneUsesNaviStatus", False) and
                                        self.vehicleNaviSpeedZoneSpeed == event[1]):
              self.vehicleNaviSpeedZoneUsesNaviStatus = status_confirmed
              self.vehicleNaviSpeedZoneLostNanos = None
            self.vehicleNaviSpeedZoneActive = True
            self.vehicleNaviSpeedZoneSpeed = event[1]
          if self.vehicleNaviSchoolZoneControl:
            # 0x77 describes a generic 30 km/h zone and also appears outside
            # school zones. Only use it for the school cap while 0x4A3
            # independently confirms an active 30 km/h camera/zone, or EV4
            # A-CAN 0x380 confirms 30 km/h.
            map_confirmed = speed_limit_cam and ret.speedLimit == 30
            ev4_status = getattr(self, "ev4NaviStatus", None)
            status_confirmed = ev4_status is not None and ev4_status[0] == 30
            if event[1] == 30 and (map_confirmed or status_confirmed) and not on_controlled_access_road:
              self.vehicleNaviSchoolZoneActive = True
              self.vehicleNaviSchoolZoneStartDistance = self.totalDistance
              self.vehicleNaviSchoolZoneUsesCameraStatus = map_confirmed
              self.vehicleNaviSchoolZoneUsesNaviStatus = not map_confirmed
              self.vehicleNaviSchoolZoneLostNanos = None
            else:
              self._clear_vehicle_navi_school_zone()
      elif event[0] == "school_zone":
        if (self._is_alt_legacy_navi_arch() and self.vehicleNaviSchoolZoneControl and
            not on_controlled_access_road and self._vehicle_navi_profile_allowed(event[0], profile)):
          self._add_vehicle_navi_event(*event, profile["offset"])
      elif (event[0] == "bump" and self.canfd_ev4_navi and on_controlled_access_road and hda_fresh and
            self.vehicleNaviCanControl and self.vehicleNaviRouteState == 1 and
            profile["path_index"] not in (0, 63) and profile["path_index"] == self.vehicleNaviRoutePathIndex):
        self._defer_ev4_speed_bump(profile["path_index"], profile["offset"], timestamp)
      elif self._vehicle_navi_profile_allowed(event[0], profile) and (not on_controlled_access_road or
                                                                      (event[0] != "bump" and not (event[0] == "camera" and event[1] == 30))):
        self._add_vehicle_navi_event(*event, profile["offset"])
        if (self.canfd_ev4_navi and event[0] == "camera" and event[2] == 0 and
            getattr(self, "ev4Section", None) is not None and event[1] == self.ev4Section["speed"]):
          target = self.totalDistance + profile["offset"]
          if (target > self.ev4Section["start"] + EV4_SECTION_MIN_LENGTH_FOR_END_SNAP and
              abs(target - self.ev4Section["end"]) <= EV4_SECTION_END_SNAP_MARGIN):
            self.ev4Section["end"] = target
            self.ev4Section["end_snapped"] = True

  def _defer_ev4_speed_bump(self, path, offset, timestamp):
    target = self.totalDistance + offset
    self.ev4DeferredBumps = [bump for bump in self.ev4DeferredBumps
                            if bump[0] != path or abs(bump[1] - target) >= 20]
    self.ev4DeferredBumps.append((path, target, timestamp))
    self.ev4DeferredBumps.sort(key=lambda bump: bump[1])
    self.ev4DeferredBumps = self.ev4DeferredBumps[:VEHICLE_NAVI_MAX_EVENTS]

  def _update_ev4_deferred_bumps(self, ret, now_ns, hda_fresh, on_controlled_access_road):
    path = self.vehicleNaviRoutePathIndex
    route_age = now_ns - self.vehicleNaviSegmentTimestamp
    active_route = (self.vehicleNaviCanControl and self.vehicleNaviRouteState == 1 and path not in (None, 0, 63) and
                    self.vehicleNaviSegmentTimestamp > 0 and 0 <= route_age <= EV4_DEFERRED_BUMP_ROUTE_TIMEOUT_NS)
    if not active_route:
      self.ev4DeferredBumps = []
    surface = hda_fresh and not on_controlled_access_road and self.vehicleNaviRoadClass in (3, 4, 5, 6)
    # Keep restored bumps bound to the route and current road class. The ordinary
    # queue still handles target distance and driver cancellation.
    # If a maneuver lies before the bump, wait until the car has committed to
    # that maneuver. A reused path index alone cannot resolve a pending fork.
    turn_info = getattr(ret, "vehicleNaviTurnInfo", -1)
    turn_distance = getattr(ret, "vehicleNaviTurnDistance", 0.0)
    approach_limit = EV4_DEFERRED_BUMP_APPROACH_M
    if turn_info in VEHICLE_NAVI_ROUTE_EXIT_TURN_INFOS:
      approach_limit = min(approach_limit, turn_distance - EV4_DEFERRED_BUMP_TURN_MARGIN_M)
    self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents
                              if "deferred_path" not in event or
                              (active_route and surface and event["deferred_path"] == path and
                               event["target"] - self.totalDistance <= approach_limit)]
    waiting = []
    for bump in self.ev4DeferredBumps:
      source_path, target, timestamp = bump
      remaining = target - self.totalDistance
      if source_path != path or remaining <= 0 or not 0 <= now_ns - timestamp <= EV4_DEFERRED_BUMP_TIMEOUT_NS:
        continue
      if surface and remaining <= approach_limit:
        # A new direct report, including a cancelled event, takes precedence.
        if any(event["type"] == "bump" and abs(event["target"] - target) < 20 for event in self.vehicleNaviEvents):
          continue
        if len(self.vehicleNaviEvents) < VEHICLE_NAVI_MAX_EVENTS:
          self._add_vehicle_navi_event("bump", 0, 6, remaining, deferred_path=path)
          continue
      waiting.append(bump)
    self.ev4DeferredBumps = waiting

  def _add_vehicle_navi_event(self, event_type, speed, kind, offset, *, deferred_path=None):
    target = self.totalDistance + offset
    for event in self.vehicleNaviEvents:
      if event["type"] == event_type and event["speed"] == speed and event["kind"] == kind and abs(event["target"] - target) < 20:
        if deferred_path is None:
          event.pop("deferred_path", None)
        event["target"] = target
        if event_type == "bump":
          prev_min = event.get("min_offset", offset)
          if offset < prev_min - VEHICLE_NAVI_GV80_BUMP_RECONFIRM_DELTA:
            event["reconfirmed"] = True
          event["min_offset"] = min(prev_min, offset)
        return

    new_event = {"type": event_type, "speed": speed, "kind": kind, "target": target}
    if event_type == "bump":
      new_event["min_offset"] = offset
      if deferred_path is not None:
        new_event["deferred_path"] = deferred_path
    self.vehicleNaviEvents.append(new_event)
    self.vehicleNaviEvents.sort(key=lambda event: event["target"])
    self.vehicleNaviEvents = self.vehicleNaviEvents[:VEHICLE_NAVI_MAX_EVENTS]

  def _update_roundabout(self, ret):
    signs = self.ccnc_0x162.get("SIGNS", 0) if self.ccnc_0x162 is not None else 0
    if signs == 24 and self.ccnc_signs_prev != 24:
      self.roundabout_frames = ROUNDABOUT_HOLD_FRAMES
    self.ccnc_signs_prev = signs
    self.roundabout_frames = max(self.roundabout_frames - 1, 0)
    ret.naviRoundabout = self.roundabout_hold_enabled and self.roundabout_frames > 0 and ret.vEgo < ROUNDABOUT_MAX_SPEED

  def _update_tunnel(self, ret):
    # 0x4A3 TunnelExist alone is every tunnel and underpass; only one announced as no-lane-change counts
    signs = self.ccnc_0x162.get("SIGNS", 0) if self.ccnc_0x162 is not None else 0
    self.tunnel_notice_frames = TUNNEL_NOTICE_FRAMES if signs == 16 else max(self.tunnel_notice_frames - 1, 0)
    tunnel = self.hda_info_4a3 is not None and self.hda_info_4a3.get("TunnelExist", 0) > 0
    if not tunnel:
      self.tunnel_banned = False
    elif self.tunnel_notice_frames > 0:
      self.tunnel_banned = True
    ret.naviTunnel = self.tunnel_hold_enabled and self.tunnel_banned

  def _update_motorway(self, cp, ret):
    # LinkClass 1 only (2/3 are IC/JC ramps that end at lights); a stale 0x4A3 must not keep city light detection off
    timestamp = self._vehicle_navi_message_timestamp(cp, CANFD_HDA_INFO_MSG if self.canfd_wrapped_navi else "HDA_INFO_4A3")
    age = getattr(cp, "_last_update_nanos", timestamp) - timestamp
    motorway = (timestamp > 0 and 0 <= age <= VEHICLE_NAVI_POSITION_TIMEOUT_NS and
                self.hda_info_4a3 is not None and int(self.hda_info_4a3.get("LinkClass", 0)) == 1)
    self.motorway_frames = self.motorway_frames + 1 if motorway else 0
    ret.naviMotorway = self.motorway_frames >= MOTORWAY_CONFIRM_FRAMES

  def _update_vehicle_navi_events(self, cp, ret, speed_limit_cam, cp_alt=None):
    hda_state = self._vehicle_navi_hda_state(cp)
    camera_active = self._update_vehicle_navi_events_and_speed(cp, ret, speed_limit_cam, cp_alt, hda_state)
    # Geometry-derived turns are an ATC input only. Publish after existing
    # section/bump/ramp decisions, which require their original explicit TBT.
    turn_receiver = getattr(self, 'navi_turn', None)
    if turn_receiver is not None:
      link_class, _, hda_fresh = hda_state
      turn = turn_receiver.update(cp, self.totalDistance, hda_fresh=hda_fresh, link_class=link_class,
                                  tbt_present=ret.vehicleNaviTurnSource == 1)
      if ret.vehicleNaviTurnSource == 0:
        ret.vehicleNaviTurnSource = 2
        if turn is not None:
          ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance = turn
    # Leave the standard availability latch and all control inputs untouched.
    if getattr(self, "carnival_navi", None) is not None:
      if ret.vehicleNaviAvailable or ret.vehicleNaviTurnSource == 1 or any(len(cp.dat.get(a, b"")) == 8 for a in STANDARD_PROFILES):
        self.carnival_navi = None
        self.vehicle_navi_preview = ""
      else:
        ret.vehicleNaviAvailable, self.vehicle_navi_preview = self.carnival_navi.update(cp, self.totalDistance, self.vehicleNaviCanControl)
    return camera_active

  def _update_vehicle_navi_events_and_speed(self, cp, ret, speed_limit_cam, cp_alt, hda_state):
    ret.speedBumpDistance = 0.0
    ret.schoolZoneActive = False
    ret.vehicleNaviActive = False
    ret.vehicleNaviSectionActive = False
    ret.vehicleNaviSpeed = 0.0
    if hasattr(ret, "steeringAngleDeg"):
      if not hasattr(self, "vehicleNaviGv80SteerHistory"):
        self.vehicleNaviGv80SteerHistory = deque(maxlen=VEHICLE_NAVI_GV80_RESET_STEER_WINDOW_FRAMES)
      self.vehicleNaviGv80SteerHistory.append(abs(float(ret.steeringAngleDeg)))
    ret.vehicleNaviCurveDistance = 0.0
    ret.vehicleNaviCurveSpeed = 0.0
    ret.vehicleNaviCurveCurvature = 0.0
    ret.vehicleNaviCurveRouteActive = self.vehicleNaviCurveRouteActive
    ret.vehicleNaviCurveRouteState = self.vehicleNaviCurveRouteState
    ret.vehicleNaviCurveTargetSpeed = 0.0
    ret.vehicleNaviCurveIsRamp = False
    ret.vehicleNaviCurveRoadAllowed = False
    ret.vehicleNaviJunctionType = 0
    ret.vehicleNaviJunctionSide = 0
    ret.vehicleNaviJunctionDistance = 0.0
    ret.vehicleNaviJunctionLane = 0
    ret.vehicleNaviFrwInfo = 0
    ret.vehicleNaviTurnInfo = -1
    ret.vehicleNaviTurnDistance = 0.0
    ret.vehicleNaviTurnNextDistance = 0.0
    ret.vehicleNaviTurnDisplayType = 0
    ret.vehicleNaviTurnSource = 0
    now_ns = getattr(cp, "_last_update_nanos", 0)
    link_class, frw_info, hda_fresh = hda_state
    hda_map_cam = hda_fresh and self.hda_info_4a3 is not None and int(self.hda_info_4a3.get("MapSource", 0)) == 2
    raw_hda_spd = int(self.hda_info_4a3.get("SPEED_LIMIT", 0)) if (hda_fresh and self.hda_info_4a3 is not None) else 0
    hda_spd_kph = raw_hda_spd * (1.0 if self.is_metric else CV.MPH_TO_KPH) if 0 < raw_hda_spd < 255 else 0.0
    cam_warn_speed = float(getattr(ret, "speedLimit", 0.0)) if getattr(ret, "speedLimit", 0.0) > 0 else hda_spd_kph
    self._update_vehicle_navi_merge_and_cam_state(link_class, hda_fresh, bool(speed_limit_cam) or hda_map_cam, cam_warn_speed, now_ns)
    if self.canfd_wrapped_navi:
      self._update_pv5_navi_section(cp, cp_alt)
    self._update_ev4_navi_status(cp, cp_alt)
    primary_timestamp = self._vehicle_navi_message_timestamp(cp, self.navi_profile_msg)
    profile_4b8_timestamp = 0
    if len(cp.dat.get(0x4b8, b"")) == 8:
      # The address alone is insufficient: other CAN-FD payload sizes must
      # not be decoded as this legacy profile, on any vehicle model.
      profile_4b8_timestamp = self._vehicle_navi_message_timestamp(cp, LEGACY_NAVI_PROFILE_4B8_MSG)
    profile_timestamp = max(primary_timestamp, profile_4b8_timestamp)
    hda_timestamp = self._vehicle_navi_message_timestamp(cp, self.hda_info_msg) if (self.canfd_wrapped_navi or self.canfd_ev4_navi) else 0
    self.vehicleNaviAvailable = self.vehicleNaviAvailable or profile_timestamp > 0 or hda_timestamp > 0 or self.vehicleNaviSpeedZoneActive
    ret.vehicleNaviAvailable = self.vehicleNaviAvailable
    self._update_tunnel(ret)
    self._update_roundabout(ret)
    self._update_motorway(cp, ret)
    self.vehicleNaviCameraTarget = None

    # Track the current warning independently of future 0x4BE previews. A new
    # warning must not inherit a distant preview's virtual-distance origin.
    camera_status_speed = ret.speedLimit if speed_limit_cam else 0
    if camera_status_speed != self.vehicleNaviCameraStatusSpeed:
      self.vehicleNaviCameraStatusTarget = (self.totalDistance + camera_status_speed * self._vehicle_navi_camera_status_lead_time()
                                            if camera_status_speed > 0 else None)
      self.vehicleNaviCameraStatusSpeed = camera_status_speed

    # 0x4B4 / 0x363 is periodic while the stock navigation is running. Its range
    # average speed is zero outside a section-camera zone and valid inside it.
    # EV4/PV5 firmware currently reports 0 (or 510 at cold boot) on 0x363; when
    # a valid range average is present it takes precedence, and zero never clears
    # the 0x094/0x380 fallback unless position itself activated the section.
    position_timestamp = self._vehicle_navi_message_timestamp(cp, getattr(self, "navi_position_msg", "NEW_MSG_4B4"))
    position_seen = position_timestamp > 0
    position_age = getattr(cp, "_last_update_nanos", position_timestamp) - position_timestamp
    position_recent = position_seen and 0 <= position_age <= VEHICLE_NAVI_POSITION_TIMEOUT_NS
    range_avg_speed = (int(self.navi_position_4b4.get("POS_RANGE_AVG_SPEED", 0))
                       if position_recent and self.navi_position_4b4 is not None else 0)
    range_section_active = 0 < range_avg_speed <= VEHICLE_NAVI_RANGE_AVG_MAX_SPEED

    if self.navi_segment_4b9 is not None:
      timestamp = self._vehicle_navi_message_timestamp(cp, self.navi_segment_msg)
      # Both legacy 0x4B9 and wrapped 0x099 send all-FF padding after sparse
      # route updates. It neither invalidates the route nor renews its timeout.
      # A first 4B9 also establishes ownership after a newer 4B5.
      new_segment = timestamp > self.vehicleNaviSegmentTimestamp
      if new_segment or (timestamp > 0 and not self.vehicleNaviSegment4b9Seen):
        if all(int(self.navi_segment_4b9.get(f"BYTE_{i + 1}", 0)) == 0xff for i in range(8)):
          new_segment = False
        else:
          self.vehicleNaviSegment4b9Seen = True
      if new_segment:
        self.vehicleNaviSegmentTimestamp = timestamp
        segment = self._decode_vehicle_navi_segment(self.navi_segment_4b9)
        if self._vehicle_navi_curve_timestamp(cp, self.navi_segment_msg):
          self._apply_vehicle_navi_curve_segment(segment, timestamp)
        previous_route_state = self.vehicleNaviRouteState
        previous_path_index = self.vehicleNaviRoutePathIndex
        self.vehicleNaviRouteState = segment["calculated_route"]
        self.vehicleNaviRoutePathIndex = (segment["path_index"]
                                          if segment["calculated_route"] in (0, 1) else None)
        path_changed = (previous_path_index is not None and
                        self.vehicleNaviRoutePathIndex is not None and
                        previous_path_index != self.vehicleNaviRoutePathIndex)
        self._update_vehicle_navi_segment_road_horizon(
          segment,
          reset=(segment["calculated_route"] == 2),
          path_changed=path_changed,
        )
        if segment["calculated_route"] == 2:
          self.vehicleNaviRouteResetTimestamp = timestamp
          self._clear_vehicle_navi_events(keep_entered_section=True)
          self._clear_vehicle_navi_speed_zone()
          self._clear_vehicle_navi_school_zone()
        elif (self.vehicleNaviCanControl >= 2 and
              (segment["calculated_route"] != 1 or
               (previous_route_state == 1 and previous_path_index != segment["path_index"]))):
          self._clear_vehicle_navi_route_filtered_events()

    position_4de_recent_valid = False
    range_section_active_4de = False
    if (not self.canfd_wrapped_navi and not self.canfd_ev4_navi and
        len(cp.dat.get(0x4DE, b"")) == 8 and self.navi_position_4de is not None):
      position_4de_timestamp = self._vehicle_navi_message_timestamp(cp, LEGACY_NAVI_POSITION_4DE_MSG)
      if position_4de_timestamp > 0:
        off_4de = int(self.navi_position_4de.get("POS_OFFSET", VEHICLE_NAVI_POSITION_INVALID_OFFSET))
        path_4de = int(self.navi_position_4de.get("POS_PATH_INDEX", 0))
        avg_4de = int(self.navi_position_4de.get("POS_RANGE_AVG_SPEED", VEHICLE_NAVI_POSITION_INVALID_AVG_SPEED))
        frame_valid_4de = (off_4de != VEHICLE_NAVI_POSITION_INVALID_OFFSET and
                           path_4de not in (0, 63) and
                           avg_4de != VEHICLE_NAVI_POSITION_INVALID_AVG_SPEED)
        frame_sentinel_4de = (off_4de == VEHICLE_NAVI_POSITION_INVALID_OFFSET and
                              path_4de == 0 and
                              avg_4de == VEHICLE_NAVI_POSITION_INVALID_AVG_SPEED)
        if (frame_valid_4de or frame_sentinel_4de) and not self.vehicleNaviSegment4b9Seen:
          self.vehicleNaviPosition4deSeen = True
        age_4de = getattr(cp, "_last_update_nanos", position_4de_timestamp) - position_4de_timestamp
        if frame_valid_4de and 0 <= age_4de <= VEHICLE_NAVI_POSITION_TIMEOUT_NS:
          position_4de_recent_valid = True
          range_section_active_4de = 0 < avg_4de < VEHICLE_NAVI_POSITION_INVALID_AVG_SPEED

    if (not self.canfd_wrapped_navi and not self.canfd_ev4_navi and
        not self.vehicleNaviSegment4b9Seen and self.navi_segment_4b5 is not None and
        (len(cp.dat.get(0x4B5, b"")) == 8 or self.vehicleNaviSegment4b5Seen)):
      # 0x4B9가 아니라 0x4B5로 세그먼트를 내보내는 순정내비(예: GV80): 0x4B9 기반
      # 리셋이 걸리지 않으므로 0x4B5의 안내 활성 비트 전이와 스트림 중단으로
      # calculated_route == 2와 같은 리셋 절차를 구동한다.
      timestamp_4b5 = (self._vehicle_navi_message_timestamp(cp, LEGACY_NAVI_SEGMENT_4B5_MSG)
                       if len(cp.dat.get(0x4B5, b"")) == 8 else 0)
      if timestamp_4b5 > self.vehicleNaviSegment4b5Timestamp:
        self.vehicleNaviSegment4b5Timestamp = timestamp_4b5
        segment_4b5 = self._decode_vehicle_navi_segment(self.navi_segment_4b5)
        road_class_4b5 = int(self.navi_segment_4b5.get("BYTE_5", 0)) & 0x7
        if (segment_4b5["path_index"] not in (0, 63) and
            segment_4b5["offset"] != VEHICLE_NAVI_POSITION_INVALID_OFFSET and
            road_class_4b5 != 7):
          self.vehicleNaviSegment4b5Seen = True
        if (self.vehicleNaviSegment4b5Seen and segment_4b5["path_index"] not in (0, 63) and
            segment_4b5["offset"] != VEHICLE_NAVI_POSITION_INVALID_OFFSET and road_class_4b5 != 7):
          # 호라이즌 보조 갱신: BYTE_5 하위 3비트가 도로등급이고 자기 필드 offset이
          # 구간 시작 거리다. 안내 ON/OFF와 무관하게 같은 값이 오므로(전수 실측)
          # 안내 비트와 따로 반영한다.
          self._gv80_update_road_horizon(self.totalDistance + segment_4b5["offset"], road_class_4b5)
          guidance_active = bool(int(self.navi_segment_4b5.get("BYTE_5", 0)) & VEHICLE_NAVI_SEGMENT_4B5_ACTIVE_MASK)
          self._apply_vehicle_navi_curve_segment(
            {"calculated_route": 1 if guidance_active else 0, "path_index": segment_4b5["path_index"]},
            timestamp_4b5,
          )
          # 0x4B5 also carries STUB diverge (0x49) / merge (0x01) branch type in byte 3 and turn angle in byte 5.
          dat_4b5 = cp.dat.get(0x4B5, b"")
          if len(dat_4b5) == 8 and timestamp_4b5 > self.vehicleNaviRouteResetTimestamp:
            raw_4b5 = int.from_bytes(dat_4b5, "little")
            stub_4b5 = self._decode_vehicle_navi_stub({
              "STUB_OFFSET": raw_4b5 & 0x1fff,
              "STUB_PATH_INDEX": (raw_4b5 >> 13) & 0x3f,
              "STUB_BRANCH_TYPE": dat_4b5[3],
              "STUB_TURN_ANGLE": int.from_bytes(dat_4b5[5:6], "little", signed=True) * 1.40625,
            })
            if stub_4b5 is not None and (self.vehicleNaviCurvePathIndex is None or stub_4b5["path_index"] == self.vehicleNaviCurvePathIndex):
              self._add_vehicle_navi_junction(stub_4b5)
          if guidance_active:
            self.vehicleNaviSegmentTimestamp = timestamp_4b5
            previous_route_state = self.vehicleNaviRouteState
            previous_path_index = self.vehicleNaviRoutePathIndex
            self.vehicleNaviRouteState = 1
            # 경로 번호도 0x4B5 자기 필드(bits 13|6)에서 채운다.
            self.vehicleNaviRoutePathIndex = segment_4b5["path_index"]
            self.vehicleNaviSegment4b5Active = True
            if (self.vehicleNaviCanControl >= 2 and previous_route_state == 1 and
                previous_path_index != self.vehicleNaviRoutePathIndex):
              self._clear_vehicle_navi_route_filtered_events()
          else:
            if self.vehicleNaviSegment4b5Active:
              self.vehicleNaviRouteResetTimestamp = timestamp_4b5
              self.vehicleNaviRouteState = 2
              self.vehicleNaviRoutePathIndex = None
              self._clear_vehicle_navi_events()
              self._clear_vehicle_navi_curves()
              self._clear_vehicle_navi_speed_zone()
              self._clear_vehicle_navi_school_zone()
            self.vehicleNaviSegment4b5Active = False
      elif (self.vehicleNaviSegment4b5Active and
            getattr(cp, "_last_update_nanos", 0) - self.vehicleNaviSegmentTimestamp > VEHICLE_NAVI_SEGMENT_4B5_TIMEOUT_NS):
        # 안내가 끝나면 0x4B5 자체가 끊기는 경우: 스트림 중단도 경로 종료로 본다.
        self.vehicleNaviRouteResetTimestamp = getattr(cp, "_last_update_nanos", 0)
        self.vehicleNaviRouteState = 2
        self.vehicleNaviRoutePathIndex = None
        self.vehicleNaviSegment4b5Active = False
        self._clear_vehicle_navi_events()
        self._clear_vehicle_navi_curves()
        self._clear_vehicle_navi_speed_zone()
        self._clear_vehicle_navi_school_zone()

    alt_navi_arch = self._is_alt_legacy_navi_arch()
    if alt_navi_arch:
      # 0x4B5/0x4DE 계열에서는 0x4B4 bits 21|9 자리가 구간 평균속도가 아니라 도로등급
      # 바이트와 겹쳐 4~460이 상시 나온다(278구간 전수 실측). 그대로 쓰면 시내에서도
      # 가짜 구간 래치가 걸리므로 구간 판정에는 쓰지 않고 호라이즌(현재 도로등급) 추적만 쓴다.
      range_section_active = False
      position_dat = cp.dat.get(0x4B4, b"")
      if len(position_dat) == 8 and position_timestamp > self.vehicleNaviGv80HorizonTimestamp:
        self.vehicleNaviGv80HorizonTimestamp = position_timestamp
        raw_4b4 = int.from_bytes(position_dat, "little")
        path_index_4b4 = (raw_4b4 >> 13) & 0x3f
        road_class_4b4 = position_dat[3] & 0x7
        if path_index_4b4 == 0:
          # 호라이즌 리셋(교차로 회전·경로 재설정·재동기화): 호라이즌은 현재 지점으로
          # 초기화하고, 방지턱 큐 정리는 직전 3초 조향각과 진입 도로등급으로 판정한다.
          self.vehicleNaviRoadHorizon = ([(self.totalDistance, road_class_4b4)]
                                         if road_class_4b4 > 0 else [])
          self._gv80_prune_bumps_on_reset(road_class_4b4)
          self.vehicleNaviRouteResetTimestamp = position_timestamp
          self._clear_vehicle_navi_curves()
        elif path_index_4b4 == 8:
          self._gv80_update_road_horizon(self.totalDistance + (raw_4b4 & 0x1fff), road_class_4b4)
          if self.vehicleNaviCurveRouteState not in (0, 1):
            self._apply_vehicle_navi_curve_segment({"calculated_route": 0, "path_index": 8}, position_timestamp)

    if self.canfd_wrapped_navi and self.navi_curve_segment_099 is not None and CANFD_NAVI_SEGMENT_MSG in cp.ts_nanos:
      timestamp = self._vehicle_navi_curve_timestamp(cp, CANFD_NAVI_SEGMENT_MSG)
      if timestamp > self.vehicleNaviCurveSegmentTimestamp and not all(int(self.navi_curve_segment_099.get(f"BYTE_{i + 1}", 0)) == 0xff for i in range(8)):
        self.vehicleNaviCurveSegmentTimestamp = timestamp
        curve_segment = self._decode_vehicle_navi_segment(self.navi_curve_segment_099)
        self._apply_vehicle_navi_curve_segment(curve_segment, timestamp)

    route_age = getattr(cp, "_last_update_nanos", max(profile_timestamp, self.vehicleNaviSegmentTimestamp)) - self.vehicleNaviSegmentTimestamp
    # 0x4B5 경로 상태 만료는 위 블록이 안내 비트 전이와 600초 스트림 백스톱으로 관리한다.
    route_owned_by_4b5 = alt_navi_arch and self.vehicleNaviSegment4b5Active
    if (self.vehicleNaviCanControl >= 2 and self.vehicleNaviRouteState == 1 and
        not route_owned_by_4b5 and
        (route_age < 0 or route_age > VEHICLE_NAVI_ROUTE_TIMEOUT_NS)):
      self.vehicleNaviRouteState = 0
      self.vehicleNaviRoutePathIndex = None
      self._clear_vehicle_navi_route_filtered_events()

    curve_route_age = getattr(cp, "_last_update_nanos", 0) - self.vehicleNaviCurveSegmentTimestamp
    curve_route_timeout = VEHICLE_NAVI_SEGMENT_4B5_TIMEOUT_NS if alt_navi_arch else VEHICLE_NAVI_CURVE_SEGMENT_TIMEOUT_NS
    if self.vehicleNaviCurveRouteState in (0, 1) and not 0 <= curve_route_age <= curve_route_timeout:
      self.vehicleNaviCurveRouteState = 3
      self.vehicleNaviCurveRouteActive = False
      self.vehicleNaviCurvePathIndex = None
      self._clear_vehicle_navi_curves()

    self._consume_vehicle_navi_proshort(cp)
    self._consume_vehicle_navi_ramp_and_stub(cp)
    tbt_pending = self._update_vehicle_navi_tbt(cp, ret, link_class)
    self._update_vehicle_navi_curve_output(ret, link_class, frw_info, hda_fresh, now_ns=now_ns, tbt_pending=tbt_pending)
    self._update_vehicle_navi_junction_output(ret, link_class, frw_info, hda_fresh)

    self._sync_vehicle_navi_segment_road_class()
    segment_age = now_ns - self.vehicleNaviSegmentTimestamp
    ret.vehicleNaviControlledAccessRoad = hda_fresh and (
      link_class == 1 or
      (position_recent and self.vehicleNaviSegmentTimestamp > 0
       and 0 <= segment_age <= VEHICLE_NAVI_HDA_TIMEOUT_NS
       and self.vehicleNaviRouteState in (0, 1) and self.navi_segment_4b9 is not None
       and self.vehicleNaviRoadClass in VEHICLE_NAVI_CONTROLLED_ACCESS_ROAD_CLASSES)
    )
    on_controlled_access_road = self._vehicle_navi_is_controlled_access_road()
    if on_controlled_access_road:
      self._clear_vehicle_navi_school_zone()
    if not (self.vehicleNaviCanControl or self.vehicleNaviSchoolZoneControl):
      if self.canfd_ev4_navi:
        self._log_ev4_section_control(now_ns, 0.0)
      return False

    # Both addresses use the same policy. Consume each new profile once and
    # in timestamp order so an older alternate cannot overwrite a newer zone.
    profiles = []
    if primary_timestamp > self.vehicleNaviProfileTimestamp:
      profiles.append((primary_timestamp, self.navi_profile_4be, "vehicleNaviProfileTimestamp"))
    if profile_4b8_timestamp > self.vehicleNaviProfile4b8Timestamp:
      profiles.append((profile_4b8_timestamp, self.navi_profile_4b8, "vehicleNaviProfile4b8Timestamp"))
    if len(profiles) == 2 and profile_4b8_timestamp < primary_timestamp:
      profiles.reverse()
    for timestamp, values, timestamp_attr in profiles:
      if values is not None:
        setattr(self, timestamp_attr, timestamp)
        self._handle_vehicle_navi_profile(values, timestamp, ret, speed_limit_cam, on_controlled_access_road,
                                          hda_fresh=hda_fresh, now_ns=now_ns)
        if timestamp_attr == "vehicleNaviProfileTimestamp" and self.navi_profile_msg == CANFD_NAVI_PROFILE_MSG:
          slot1 = self._decode_canfd_profile_slot1(getattr(cp, "dat", {}).get(0x93, b""))
          if slot1 is not None:
            self._handle_vehicle_navi_profile(slot1, timestamp, ret, speed_limit_cam, on_controlled_access_road,
                                              hda_fresh=hda_fresh, now_ns=now_ns)

    ev4_in_section = self._update_ev4_navi_section(cp, ret, speed_limit_cam)

    range_active_now = False
    range_section_limit = 0.0
    if alt_navi_arch and position_4de_recent_valid:
      # 진짜 0x4DE POSITION 구간 신호가 살아 있는 동안은 이를 최우선으로 따르고,
      # 종료(avg == 0) 판정도 0x4DE를 따른다.
      if not range_section_active_4de or not self.vehicleNaviCanControl or 0 < ret.speedLimit <= 30:
        self._clear_vehicle_navi_speed_zone()
      elif 30 < ret.speedLimit < 255:
        range_active_now = True
        range_section_limit = ret.speedLimit
        self.vehicleNaviSpeedZoneActive = True
        self.vehicleNaviSpeedZoneSpeed = ret.speedLimit
        self.vehicleNaviSpeedZoneUsesPosition = True
    elif alt_navi_arch:
      # A persistent camera warning alone does not establish a section.
      # Missing, expired or sentinel POSITION must release the section latch.
      self._clear_vehicle_navi_speed_zone()
    elif position_seen:
      if self.canfd_wrapped_navi or self.canfd_ev4_navi:
        ev4_status = getattr(self, "ev4NaviStatus", None)
        section_limit = (ret.speedLimit if 30 < ret.speedLimit < 255 else
                         (ev4_status[0] if ev4_status is not None and 30 < ev4_status[0] < 255 else 0))
        if range_section_active and self.vehicleNaviCanControl and section_limit > 30:
          range_active_now = True
          range_section_limit = section_limit
          self.vehicleNaviSpeedZoneActive = True
          self.vehicleNaviSpeedZoneSpeed = section_limit
          self.vehicleNaviSpeedZoneUsesPosition = True
          self.vehicleNaviSpeedZoneUsesNaviStatus = False
          self.vehicleNaviSpeedZoneLostNanos = None
        elif getattr(self, "vehicleNaviSpeedZoneUsesPosition", False):
          self._clear_vehicle_navi_speed_zone()
          if (getattr(self, "ev4Section", None) is not None and
              (self.ev4Section.get("entered") or self.totalDistance >= self.ev4Section["start"] - 200.0)):
            self._finish_ev4_navi_section()
      else:
        if not range_section_active or not self.vehicleNaviCanControl or 0 < ret.speedLimit <= 30:
          self._clear_vehicle_navi_speed_zone()
        elif 30 < ret.speedLimit < 255:
          range_active_now = True
          range_section_limit = ret.speedLimit
          self.vehicleNaviSpeedZoneActive = True
          self.vehicleNaviSpeedZoneSpeed = ret.speedLimit
          self.vehicleNaviSpeedZoneUsesPosition = True

    if range_active_now and not getattr(self, "vehicleNaviPrevRangeSectionActive", False):
      if self._vehicle_navi_recent_merge_without_start_cam(range_section_limit, now_ns):
        self.vehicleNaviSectionMergeIgnored = True
      else:
        self.vehicleNaviSectionMergeIgnored = False
        self.vehicleNaviMergePending = False
    elif not range_active_now and getattr(self, "vehicleNaviPrevRangeSectionActive", False):
      self.vehicleNaviSectionMergeIgnored = False
    self.vehicleNaviPrevRangeSectionActive = range_active_now

    self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents
                              if event["target"] >= self.totalDistance - VEHICLE_NAVI_PASSED_EVENT_DISTANCE and
                              (not on_controlled_access_road or
                               (event["type"] != "bump" and not (event["type"] == "camera" and event["speed"] == 30)))]

    if self.canfd_ev4_navi:
      self._update_ev4_deferred_bumps(ret, now_ns, hda_fresh, on_controlled_access_road)

    # Legacy 0x4BE offsets can point 30-40 m beyond the physical camera, so
    # legacy 0x4A3 status ends its matching event. PV5 notification pulses
    # cannot prove passage and must not retire a queued distance event.
    # A same-speed profile beyond the
    # warning's initial virtual endpoint (plus offset margin) is a future
    # preview, not evidence of the current camera's distance. Keep this bound
    # fixed in traveled-distance coordinates so later profiles cannot extend it.
    status_event = self.vehicleNaviCameraStatusEvent
    if self.canfd_wrapped_navi:
      # Only a fresh, unchanged map warning authorizes the retained distance.
      # The warning helper cancels old camera profiles on loss/change; the
      # short notification pulse alone does not end that authorization.
      if status_event is not None and not any(event is status_event for event in self.vehicleNaviEvents):
        status_event = None
      if status_event is None and speed_limit_cam:
        matching_cameras = [event for event in self.vehicleNaviEvents
                            if event["type"] == "camera" and event["speed"] == camera_status_speed and
                            self.totalDistance < event["target"] <=
                            (self.vehicleNaviCameraStatusTarget or self.totalDistance) + VEHICLE_NAVI_CAMERA_MATCH_MARGIN]
        if matching_cameras:
          status_event = matching_cameras[0]
      self.vehicleNaviCameraStatusEvent = status_event
    elif speed_limit_cam:
      if status_event is not None and status_event["speed"] != camera_status_speed:
        self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents if event is not status_event]
        status_event = None
      if status_event is None:
        matching_cameras = [event for event in self.vehicleNaviEvents
                            if event["type"] == "camera" and event["speed"] == camera_status_speed and
                            self.totalDistance - VEHICLE_NAVI_PASSED_EVENT_DISTANCE <= event["target"] <=
                            (self.vehicleNaviCameraStatusTarget or self.totalDistance) + VEHICLE_NAVI_CAMERA_MATCH_MARGIN]
        if matching_cameras:
          status_event = matching_cameras[0]
      self.vehicleNaviCameraStatusEvent = status_event
    elif status_event is not None:
      self.vehicleNaviEvents = [event for event in self.vehicleNaviEvents if event is not status_event]
      self.vehicleNaviCameraStatusEvent = None

    upcoming = [event for event in self.vehicleNaviEvents if event["target"] > self.totalDistance]

    bumps = [event for event in upcoming if event["type"] == "bump"]
    if alt_navi_arch and bumps:
      # 0x4B5/0x4B8/0x4DE 계열 방지턱 게이팅: 생활·이면도로(등급 6)·스쿨존은 전 지점 허용,
      # 등급 4·5(지방도·보조간선)는 비자동차전용·제한속도 60 미만·55 km/h 이하 비고속 주행에서 허용.
      v_ego = float(getattr(ret, "vEgo", 0.0))
      speed_limit = float(getattr(ret, "speedLimit", 0.0))
      bumps = [event for event in bumps
               if self._gv80_bump_event_allowed(event, v_ego, on_controlled_access_road, speed_limit)]
    if bumps:
      ret.speedBumpDistance = bumps[0]["target"] - self.totalDistance

    position_authoritative = (position_seen and not (self.canfd_wrapped_navi or self.canfd_ev4_navi)) or position_4de_recent_valid
    if self.vehicleNaviSpeedZoneActive and getattr(self, "vehicleNaviSpeedZoneUsesNaviStatus", False):
      if self._ev4_navi_status_zone_ended(self.vehicleNaviSpeedZoneSpeed, "vehicleNaviSpeedZoneLostNanos", cp._last_update_nanos):
        self._clear_vehicle_navi_speed_zone()
    elif (self.vehicleNaviSpeedZoneActive and not self.canfd_wrapped_navi and
          not getattr(self, "vehicleNaviSpeedZoneUsesPosition", False) and
          (self.canfd_ev4_navi or (not position_authoritative and not speed_limit_cam))):
      self._clear_vehicle_navi_speed_zone()

    if self.vehicleNaviSchoolZoneActive:
      camera_status_ended = (self.vehicleNaviSchoolZoneUsesCameraStatus and
                             (not speed_limit_cam or ret.speedLimit != 30))
      distance_expired = self.totalDistance - self.vehicleNaviSchoolZoneStartDistance >= VEHICLE_NAVI_SCHOOL_ZONE_MAX_DISTANCE
      navi_status_ended = (getattr(self, "vehicleNaviSchoolZoneUsesNaviStatus", False) and
                           self._ev4_navi_status_zone_ended(30, "vehicleNaviSchoolZoneLostNanos", cp._last_update_nanos))
      if camera_status_ended or navi_status_ended or distance_expired:
        self._clear_vehicle_navi_school_zone()

    school_zone_pre_active = False
    if alt_navi_arch and self.vehicleNaviSchoolZoneControl and not on_controlled_access_road:
      school_zones = [event for event in upcoming if event["type"] == "school_zone"]
      if school_zones and (school_zones[0]["target"] - self.totalDistance) <= VEHICLE_NAVI_SCHOOL_ZONE_PRE_DISTANCE:
        school_zone_pre_active = True

    if self.vehicleNaviSchoolZoneControl and (self.vehicleNaviSchoolZoneActive or school_zone_pre_active) and not on_controlled_access_road:
      if self.canfd_ev4_navi:
        self._log_ev4_section_control(now_ns, 0.0)
      ret.schoolZoneActive = True
      ret.speedLimit = 30
      if self.vehicleNaviCanControl:
        ret.vehicleNaviActive = True
        ret.vehicleNaviSpeed = 30
      return False

    ev4_section_active = (ev4_in_section and not getattr(self, "vehicleNaviSpeedZoneUsesPosition", False) and
                          getattr(self, "ev4Section", None) is not None)
    any_section_active = self.vehicleNaviSpeedZoneActive or ev4_section_active
    self.vehicleNaviSectionRouteExit = self._vehicle_navi_section_route_exits_early(ret)
    section_ignored = ((not self.speedcamSectionAvgControl) or getattr(self, "vehicleNaviSectionMergeIgnored", False) or
                       self.vehicleNaviSectionRouteExit)
    # joongyu01 (D4): VehicleNaviSectionAvgControl 0 holds the stock-navi section cap (vehicleNaviSpeedZoneActive) through
    # the whole zone (hold without unlock, as before PR #590); upstream releases it at 0. At 1, and for the EV4-only 0x094
    # section (ev4Section), the upstream gates apply. section_suppressed below still picks only matching cameras.
    section_held = self.vehicleNaviSpeedZoneActive and not self.speedcamSectionAvgControl
    section_control_enabled = self.vehicleNaviCanControl and ((any_section_active and not section_ignored) or section_held)
    section_suppressed = self.vehicleNaviCanControl and any_section_active and section_ignored
    if section_control_enabled:
      ret.vehicleNaviActive = True
      ret.vehicleNaviSectionActive = True
      ret.vehicleNaviSpeed = self.ev4Section["speed"] if ev4_section_active else self.vehicleNaviSpeedZoneSpeed
    if self.canfd_ev4_navi:
      self._log_ev4_section_control(now_ns, ret.vehicleNaviSpeed if ret.vehicleNaviSectionActive else 0.0)

    cameras = [event for event in upcoming if event["type"] == "camera"]
    # PV5 previews have no current-route proof: never promote one to control
    # without a fresh matching warning, including after the previous target.
    # 0x4B5/0x4B8/0x4DE 계열도 같은 확인 게이트를 쓴다: 실물 카메라는 전수 0x4A3 경고가
    # 동반됐고, 경고 없는 단독 예고는 전부 유령이었다 (2026-11-22~23 전수 검증).
    if section_suppressed:
      # 구간단속 평균제어 OFF 상태에서는 구간 내내 0x4A3 경고가 유지되더라도
      # 진입 카메라 통과 후 가상거리(1.0m)로 묶지 않고, 전방에 현재 경고 속도와 일치하는
      # 실제 카메라가 발견될 때만 제어한다 (옆길 다른 속도 유령 카메라 차단).
      matched_cameras = [event for event in cameras if event["speed"] == camera_status_speed]
      camera = matched_cameras[0] if (speed_limit_cam and matched_cameras) else None
    elif self.canfd_wrapped_navi or alt_navi_arch:
      camera = self.vehicleNaviCameraStatusEvent if speed_limit_cam else None
    else:
      camera = self.vehicleNaviCameraStatusEvent if speed_limit_cam else (cameras[0] if cameras else None)
    if camera is not None:
      self.vehicleNaviCameraTarget = camera["target"]
      ret.speedLimit = camera["speed"]
      ret.vehicleNaviActive = True
      if ret.vehicleNaviSpeed <= 0:
        ret.vehicleNaviSpeed = camera["speed"]

    if bumps:
      ret.vehicleNaviActive = True

    return camera is not None

  def update_speed_limit(self, ret, speed_limit_cam, distance_time_changed=None):
    if distance_time_changed is None:
      distance_time_changed = self._update_vehicle_speed_camera_params()
    if self._vehicle_navi_is_controlled_access_road() and ret.speedLimit == 30:
      speed_limit_cam = False
    self.totalDistance += ret.vEgo * DT_CTRL
    section_suppressed = (self.vehicleNaviCanControl and self.vehicleNaviSpeedZoneActive and
                          (not self.speedcamSectionAvgControl or getattr(self, "vehicleNaviSectionMergeIgnored", False) or
                           getattr(self, "vehicleNaviSectionRouteExit", False)))
    if section_suppressed:
      # 구간단속 설정 OFF 시 구간 내부에서는 전방 실물 카메라(target > totalDistance)에만 감속하고
      # 통과 직후 즉시 0.0으로 해제한다 (0x4A3 상시 경고의 1.0m 가상거리 유지 차단).
      if ret.speedLimit > 0 and speed_limit_cam and self.vehicleNaviCameraTarget is not None:
        self.speedLimitDistance = self.vehicleNaviCameraTarget
        ret.speedLimitDistance = max(0.0, self.speedLimitDistance - self.totalDistance)
      else:
        self.speedLimitDistance = self.totalDistance
        ret.speedLimitDistance = 0.0
      return
    if ret.speedLimit > 0 and speed_limit_cam and self.vehicleNaviCanControl and self.vehicleNaviCameraTarget is not None:
      self.speedLimitDistance = self.vehicleNaviCameraTarget
      ret.speedLimitDistance = max(1.0 if self.vehicleNaviCameraStatusTarget is not None else 0.0,
                                   self.speedLimitDistance - self.totalDistance)
    elif ret.speedLimit > 0 and speed_limit_cam and self.vehicleNaviCameraStatusTarget is not None:
      # No nearby matching profile: use the current warning's own fallback.
      # Keep the cap at its endpoint until the warning ends; never restart a
      # full virtual distance or attach a later, far-away same-speed camera.
      self.speedLimitDistance = self.vehicleNaviCameraStatusTarget
      ret.speedLimitDistance = max(1.0, self.speedLimitDistance - self.totalDistance)
    elif ret.speedLimit > 0 and speed_limit_cam:
      if distance_time_changed or self.speedLimitDistance <= self.totalDistance:
        self.speedLimitDistance = self.totalDistance + ret.speedLimit * self.vehicleSpeedCameraDistanceTime
      self.speedLimitDistance = max(self.totalDistance + 1, self.speedLimitDistance)
      ret.speedLimitDistance = self.speedLimitDistance - self.totalDistance
    else:
      self.speedLimitDistance = self.totalDistance
      ret.speedLimitDistance = 0.0

  def _update_aprk(self, cp, cp_alt):
    if not self.aprk_watch:
      # Optional, counter and checksum ignored: only "did a frame arrive" matters, and a missing or restarting stream
      # must never touch CAN validity
      # BVM_VIEW rides the same optional watch: the car's own blind-spot view state, so our 0x400 can step aside
      for parser, names in ((cp, ("SPAS1", "SPAS2", "APRK_DIAG_RESP", "BVM_VIEW")), (cp_alt, ("APRK_DIAG_RESP",))):
        for name in names if parser is not None else ():
          msg = parser.dbc.name_to_msg.get(name)
          if msg is not None and msg.address not in parser.message_states:  # GV80 already parses its SPAS2
            parser._add_message(name, math.nan, ignore_counter=True)
            parser.message_states[msg.address].ignore_checksum = True
            # 0x400 is also a radar track id (32/64 B) on some buses: only the 8-byte BVM frame counts
            parser.message_states[msg.address].enforce_size = name == "BVM_VIEW"
      self.aprk_watch = True
    self.can_nanos = cp._last_update_nanos
    self.aprk_stock_nanos = max((cp.ts_nanos[n]["COUNTER"] for n in ("SPAS1", "SPAS2") if n in cp.ts_nanos), default=0)
    for parser in (cp, cp_alt):
      replies = parser.vl_all.get("APRK_DIAG_RESP") if parser is not None else None
      if replies and any(sid == 0x50 and sub == 0x03 for sid, sub in zip(replies["SID"], replies["SUB"])):
        self.aprk_ack_nanos = parser._last_update_nanos
    # Our own 0x400 is TX (src 128+) and never reaches the parser, so any VIEW != 0 here is the car's (blinker, BVM
    # button or any other path). I5 PE 12-09 route 17 seg13: stock sends 0 at 5 Hz, 4/6 while the right blinker runs.
    views = cp.vl_all.get("BVM_VIEW")
    if views and any(views["VIEW"]):
      self.bvm_stock_nanos = cp._last_update_nanos

  def _local_time_ms(self, lt, country_code: int) -> int:
    if self.time_zone is None:
      self.time_zone = self.time_zones.get(country_code)
      if self.time_zone is None and (country_code in (0, 1023) or country_code in NUMERIC_TO_TZ):
        return 0  # Unknown at startup or missing zone data. Wait for a usable offset.
    # Retain the UTC fallback for other unmapped countries without latching it.
    try:
      dt = datetime(2000 + int(lt["YEAR"]), int(lt["MONTH"]), int(lt["DATE"]),
                    int(lt["HOURS"]), int(lt["MINUTES"]), int(lt["SECONDS"]), tzinfo=self.time_zone or UTC)
      return int(dt.timestamp() * 1000)
    except (ValueError, OverflowError):
      return 0

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    if self.CP.carFingerprint == CAR.GENESIS_GV80:
      self.spas2 = dict(cp.vl["SPAS2"])
    cp_cam = can_parsers[Bus.cam]
    cp_alt = can_parsers[Bus.alt] if Bus.alt in can_parsers else None
    self._update_aprk(cp, cp_alt)

    ret = structs.CarState()
    ret.steeringTouch = self.steering_touch.update(cp)

    if self.CP.extFlags & HyundaiExtFlags.EV_MODE_STATUS_230:
      ret.evModeActive, ret.evModeValid = _get_ev_mode_state(cp)

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      offset = 255. if self.CP.flags & HyundaiFlags.EV else 1023.
      ret.gas = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] / offset if not self.use_accelerator else 0 if self.accelerator is None else self.accelerator["ACCELERATOR_PEDAL"] / offset
      ret.gasPressed = ret.gas > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"]) if not self.use_accelerator else False if self.accelerator is None else bool(self.accelerator["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1
    ret.parkingBrake = is_canfd_parking_brake_active(cp.vl["TCS"]["ESC_PrkBrkActvSta"])
    #print(cp.vl["TCS"], cp.vl_all["TCS"]["DriverBraking"][-10:])

    if self.doors_seatbelts is not None:
      ret.doorOpen = self.doors_seatbelts["DRIVER_DOOR"] == 1
      ret.seatbeltUnlatched = self.doors_seatbelts["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"] if not self.use_accelerator else 0 if self.accelerator is None else self.accelerator["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if self.TPMS:
      tpms_unit = cp.vl["TPMS"]["UNIT"] * 0.725 if int(cp.vl["TPMS"]["UNIT"]) > 0 else 1.
      ret.tpms.fl = tpms_unit * cp.vl["TPMS"]["PRESSURE_FL"]
      ret.tpms.fr = tpms_unit * cp.vl["TPMS"]["PRESSURE_FR"]
      ret.tpms.rl = tpms_unit * cp.vl["TPMS"]["PRESSURE_RL"]
      ret.tpms.rr = tpms_unit * cp.vl["TPMS"]["PRESSURE_RR"]

    # TODO: figure out positions
    ret.wheelSpeeds = self.get_wheel_speeds(
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_1"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_2"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_3"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_4"],
    )
    ret.vEgoRaw = (ret.wheelSpeeds.fl + ret.wheelSpeeds.fr + ret.wheelSpeeds.rl + ret.wheelSpeeds.rr) / 4.
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.vehicleGps = self.vehicle_gps.update(cp, ret.vEgoRaw, ret.gearShifter == GearShifter.reverse)
    ret.standstill = ret.wheelSpeeds.fl <= STANDSTILL_THRESHOLD and ret.wheelSpeeds.rr <= STANDSTILL_THRESHOLD

    now = max(cp._last_update_nanos, cp_cam._last_update_nanos)
    if self.canfd_ev4_navi:
      ret.vehicleNaviCurrentLane, ret.vehicleNaviLaneCount = ev4_lane_position(cp_cam, now)
    lamp = fresh_values(cp, "BRAKE_LIGHT_412", 0x412, 8, now, 300_000_000)
    brake_light_412 = lamp is not None and lamp["STOP_LAMP"] == 1
    ret.brakeLights = ret.brakePressed or cp.vl["TCS"]["BrakeLight"] == 1 or brake_light_412 or ret.aEgo < -0.5
    imu = fresh_values(cp, "IMU_01_10MS", 0x04A, 32, now)
    if imu is not None:
      ret.yawRate = math.radians(imu["IMU_YawRtVal"])

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]

    # steering angle deg값이 이상함. mdps값이 더 신뢰가 가는듯.. torque steering 차량도 확인해야함.
    #ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"] * -1
    #ret.steeringAngleDeg = cp.vl["MDPS"]["STEERING_ANGLE"] * -1
    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      ret.steeringAngleDeg = cp.vl["MDPS"]["STEERING_ANGLE_2"] * -1
    else:
      ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"] * -1

    # 0x125 carries an unsigned magnitude on this shared CAN-FD layout.
    # Derive its direction from that same sensor, including angle-control cars.
    ret.steeringRateDeg = self.steering_rate_sign.update(cp, now)

    trailer_signal = self.trailer_status is not None and self.trailer_status["TRAILER_CONNECTED"] != 0
    if trailer_signal:
      # Rising edge is immediate so trailer-specific behavior is preserved.
      self.trailer_timeout_cnt = 0
      self.trailer_connected = True
    elif self.trailer_connected:
      # During ignition-off, the trailer bit can clear before the cluster shuts down.
      # Keep suppression active through that transient, while still detecting a real
      # disconnect after 5 seconds at the 100 Hz CarState update rate.
      self.trailer_timeout_cnt += 1
      if self.trailer_timeout_cnt > TRAILER_DISCONNECT_GRACE_FRAMES:
        self.trailer_connected = False
    else:
      self.trailer_timeout_cnt = 0

    ret.trailerConnected = self.trailer_connected

    if self.trailer_connected != self.trailer_connected_prev:
      print(f"[TRAILER_DEBUG] connected={self.trailer_connected} timeout={self.trailer_timeout_cnt}")
      self.trailer_connected_prev = self.trailer_connected

    ret.steeringTorque = cp.vl["MDPS"]["STEERING_COL_TORQUE"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["STEERING_OUT_TORQUE"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["LKA_FAULT"] != 0 or cp.vl["MDPS"]["LFA2_FAULT"] != 0
    #ret.steerFaultTemporary = False

    self._update_blinker_stalks(ret)

    blinkers_info = self.blinkers if self.blinkers is not None else self.blinkers_alt if self.blinkers_alt is not None else None
    if blinkers_info is not None:
      left_blinker_lamp = blinkers_info["LEFT_LAMP"] or blinkers_info["LEFT_LAMP_ALT"]
      right_blinker_lamp = blinkers_info["RIGHT_LAMP"] or blinkers_info["RIGHT_LAMP_ALT"]
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, left_blinker_lamp, right_blinker_lamp)
      ret.blinkerLamp = 1 if left_blinker_lamp else 2 if right_blinker_lamp else 0

    if self.CP.enableBsm:
      if self.cp_bsm is None:
        if 442 in cp.seen_addresses:
          self.cp_bsm = cp
          print("######## BSM in ECAN")
        elif 442 in cp_cam.seen_addresses:
          self.cp_bsm = cp_cam
          print("######## BSM in CAM")
      else:
        bsm_info = self.cp_bsm.vl["BLINDSPOTS_REAR_CORNERS"]
        ret.leftBlindspot = (bsm_info["FL_INDICATOR"] + bsm_info["INDICATOR_LEFT_TWO"] + bsm_info["INDICATOR_LEFT_FOUR"]) > 0
        ret.rightBlindspot = (bsm_info["FR_INDICATOR"] + bsm_info["INDICATOR_RIGHT_TWO"] + bsm_info["INDICATOR_RIGHT_FOUR"]) > 0
      front = front_bsd(self.cp_bsm_front, now)
      if front is not None:
        ret.leftBlindspot |= front[0]
        ret.rightBlindspot |= front[1]

    prev_main_buttons = self.main_buttons[-1]
    if self.cruise_buttons_alt2 is not None:
      self.main_buttons.extend([1 if int(self.cruise_buttons_alt2.get("CRUISE_BUTTONS", 0)) == 8 else 0])
    else:
      adaptive_main = cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"]
      normal_main = cp.vl_all[self.cruise_btns_msg_canfd]["NORMAL_CRUISE_MAIN_BTN"]
      self.main_buttons.extend(int(adaptive or normal) for adaptive, normal in zip(adaptive_main, normal_main, strict=True))
    main_button_released = self.main_buttons[-1] != prev_main_buttons and not self.main_buttons[-1]

    # cruise state
    if self.cruise_buttons_alt2 is not None:
      cruise_button = self.cruise_buttons_alt2["CRUISE_BUTTONS"]
    else:
      cruise_button = cp.vl[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"]
    if self.CP.flags & HyundaiFlags.CAMERA_SCC.value:
      self.MainMode_ACC = cp_cam.vl["SCC_CONTROL"]["MainMode_ACC"] == 1
      self.ACCMode = cp_cam.vl["SCC_CONTROL"]["ACCMode"]
      self.LFA_ICON = cp_cam.vl["LFAHDA_CLUSTER"]["HDA_LFA_SymSta"]
      self._update_stock_adopt(0x1A0 in cp_cam.seen_addresses, cp_cam.vl["SCC_CONTROL"]["VSetDis"] * speed_factor,
                               cruise_button == Buttons.CANCEL or bool(self.main_buttons[-1]) or main_button_released
                               or self.out.cruiseCancelState or self.out.activateCruise < 0)
    self._update_canfd_main_enabled(cruise_button, main_button_released)
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = self.main_enabled and self.controls_ready_count >= READY_COUNT_OK #cp.vl["TCS"]["ACCEnable"] == 0

    avh_state = cp.vl["ESP_STATUS"]["AVH_Sta"]
    self.canfdSccHoldActive = avh_state == 1
    avh_lamp = cp.vl["ESP_STATUS"]["AVH_LAMP"]
    ret.brakeHoldActive, self.canfdAvhReleaseGraceFrames = update_canfd_auto_hold_interlock_state(
      avh_state, avh_lamp, self.canfdOemBrakeHoldLatched, self.canfdAvhReleaseGraceFrames,
    )
    self.canfdOemBrakeHoldLatched = ret.brakeHoldActive
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      acc_req = cp.vl["TCS"]["ACC_REQ"]
      ret.cruiseState.enabled = acc_req == 1
      ret.cruiseState.standstill = False
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      scc = fresh_values(cp_cruise_info, "SCC_CONTROL", 0x1A0, 32, now)
      if scc is not None and scc["MainMode_ACC"] == 1 and 1 <= scc["DISTANCE_SETTING"] <= 4:
        ret.pcmCruiseGap = int(scc["DISTANCE_SETTING"])
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      if cp_cruise_info.vl["SCC_CONTROL"]["MainMode_ACC"] == 1: # carrot
        ret.cruiseState.available = self.main_enabled = True
        ret.pcmCruiseGap = int(np.clip(cp_cruise_info.vl["SCC_CONTROL"]["DISTANCE_SETTING"], 1, 4))
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["InfoDisplay"] >= 4
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor

    # The optional 250m trigger uses OEM BSD independently of corner display data.
    if self.CP.enableBsm:
      ret.tbtRearInputsAvailable, ret.tbtRightRearBlocked = tbt_bsd_inputs(
        self.cp_bsm, now, self.cp_bsm_front)

    speed_limit_cam = False
    corner = False
    corner_infos = [info for info in (self.adrv_0x1ea, self.ccnc_0x162) if info is not None]
    if corner_infos:
      def corner_max(signal):
        return max(info[signal] for info in corner_infos)

      ret.leftLongDist = self.lf_distance = corner_max("LF_DETECT_DISTANCE")
      ret.rightLongDist = self.rf_distance = corner_max("RF_DETECT_DISTANCE")
      self.lr_distance = corner_max("LR_DETECT_DISTANCE")
      self.rr_distance = corner_max("RR_DETECT_DISTANCE")
      ret.leftLatDist = corner_max("LF_DETECT_LATERAL")
      ret.rightLatDist = corner_max("RF_DETECT_LATERAL")
      ret.leftRearLongDist = self.lr_distance
      ret.rightRearLongDist = self.rr_distance
      ret.leftRearLatDist = corner_max("LR_DETECT_LATERAL")
      ret.rightRearLatDist = corner_max("RR_DETECT_LATERAL")
      corner = True
    if corner:
      raw_corner_radar_enabled = (
        self.op_params.get_int("EnableCornerRadar") > 0 and
        bool(self.CP.extFlags & (HyundaiExtFlags.CORNER_RADAR_OBJECTS_235.value |
                                 HyundaiExtFlags.CORNER_RADAR_OBJECTS_180.value))
      )
      left_front_block = (not raw_corner_radar_enabled) and 0 < ret.leftLongDist < 7.0
      right_front_block = (not raw_corner_radar_enabled) and 0 < ret.rightLongDist < 7.0
      rear_block_dist = 5.0 if raw_corner_radar_enabled else 7.0
      left_rear_block = 0 < self.lr_distance < rear_block_dist
      right_rear_block = 0 < self.rr_distance < rear_block_dist
      left_block = left_front_block or left_rear_block
      right_block = right_front_block or right_rear_block
      if left_block:
        ret.leftBlindspot = True
      if right_block:
        ret.rightBlindspot = True

    if self.hda_info_4a3 is not None:
      speedLimit = self.hda_info_4a3["SPEED_LIMIT"]
      if not self.is_metric:
        speedLimit *= CV.MPH_TO_KPH
      ret.speedLimit = speedLimit if speedLimit < 255 else 0
      if int(self.hda_info_4a3["MapSource"]) == 2:
        speed_limit_cam = True

    if self.canfd_wrapped_navi:
      speed_limit_cam = self._update_pv5_camera_warning(cp, cp_alt)
    elif (self.CP.carFingerprint == CAR.GENESIS_GV80_PE and self.is_metric and ret.speedLimit == 0 and
          self._pv5_navi_message_fresh(cp, cp_alt, CANFD_NAVI_STATUS_MSG, 0x380, 24)):
      # A-CAN 0x380/24B byte 12 carries cluster speed limit (km/h) as fallback when 0x4A3 reports 0.
      status_limit = cp_alt.dat.get(0x380, b"")[12]
      if 0 < status_limit < 255:
        ret.speedLimit = status_limit
    ret.clusterSpeedLimit = self._cluster_speed_limit(cp, cp_cam)

    ret.gearStep = cp.vl["GEAR"]["GEAR_STEP"] if self.GEAR else 0
    if 1 <= ret.gearStep <= 8 and ret.gearShifter == GearShifter.unknown:
      ret.gearShifter = GearShifter.drive
    if self.GEAR_ALT:
      gear_step_alt = int(cp.vl["GEAR_ALT"]["GEAR_STEP"])
      ret.gearStep = gear_step_alt
      if self.CP.carFingerprint in (CAR.GENESIS_GV80, CAR.GENESIS_GV80_PE) and not (ret.gearShifter == GearShifter.drive and 1 <= gear_step_alt <= 8):
        ret.gearStep = 0

    lane_info = self.cam_0x2a4 if self.cam_0x2a4 is not None else self.cam_0x362
    ret.laneLineInfoMonoTime = lane_line_time((self.cp_cam, self.cp_alt), lane_info)

    if lane_info is not None:
      left_lane_prob = lane_info["LEFT_LANE_PROB"]
      right_lane_prob = lane_info["RIGHT_LANE_PROB"]
      left_lane_type = lane_info["LEFT_LANE_TYPE"] # 0: dashed, 1: solid, 2: undecided, 3: road edge, 4: DLM Inner Solid, 5: DLM InnerDashed, 6:DLM Inner Undecided, 7: Botts Dots, 8: Barrier
      right_lane_type = lane_info["RIGHT_LANE_TYPE"]
      left_lane_color = lane_info["LEFT_LANE_COLOR"]  # 0: none, 1: white, 2: yellow, 3: blue
      right_lane_color = lane_info["RIGHT_LANE_COLOR"]
      left_lane_info = left_lane_color * 10 + left_lane_type
      right_lane_info = right_lane_color * 10 + right_lane_type
      ret.leftLaneLine = left_lane_info
      ret.rightLaneLine = right_lane_info

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      if self.manual_speed_limit_assist is not None:
        #ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1
        ret.cruiseState.nonAdaptive = self.manual_speed_limit_assist["MSLA_ENABLED"] == 1

    if self.LOCAL_TIME and self.hda_info_4a3 is not None:
      ret.datetime = self._local_time_ms(cp.vl["LOCAL_TIME"], int(self.hda_info_4a3["CountryCode"]))

    prev_cruise_buttons = self.cruise_buttons[-1]
    #self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    #carrot {{

    if self.cruise_buttons_alt2 is not None:
      if int(self.cruise_buttons_alt2.get("LFA_BTN", 0)) == 1:
        cruise_button = [Buttons.LFA_BUTTON]
      else:
        v = int(self.cruise_buttons_alt2.get("CRUISE_BUTTONS", 0))
        cruise_button = [v if v < 5 else Buttons.NONE]
    elif cp.vl[self.cruise_btns_msg_canfd]["LFA_BTN"]:
      cruise_button = [Buttons.LFA_BUTTON]
    else:
      cruise_button = cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"]

    self.cruise_buttons.extend(cruise_button)
    # }} carrot


    #if self.cruise_btns_msg_canfd in cp.vl:
    #  self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])
    """
    if self.cruise_btns_msg_canfd in cp.vl: #carrot
      if not cp.vl[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"]:
        pass
        #print("empty cruise btns...")
      else:
        self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])
     """
    self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    speed_conv = CV.KPH_TO_MS # if self.is_metric else CV.MPH_TO_MS
    cluSpeed = cp.vl["CRUISE_BUTTONS_ALT"]["CLU_SPEED"]
    ret.vEgoCluster = cluSpeed  * speed_conv # MPH단위에서도 KPH로 나오는듯..
    vEgoClu, aEgoClu = self.update_clu_speed_kf(ret.vEgoCluster)
    ret.vCluRatio = (ret.vEgo / vEgoClu) if (vEgoClu > 3. and ret.vEgo > 3.) else 1.0

    distance_time_changed = self._update_vehicle_speed_camera_params()
    speedcam_warning_active, speedcam_warning_speed = speed_limit_cam, ret.speedLimit
    speed_limit_cam = self._update_vehicle_navi_events(cp, ret, speed_limit_cam, cp_alt) or speed_limit_cam
    speedcam_accel_rising = self.cruise_buttons[-1] == Buttons.RES_ACCEL and prev_cruise_buttons != Buttons.RES_ACCEL
    speedcam_gas_tok = self._update_speedcam_gas_tok(ret.gasPressed)
    speed_limit_cam = self._apply_speedcam_policy(ret, speed_limit_cam, speedcam_warning_active, speedcam_warning_speed,
                                                  speedcam_accel_rising, speedcam_gas_tok)
    self._apply_speedcam_bump_cancel(ret, speedcam_accel_rising, speedcam_gas_tok)
    self.update_speed_limit(ret, speed_limit_cam, distance_time_changed)
    speedcam_decel_long_press = self._update_speedcam_decel_long_press()
    self._apply_section_average(ret, speedcam_accel_rising, speedcam_gas_tok, speedcam_decel_long_press)

    paddle_button = self.paddle_button_prev
    if self.cruise_btns_msg_canfd == "CRUISE_BUTTONS":
      paddle_button = 1 if cp.vl["CRUISE_BUTTONS"]["LEFT_PADDLE"] == 1 else 2 if cp.vl["CRUISE_BUTTONS"]["RIGHT_PADDLE"] == 1 else 0
    elif self.gear_msg_canfd == "GEAR":
      paddle_button = 1 if cp.vl["GEAR"]["LEFT_PADDLE"] == 1 else 2 if cp.vl["GEAR"]["RIGHT_PADDLE"] == 1 else 0
    # A held paddle reads 0 for 0.1-0.2 s every few frames; bridge 0.3 s so SCC does not re-engage under the
    # still-held paddle (that re-engage raised the cluster's "paddle shifter conditions not met" popup, 11-03 18:24).
    self.paddle_hold_frames = 30 if paddle_button > 0 else max(0, self.paddle_hold_frames - 1)
    # the paddle gate of create_acc_control_scc2 (sent on CAMERA_SCC only): our accel is not applied while it holds.
    # Moving only: at a standstill LoC is in stopping (no stale plan, no surge) and must keep the stop-lead filter,
    # DM standstill pause and StopReq it has there.
    ret.paddlePause = bool(self.CP.flags & HyundaiFlags.CAMERA_SCC) and self.paddle_hold_frames > 0 and not ret.standstill

    # Filter the Python list before the single capnp assignment: re-assigning a
    # capnp list field from itself clears the source first and zeroes every event.
    ret.buttonEvents = self._hold_speedcam_decel(self._swallow_speedcam_accel([
      *create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
      *create_button_events(paddle_button, self.paddle_button_prev, {1: ButtonType.paddleLeft, 2: ButtonType.paddleRight}),
      *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise})]), speedcam_decel_long_press)

    self.paddle_button_prev = paddle_button

    return ret

  def get_can_parsers_canfd(self, CP):
    # Register stock-navigation position/route/profile messages as optional
    # from startup so dynamic fingerprint timing cannot miss sparse profiles.
    wrapped_navi = CP.carFingerprint == CAR.KIA_PV5
    ev4_navi = CP.carFingerprint == CAR.KIA_EV4
    if wrapped_navi:
      msgs = [(CANFD_HDA_INFO_MSG, math.nan), (CANFD_NAVI_POSITION_MSG, math.nan),
              (CANFD_NAVI_PROFILE_MSG, math.nan),
              (CANFD_NAVI_SEGMENT_MSG, math.nan), (CANFD_NAVI_PROSHORT_MSG, math.nan),
              (CANFD_NAVI_RAMP_MSG, math.nan), (CANFD_NAVI_STUB_MSG, math.nan),
              (CANFD_NAVI_TBT_MSG, math.nan)]
      alt_msgs = [(CANFD_NAVI_STATUS_MSG, math.nan)]
    elif ev4_navi:
      msgs = [(CANFD_HDA_INFO_MSG, math.nan), (CANFD_NAVI_POSITION_MSG, math.nan),
              (CANFD_NAVI_SEGMENT_MSG, math.nan), (CANFD_NAVI_PROFILE_MSG, math.nan),
              (CANFD_NAVI_PROSHORT_MSG, math.nan), (CANFD_NAVI_RAMP_MSG, math.nan),
              (CANFD_NAVI_STUB_MSG, math.nan), (CANFD_NAVI_TBT_MSG, math.nan)]
      alt_msgs = [(CANFD_NAVI_STATUS_MSG, math.nan)]
    else:
      msgs = [
        ("HDA_INFO_4A3", math.nan),
        ("NEW_MSG_4B4", math.nan),
        ("NEW_MSG_4B9", math.nan),
        ("NEW_MSG_4BE", math.nan),
        (LEGACY_NAVI_SEGMENT_4B5_MSG, math.nan),
        (LEGACY_NAVI_POSITION_4DE_MSG, math.nan),
        (LEGACY_NAVI_PROSHORT_MSG, math.nan),
        (LEGACY_NAVI_PROSHORT_4B7_MSG, math.nan),
        (LEGACY_NAVI_RAMP_4B0_MSG, math.nan),
        (LEGACY_NAVI_STUB_MSG, math.nan),
      ]
      alt_msgs = []
      if CP.carFingerprint == CAR.GENESIS_GV80_PE:
        msgs.append((LEGACY_NAVI_RAMP_4DC_MSG, math.nan))
        alt_msgs.append((CANFD_NAVI_STATUS_MSG, math.nan))
    msgs.append((LEGACY_NAVI_PROFILE_4B8_MSG, math.nan))
    if CP.carFingerprint == CAR.GENESIS_GV80:
      msgs += [("SPAS2", math.nan)]
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        ("CRUISE_BUTTONS", 50)
      ]

    CAN = CanBus(CP)
    pt_overlay = CANFD_NAVI_TBT_DBC if ev4_navi or wrapped_navi else (
      GV80_PE_DBC if CP.carFingerprint == CAR.GENESIS_GV80_PE else None
    )
    if CP.carFingerprint == CAR.KIA_CARNIVAL_4TH_GEN:
      pt_overlay = DBC_5W
      msgs.extend((address, math.nan) for address in ADDRESSES_5W)
    pt_parser = register_vehicle_gps(CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CAN.ECAN, dbc_overlay=pt_overlay))
    # Validate route, turn and liveness frame sizes before they enter vl_all,
    # including malformed frames followed by a valid frame in the same batch.
    nav_addresses = (0x09A, 0x099, 0x363, 0x364) if ev4_navi or wrapped_navi else (0x4BF, 0x4B9, 0x4B4, 0x4A3)
    if CP.carFingerprint == CAR.GENESIS_GV80_PE:
      nav_addresses += (0x4DC,)
    if CP.carFingerprint == CAR.KIA_CARNIVAL_4TH_GEN:
      nav_addresses += ADDRESSES_5W
    for address in nav_addresses:
      pt_parser.message_states[address].enforce_size = True
    if CP.extFlags & HyundaiExtFlags.EV_MODE_STATUS_230:
      # Display-only while the signal is fleet-validated: checksum and freshness
      # gate the value without making a counter/alive fault disable controls.
      pt_parser._add_message(EV_MODE_STATUS_MSG, math.nan, ignore_counter=True)

    parsers = {
      Bus.pt: pt_parser,
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CAN.CAM),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], alt_msgs, CAN.ACAN),
    }
    if not (ev4_navi or wrapped_navi):
      navi_parser = CANParser(CANFD_NAVI_TBT_DBC, [(CANFD_NAVI_TBT_MSG, math.nan)], CAN.ECAN)
      parsers[Bus.navi] = navi_parser
      # Existing tooling can build the parser set without a CarState instance.
      if self is not None:
        self.vehicle_navi_tbt_parser = navi_parser
    return parsers

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    parsers = {
      # EMS21 carries SCR_UREA_LEVEL on diesel platforms. NaN frequency makes
      # it optional, so gasoline/EV platforms do not fail CAN validity.
      Bus.pt: register_vehicle_gps(CANParser(DBC[CP.carFingerprint][Bus.pt], [("EMS21", math.nan)], 0)),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
    pedal_interceptor_params = get_pedal_interceptor_params(CP)
    if pedal_interceptor_params is not None:
      parsers[Bus.party] = CANParser(pedal_interceptor_params.dbc_name, [("GAS_SENSOR", PEDAL_INTERCEPTOR_RX_FREQUENCY)],
                                    PEDAL_INTERCEPTOR_BUS)
      # Register the configured OEM CC input at its actual receive rate.
      parsers[Bus.pt]._add_message(pedal_interceptor_params.cruise_ready[0], 10)
    return parsers
