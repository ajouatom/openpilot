import math
import time

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.params import Params
from openpilot.common.tbt_signal import BT_LEFT, BT_RIGHT, TBT_RIGHT, lane_input
from openpilot.selfdrive.carrot.bluetooth.model import CommandReader, RUNTIME, read_json
from openpilot.selfdrive.carrot.bluetooth.physical import HOLD_PATH
from openpilot.selfdrive.carrot.lane_type import marking as lane_marking
from openpilot.selfdrive.controls.lib.desire_lib.boundary_indicator import BoundaryIndicator
from openpilot.selfdrive.controls.lib.desire_lib.boundary_lane import MANUAL_INDICATOR_MIN_SPEED
from openpilot.selfdrive.controls.lib.desire_lib.indicator_observer import ModelIndicator
from openpilot.selfdrive.controls.lib.desire_lib.assistant_lane import AssistantLane
from openpilot.selfdrive.controls.lib.desire_lib.tesla_turn import TeslaTurnJourney

from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, TurnDirection,
  LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX,
  BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
  DESIRES, TURN_DESIRES
)
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState
from openpilot.selfdrive.controls.lib.desire_lib.turn_sequence import TurnSequence
from openpilot.selfdrive.controls.lib.desire_lib.atc_gap import target_front_clear
from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type
from openpilot.selfdrive.controls.lib.desire_lib.lever import LEVER_LATCHED, LEVER_REQUEST_WAIT_S, LaneCrossing, LeverForcedTurn, LeverRequestWait, lever_maneuver

# CcncLaneTypeDetection (HDA1 CCNC, user 11-18): a yellow the display recogniser confirmed this recently counts as the
# camera's yellow for LaneLineCheck 0. 5 s = the cluster's driving hold (ccnc_lane_marking.HOLD_S), but not the
# cluster's unlimited hold while a blinker is on: that restores a yellow seen any time before and would block the change.
RECOGNISED_YELLOW_HOLD_NS = 5_000_000_000

# Without a model-detected crossing, a lever press this early in laneChangeFinishing is still the driver
# re-lighting the lamp of the change that just crossed, not a request for the next one.
STALK_QUEUE_GUARD_S = 0.3
# Two one-touch presses on the same side this close together ask for two lane changes in a row. A slower second press
# stays the existing "re-light this change's lamp" (ignored before the crossing).
DOUBLE_TAP_S = 0.3
# An accepted App action may wait for interlocks, but must not start unexpectedly much later.
AUTO_APP_WAIT_S = 10.0
ATC_DASHED_CONFIRM_S = 0.2


EARLIER_EXIT_ROUTE_WINDOW_M = 250.0  # route exit stub may sit this far from the TBT point (logs: -109..+14 m)
EARLIER_EXIT_MIN_GAP_M = 100.0
EARLIER_EXIT_MARGIN_M = 30.0
EARLIER_EXIT_TAPER_SEARCH_M = 450.0

class DesireHelper:
  def __init__(self, tesla_auto_signals=False, boundary_indicator_supported=False, *, fingerprint='', native_voice_signal=False,
               kick_supported=False):
    self.params = Params()
    # carrot-wip's KickOutput path (CANFD_BLINKER_KICK harness only); modeld does not pass it on this branch, so False
    self.kick_supported = kick_supported
    self.boundary_indicator_supported = boundary_indicator_supported
    self.tesla_wheel_supported = fingerprint in ("TESLA_MODEL_3", "TESLA_MODEL_Y")
    self.boundary_indicator_enabled = False
    self.manual_turn_indicator_enabled = False
    journal = read_json(RUNTIME/'boundary-indicator.json', {}) if fingerprint or boundary_indicator_supported else {}
    journal = journal if isinstance(journal, dict) else {}
    self.boundary_indicator = BoundaryIndicator(
      journal if boundary_indicator_supported or journal.get('voice_fingerprint') == fingerprint else None,
      minimum_speed=MANUAL_INDICATOR_MIN_SPEED)
    self.model_indicator = ModelIndicator()
    self.model_desire_indicator_enabled = False
    self.model_path_indicator_enabled = False
    self.indicator_journal_time = 0.
    self.journal = self.hold = self.kick_feedback = self.indicator_config = None
    self.bluetooth_commands = CommandReader('lane')
    self.assistant_lane = AssistantLane(fingerprint=fingerprint, native_signal=native_voice_signal)
    self.kick_mode = None
    self.tbt_lane_signal = False
    self.tbt_lane_input = False
    self.bluetooth_lane_signal = BLINKER_NONE
    self.manual_indicator_minimum = 0.  # carrot-wip a31a59ca: only with kick_supported (False on this branch)
    self.frame = 0

    # FSM core
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = 0.0
    self.maneuver_type = "none"  # "none" / "turn" / "lane_change"

    self.desire = log.Desire.none
    self.turn_direction = TurnDirection.none
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.desire_disable_count = 0
    self.turn_disable_count = 0
    self.turn_sequence = TurnSequence()

    # per-side states
    self.left = SideState("left")
    self.right = SideState("right")

    # blinker/ATC state (원본 변수들 유지)
    self.blinker_ignore = False
    self.driver_blinker_state = BLINKER_NONE
    self.carrot_blinker_state = BLINKER_NONE
    self.carrot_lane_change_count = 0
    self.carrot_cmd_index_last = 0
    self.atc_type = ""
    self.atc_active = 0  # 0: 없음, 1: ATC 동작, 2: 충돌
    self.atc_lane_change = False
    self.waiting_driver_request = False
    self.atc_unverified_lamp = BLINKER_NONE

    # auto lane change
    self.auto_lane_change_enable = False
    self.next_lane_change = False
    self.atc_dashed_count = 0
    self.atc_dashed_time = 0.0
    self.atc_repeat_crossed = False

    # turn-signal lever presses (carState.*BlinkerStalkCount): an explicit request for the next lane change
    self.stalk_counts = None
    self.queued_lane_change = BLINKER_NONE
    self.double_tap_side = BLINKER_NONE  # a double one-touch asked for a second lane change after this one
    self.queued_from_double = False
    self.lane_change_double = False  # modelV2.meta.laneChangeDouble: from the double press until the second change starts
    self.last_press_side = BLINKER_NONE
    self.last_press_frame = -1000
    self.finishing_timer = 0.0
    self.queued_wait = 0.0
    self.lever_wait = LeverRequestWait()
    self.lever_forced_turn = LeverForcedTurn()
    self.crossing = LaneCrossing()
    self.auto_turn_signal = LaneChangeDirection.none
    self.auto_turn_signal_lane_change = False
    self.blinker_hold_direction = LaneChangeDirection.none  # modelV2.meta.laneChangeBlinkerHold
    self.lever_turn = False  # modelV2.meta.leverTurn: the turn desire comes from a latched lever
    self.tesla_auto_signals = tesla_auto_signals
    self.auto_signal_direction = LaneChangeDirection.none
    self.auto_signal_request_id = 0
    self._auto_signal_counter = time.monotonic_ns()
    self._auto_lane_completed = False
    self._auto_lane_direction = LaneChangeDirection.none
    self._auto_app_direction = BLINKER_NONE
    self._auto_app_wait = 0.0
    self._auto_app_deadline = 0.0
    self._auto_atc_type = ""
    self._driver_signal_counts = None
    self._manual_signal_direction = BLINKER_NONE
    self._manual_signal_grace = 0.0
    self.auto_turn_journey = TeslaTurnJourney()

    # keep pulse
    self.keep_pulse_timer = 0.0

    # params
    self.laneChangeNeedTorque = 0
    self.laneChangeBsd = 0
    self.laneLineCheck = 0
    self.lane_type_on = False   # CcncLaneTypeDetection 1..3
    self.lane_marking = None    # modeld: latest parsed recogniser packet (customReservedRawData2)
    self.recognised_yellow_ns = {'left': None, 'right': None}
    self.laneChangeDelay = 0.0
    self.blinkerLatchedTurn = 0.0  # m/s, 0 = off
    self.laneChangeLeverWait = False
    self.kick_model = False  # CanfdBlinkerKick + CanfdBlinkerKickModelMode != 1: carcontroller kicks the lamp on a model start
    self.kick_turn = BLINKER_NONE  # navigation turn side seen last frame (_own_kick_turn)

    # misc
    self.prev_desire_enabled = False
    self.desireLog = ""

    # externally readable flags
    self.lane_change_available_left = False
    self.lane_change_available_right = False

  # ─────────────────────────────────────────────
  # params/model
  # ─────────────────────────────────────────────
  def bind_cereal(self, io):
    from openpilot.selfdrive.carrot.control_messages import Latest
    from openpilot.selfdrive.carrot.indicator_messages import indicator_state, read_signal
    self.bluetooth_commands.bind_cereal()
    self.journal = self.hold = Latest('carrotIndicator', indicator_state)
    if self.assistant_lane.native_signal:
      native = Latest('carrotNativeSignal', read_signal)
      self.assistant_lane.bind_cereal(io, lambda: {'signal': native.get(.35, {})})
    else:
      self.assistant_lane.bind_cereal(io, lambda: self.hold.get(.6, {}))
    if self.boundary_indicator_supported:
      self.kick_feedback = Latest('carrotKickIndicator', indicator_state) if self.kick_supported else None
      self.indicator_config = io.watch(self._load_indicator_settings, .04)

  def read_indicator_settings(self):
    if self.indicator_config is not None:
      return self.indicator_config.get(.2, (0, False, False, False, False, False))
    return self._load_indicator_settings()

  def _load_indicator_settings(self):
    # Configuration only. Journal, lamp ownership and live commands are evaluated in update().
    mode = self.params.get_int("AutoBlinkerControl")
    kick = self.params.get_bool("CanfdBlinkerKick")
    supported = self.kick_supported if kick else self.boundary_indicator_supported
    lamp_mode = supported and mode in (1, 2) and not self.params.get_bool("CanfdBlinkerControl")
    return (mode, kick, lamp_mode and self.params.get_bool("ManualLaneChangeIndicator"),
            lamp_mode and self.params.get_bool("ManualTurnIndicator"),
            lamp_mode and self.params.get_bool("ModelDesireIndicator"),
            lamp_mode and self.params.get_bool("ModelPathIndicator"))

  def _update_params_periodic(self, indicator_settings=None):
    if self.kick_supported or self.boundary_indicator_supported and (self.frame == 1 or self.frame % 20 == 0):
      (mode, kick, self.boundary_indicator_enabled, self.manual_turn_indicator_enabled,
       self.model_desire_indicator_enabled, self.model_path_indicator_enabled) = (
        self.read_indicator_settings() if indicator_settings is None else indicator_settings)
      self.manual_indicator_minimum = 2. if self.kick_supported and kick else 0.
      # Low-speed TBT source waits for this ownership acknowledgement BEFORE
      # sending a lamp-only command. Also restores masks after process restart.
      if self.kick_feedback is not None:
        self.hold = self.kick_feedback if kick else self.journal
      journal = self.hold.get(.1, {}) if self.journal is not None else read_json(RUNTIME/'boundary-indicator.json', {})
      journal = journal if isinstance(journal, dict) else {}
      stamp, direction = journal.get('time'), journal.get('mask', journal.get('direction'))
      now = time.monotonic()
      self.kick_mode = mode if self.kick_supported and kick else None
      if (type(stamp) in (int, float) and math.isfinite(stamp) and self.indicator_journal_time < stamp <= now and
          now-stamp < 20 and type(direction) is int and direction in (1, 2, 3)):
        self.boundary_indicator.own(now, direction)
        self.indicator_journal_time = stamp
    if self.frame % 100 == 0:
      self.laneChangeNeedTorque = self.params.get_int("LaneChangeNeedTorque")
      self.laneChangeBsd = self.params.get_int("LaneChangeBsd")
      self.laneLineCheck = self.params.get_int("LaneLineCheck")
      self.lane_type_on = lane_marking.rate_of(self.params) > 0
      self.laneChangeDelay = self.params.get_float("LaneChangeDelay") * 0.1
      self.blinkerLatchedTurn = self.params.get_int("BlinkerLatchedTurn") * CV.KPH_TO_MS
      self.laneChangeLeverWait = self.params.get_bool("LaneChangeLeverWait")
      self.kick_model = self.params.get_bool("CanfdBlinkerKick") and self.params.get_int("CanfdBlinkerKickModelMode") != 1

  def _check_desire_state(self, modeldata, carstate, maneuver_type):
    desire_state = modeldata.meta.desireState
    orientation_rate = abs(modeldata.orientationRate.z[5])
    orientation_rate_future = abs(modeldata.orientationRate.z[15])

    self.turn_desire_state = (desire_state[1] + desire_state[2]) > 0.1

    if maneuver_type == "turn" and abs(carstate.steeringAngleDeg) > 80 and orientation_rate_future < orientation_rate:
      self.turn_disable_count = int(10.0 / DT_MDL)
    else:
      self.turn_disable_count = max(0, self.turn_disable_count - 1)

  # ─────────────────────────────────────────────
  # blinkers/ATC (원본 로직 유지, side 계산은 별개)
  # ─────────────────────────────────────────────
  def _update_driver_blinker(self, carstate, *, valid=True):
    self.tbt_lane_input = False
    lamps = carstate.leftBlinker * 1 + carstate.rightBlinker * 2
    st = self.boundary_indicator.filter_lamp(lamps)
    if self.tesla_auto_signals or self.kick_supported and self.boundary_indicator.blocked:
      driver_lamps = lamps if self.kick_supported else st
      driver = int(getattr(carstate, "turnSignalDriverDirection", 0))
      driver_valid = valid and bool(getattr(carstate, "turnSignalDriverValid", False))
      counts = (getattr(carstate, "leftBlinkerStalkCount", 0), getattr(carstate, "rightBlinkerStalkCount", 0))
      last, self._driver_signal_counts = self._driver_signal_counts, counts
      left_press, right_press = (counts[0] != last[0], counts[1] != last[1]) if last else (False, False)
      press = (BLINKER_LEFT if left_press else BLINKER_RIGHT) if left_press != right_press else BLINKER_NONE
      if driver_lamps == 3:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
      elif not driver_valid:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
        st = BLINKER_NONE
      elif driver in (1, 2) or press:
        self._manual_signal_direction = driver or press
        self._manual_signal_grace = 1.0
        st = self._manual_signal_direction
      elif driver_lamps == self._manual_signal_direction and driver_lamps:
        st = self._manual_signal_direction
        self._manual_signal_grace = 0.5
      elif st != 3 and self._manual_signal_grace > DT_MDL:
        self._manual_signal_grace -= DT_MDL
        st = BLINKER_NONE
      else:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
        st = BLINKER_NONE
    elif self.kick_supported:
      self._manual_signal_direction = BLINKER_NONE
      self._manual_signal_grace = 0.0
      self._driver_signal_counts = (getattr(carstate, 'leftBlinkerStalkCount', 0),
                                    getattr(carstate, 'rightBlinkerStalkCount', 0))
    # An admitted native TBT signal or explicit remote tap is intentional input, unlike
    # manual/model/low-speed indication. Require the real lamp and a neutral,
    # valid driver lever; ordinary lane/BSD/torque/FSM admission still follows.
    requested = self.bluetooth_lane_signal or (BLINKER_RIGHT if self.tbt_lane_signal else BLINKER_NONE)
    if (requested and valid and lamps == requested and st == BLINKER_NONE and
        self._manual_signal_direction == BLINKER_NONE and carstate.vEgo >= LANE_CHANGE_SPEED_MIN and
        (self.bluetooth_lane_signal or not carstate.steeringPressed) and not getattr(carstate, 'blinkerLever', 0) and
        getattr(carstate, 'turnSignalDriverValid', False) and getattr(carstate, 'turnSignalDriverDirection', 0) == 0):
      st = requested
      self.tbt_lane_input = bool(self.tbt_lane_signal and not self.bluetooth_lane_signal)
    changed = st != self.driver_blinker_state
    self.driver_blinker_state = st

    enabled = st in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.laneChangeNeedTorque < 0:
      enabled = False
    return st, changed, enabled

  def _update_stalk(self, carstate, *, valid=True) -> int:
    """Side of a turn-signal lever press since the last update (BLINKER_LEFT/RIGHT), else BLINKER_NONE.

    The lamp-based blinker cannot show a press while the lamp is already flashing (one press flashes
    for ~4 s); the lever counters can, and a counter never misses a press between 20 Hz updates.
    """
    counts = (getattr(carstate, "leftBlinkerStalkCount", None), getattr(carstate, "rightBlinkerStalkCount", None))
    if counts[0] is None or counts[1] is None:
      return BLINKER_NONE
    last, self.stalk_counts = self.stalk_counts, counts
    if last is None:
      return BLINKER_NONE
    if self.tesla_auto_signals or self.kick_supported and self.boundary_indicator.blocked:
      left_press, right_press = counts[0] != last[0], counts[1] != last[1]
      if (carstate.leftBlinker and carstate.rightBlinker) or \
         not valid or not getattr(carstate, "turnSignalDriverValid", False) or left_press == right_press:
        return BLINKER_NONE
      direction = BLINKER_LEFT if left_press else BLINKER_RIGHT
      driver = getattr(carstate, "turnSignalDriverDirection", 0)
      return direction if driver in (0, direction) else BLINKER_NONE
    if counts[0] != last[0]:
      return BLINKER_LEFT
    if counts[1] != last[1]:
      return BLINKER_RIGHT
    return BLINKER_NONE

  @staticmethod
  def _controlled_access_road(carstate):
    return bool(getattr(carstate, "vehicleNaviControlledAccessRoad", False) or getattr(carstate, "naviMotorway", False) or
                getattr(carstate, "vehicleNaviCurveRoadAllowed", False))

  @staticmethod
  def _earlier_exit_zones(points, xd, side):
    """Car-relative [start, end] zones of same-side exits that leave before the route exit, or None without stock data.

    Stubs carry the real branch point and side: the route exit is the stub nearest the TBT point and any same-side
    stub more than EARLIER_EXIT_MIN_GAP_M before it is an earlier exit, blocked from its taper start until just past
    its branch. Without stubs fall back to taper order (the taper ending nearest TBT is the route lane)."""
    stubs = [p for p in points if p.source == 1 and p.side in (0, side) and -60.0 < p.distance <= xd + EARLIER_EXIT_ROUTE_WINDOW_M]
    tapers = [p for p in points if p.source == 2 and p.distance + p.length > -60.0]

    def zone(branch):
      near = [t.distance for t in tapers if branch - EARLIER_EXIT_TAPER_SEARCH_M <= t.distance <= branch + 20.0]
      start = max(near) if near else branch - EARLIER_EXIT_TAPER_SEARCH_M
      return start - EARLIER_EXIT_MARGIN_M, branch + EARLIER_EXIT_MARGIN_M

    if stubs:
      route = min(stubs, key=lambda p: abs(p.distance - xd))
      earlier = [p.distance for p in stubs if p is not route and p.distance < route.distance - EARLIER_EXIT_MIN_GAP_M]
      # Route stub not received yet: an exit taper starting past this stub and ending near TBT is the route lane.
      if route.distance < xd - EARLIER_EXIT_ROUTE_WINDOW_M and any(
          t.distance > route.distance + EARLIER_EXIT_MARGIN_M and abs(t.distance + t.length - xd) < 300.0 for t in tapers):
        earlier.append(route.distance)
      return [zone(d) for d in earlier]
    if tapers:
      route = min(tapers, key=lambda t: abs(t.distance + t.length - xd))
      if abs(route.distance + route.length - xd) > 400.0:
        return None
      return [(t.distance - EARLIER_EXIT_MARGIN_M, min(t.distance + t.length + 150.0, route.distance - 10.0)) for t in tapers
              if t is not route and t.distance + t.length < route.distance + route.length - EARLIER_EXIT_MIN_GAP_M]
    return None

  @staticmethod
  def _into_exit_lane(cs, side):
    """Whether the move toward `side` targets the outermost (exit) lane; unknown lane data counts as yes."""
    line = int(getattr(cs, "rightLaneLine" if side == 2 else "leftLaneLine", 0))
    if line in (15, 25):
      return True
    lane, count = int(getattr(cs, "vehicleNaviCurrentLane", 0) or 0), int(getattr(cs, "vehicleNaviLaneCount", 0) or 0)
    if not 1 <= lane <= count < 15:
      return True
    return lane + 1 >= count if side == 2 else lane - 1 <= 1

  def _earlier_exit(self, cs, nav):
    if not getattr(cs, "vehicleNaviExitPoints", None) or nav.atcType not in ("fork right prepare", "fork left prepare", "fork right", "fork left"):
      return False
    if not self._controlled_access_road(cs):
      return False
    side = 2 if "right" in nav.atcType else 1
    zones = self._earlier_exit_zones(list(getattr(cs, "vehicleNaviExitPoints", None) or []), float(nav.xDistToTurn), side)
    if zones is None:
      # No stock stub/taper positions: legacy pointer heuristic.
      blocked = (cs.vehicleNaviJunctionType == 1 and cs.vehicleNaviJunctionSide in (0, side) and
                 0 <= cs.vehicleNaviJunctionDistance <= 250 and nav.xDistToTurn - cs.vehicleNaviJunctionDistance > 100)
    else:
      blocked = any(start <= 0.0 <= end for start, end in zones)
    return blocked and self._into_exit_lane(cs, side)

  def _update_atc_blinker(self, carrotMan, driver_blinker_state, remote=None):
    atc_type = carrotMan.atcType
    atc_blinker_state = BLINKER_NONE

    # 유지 카운트는 DesireHelper에서 관리
    if self.tesla_auto_signals and self._auto_app_direction:
      atc_blinker_state = self._auto_app_direction
    elif self.carrot_lane_change_count > 0:
      atc_blinker_state = self.carrot_blinker_state
    elif not self.tesla_auto_signals and remote in ('laneLeft', 'laneRight'):
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if remote == 'laneLeft' else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif not self.tesla_auto_signals and carrotMan.carrotCmdIndex != self.carrot_cmd_index_last and carrotMan.carrotCmd == "LANECHANGE":
      self.carrot_cmd_index_last = carrotMan.carrotCmdIndex
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif atc_type in ("turn left", "turn right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type == "turn left" else BLINKER_RIGHT
        self.atc_active = 1
        self.blinker_ignore = False
    elif atc_type in ("fork left", "fork right", "atc left", "atc right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type in ("fork left", "atc left") else BLINKER_RIGHT
        self.atc_active = 1
    else:
      self.atc_active = 0

    # 충돌 시 ATC 무효
    self.atc_lamp_conflict = BLINKER_NONE
    if driver_blinker_state != BLINKER_NONE and atc_blinker_state != BLINKER_NONE and driver_blinker_state != atc_blinker_state:
      atc_blinker_state = BLINKER_NONE
      self.atc_active = 2
      if self.carrot_lane_change_count == 0 and not self._auto_app_direction:
        self.atc_lamp_conflict = driver_blinker_state

    atc_desire_enabled = atc_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.tesla_auto_signals and self._auto_app_direction and self.lane_change_state not in (
      LaneChangeState.off, LaneChangeState.preLaneChange
    ):
      # The FSM now owns execution. Keep the side for torque cancellation, not a second request.
      atc_desire_enabled = False

    # blinker_ignore
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      atc_blinker_state = BLINKER_NONE
      atc_desire_enabled = False

    # 타입 변경 1프레임 무시
    if self.atc_type != atc_type and not (self.tesla_auto_signals and self._auto_app_direction):
      atc_desire_enabled = False
    self.atc_type = atc_type

    return atc_blinker_state, atc_desire_enabled

  def _own_kick_turn(self, atc_type, driver_enabled, lamps):
    """carcontroller.kick_pulse lights a navigation turn only when this mask bit is set: taken once as the turn is announced,
    so the lamp never reads back as the driver's blinker (a lane change or a turn desire of its own). It stays until the lamp
    has been dark for 1 s, also through a long red light. A lamp the driver already lit stays the driver's: not owned, no kick."""
    side = {"turn left": BLINKER_LEFT, "turn right": BLINKER_RIGHT}.get(atc_type, BLINKER_NONE)
    if (side != self.kick_turn and side != BLINKER_NONE and self.kick_model and not driver_enabled and
        not lamps & ~self.boundary_indicator.blocked):
      self.boundary_indicator.own(time.monotonic(), side)
    self.kick_turn = side

  def _update_auto_app_request(self, carstate, lateral_active, carrot_man, remote, driver_st, stalk_press):
    new_command = carrot_man.carrotCmdIndex != self.carrot_cmd_index_last and carrot_man.carrotCmd == "LANECHANGE"
    if new_command:
      # Consume even rejected commands: recovery must never execute an old App action.
      self.carrot_cmd_index_last = carrot_man.carrotCmdIndex
    requested = (BLINKER_LEFT if remote == "laneLeft" else BLINKER_RIGHT if remote == "laneRight" else
                 BLINKER_LEFT if new_command and carrot_man.carrotArg == "LEFT" else
                 BLINKER_RIGHT if new_command and carrot_man.carrotArg == "RIGHT" else BLINKER_NONE)
    waiting = self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)
    now = time.clock_gettime(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))
    permitted = (lateral_active and carstate.canValid and not carstate.trailerConnected and
                 not getattr(carstate, "vehicleSensorsInvalid", False) and
                 str(getattr(carstate, "gearShifter", "drive")) == "drive" and
                 carstate.turnSignalDriverValid and not driver_st and not stalk_press and
                 not self._manual_signal_direction and not (carstate.leftBlinker and carstate.rightBlinker) and
                 (not waiting or carstate.vEgo >= LANE_CHANGE_SPEED_MIN) and self.desire_disable_count == 0)
    self._auto_app_wait += DT_MDL if self._auto_app_direction and waiting else 0.0
    expired = waiting and self._auto_app_direction and (
      self._auto_app_wait >= AUTO_APP_WAIT_S or now >= self._auto_app_deadline)
    if not permitted or expired:
      if self._auto_app_direction and not driver_st:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
      self._auto_app_direction = BLINKER_NONE
    if (requested and permitted and not self._auto_app_direction and
        self.lane_change_state == LaneChangeState.off and not self.auto_signal_request_id):
      self._auto_app_direction, self._auto_app_wait = requested, 0.0
      self._auto_app_deadline = now + AUTO_APP_WAIT_S

  # ─────────────────────────────────────────────
  # per-side processing (핵심: 좌/우 모두 매 프레임 계산)
  # ─────────────────────────────────────────────
  def _recognised_yellow(self, side, camera_raw, now_ns, changing=False):
    """HDA1 CCNC cameras send no lane colour (camera_raw // 10 == 0: 'no info', which LaneLineCheck 0 allows). With
    CcncLaneTypeDetection on, a yellow the recogniser confirmed in the last RECOGNISED_YELLOW_HOLD_NS blocks like the
    camera's yellow; a fresh white clears it. A camera colour (HDA2) always wins. Only the colour is used: feeding the
    recogniser's solid/dashed into lane_line_info would fire lane_line_info_edge_detect, a lane-change start trigger.
    While a blinker is on or a change is pending (``changing``) a live hold is kept alive, like the cluster's: the
    recogniser drops heads under 0.9 confidence then, and letting the hold run out would start the waiting change over
    the yellow line (review 11-18). An expired hold is never brought back."""
    _, color = lane_marking.current(self.lane_marking, side, now_ns)
    if color == 'yellow':
      self.recognised_yellow_ns[side] = now_ns
    elif color == 'white':
      self.recognised_yellow_ns[side] = None
    seen = self.recognised_yellow_ns[side]
    if changing and seen is not None and 0 <= now_ns - seen <= RECOGNISED_YELLOW_HOLD_NS:
      seen = self.recognised_yellow_ns[side] = now_ns
    return (self.lane_type_on and camera_raw // 10 == 0 and seen is not None and
            0 <= now_ns - seen <= RECOGNISED_YELLOW_HOLD_NS)

  def _process_sides(self, carstate, modeldata, radarState):
    # geometry (좌/우)
    # left: outer laneLines[0], current laneLines[1], edge[0], cur_prob laneLineProbs[1]
    self.left.update_lane_geometry(
      modeldata.laneLines[0], modeldata.laneLineProbs[0],
      modeldata.laneLines[1],
      modeldata.roadEdges[0],
      cur_prob=modeldata.laneLineProbs[1],
    )
    # right: outer laneLines[3], current laneLines[2], edge[1], cur_prob laneLineProbs[2]
    self.right.update_lane_geometry(
      modeldata.laneLines[3], modeldata.laneLineProbs[3],
      modeldata.laneLines[2],
      modeldata.roadEdges[1],
      cur_prob=modeldata.laneLineProbs[2],
    )

    # lane line info (HUD용 raw는 기존대로 leftLaneLine/rightLaneLine)
    self.left.update_lane_line_info(carstate.leftLaneLine)
    self.right.update_lane_line_info(carstate.rightLaneLine)

    # BSD 설정
    ignore_bsd = (self.laneChangeBsd < 0)

    # obstacles
    v_ego = carstate.vEgo
    left_rear = SideState.rear_release_distance(carstate.leftLongDist, carstate.leftRearLongDist, carstate.leftBlindspotOnnx)
    right_rear = SideState.rear_release_distance(carstate.rightLongDist, carstate.rightRearLongDist, carstate.rightBlindspotOnnx)
    self.left.update_obstacles(v_ego, radarState.leadLeft, carstate.leftBlindspot, ignore_bsd,
                               bsd_hold_sec=2.0, radar_objects=radarState.leadsLeft, rear_dist=left_rear)
    self.right.update_obstacles(v_ego, radarState.leadRight, carstate.rightBlindspot, ignore_bsd,
                                bsd_hold_sec=2.0, radar_objects=radarState.leadsRight, rear_dist=right_rear)

    # compute available (include BSD+object)
    if self.crossing.since >= 0.0:  # crossed: left/right now name other lines, a held yellow belonged to the old one
      self.recognised_yellow_ns = {'left': None, 'right': None}
    now_ns = time.monotonic_ns()
    changing = bool(getattr(carstate, 'leftBlinker', False) or getattr(carstate, 'rightBlinker', False) or
                    self.lane_change_state != LaneChangeState.off)
    left_yellow = self._recognised_yellow('left', self.left.lane_line_info_raw, now_ns, changing)
    right_yellow = self._recognised_yellow('right', self.right.lane_line_info_raw, now_ns, changing)
    if self.laneLineCheck >= 1:
      left_line_ok = self.left.lane_line_info_mod in (0, 5)
      right_line_ok = self.right.lane_line_info_mod in (0, 5)
    else:
      # Hyundai lane color: 0 none, 1 white, 2 yellow, 3 blue. Only yellow blocks a lane change.
      left_line_ok = self.left.lane_line_info_raw // 10 != 2 and not left_yellow
      right_line_ok = self.right.lane_line_info_raw // 10 != 2 and not right_yellow
    self.left.compute_lane_change_available(lane_line_info_lt_20=left_line_ok, ignore_bsd=ignore_bsd)
    self.right.compute_lane_change_available(lane_line_info_lt_20=right_line_ok, ignore_bsd=ignore_bsd)

    self.left.update_triggers()
    self.right.update_triggers()

    # externally readable
    self.lane_change_available_left = self.left.lane_change_available
    self.lane_change_available_right = self.right.lane_change_available

  def _get_selected_side(self, blinker_state: int) -> SideState:
    return self.left if blinker_state == BLINKER_LEFT else self.right

  @staticmethod
  def _is_last_lane(side: SideState) -> bool:
    return side.lane_exist_count.counter <= 0 and not side.lane_change_available_geom

  # ─────────────────────────────────────────────
  # main update
  # ─────────────────────────────────────────────
  def update(self, carstate, modeldata, lateral_active, lane_change_prob, carrotMan, radarState, *,
             carstate_updated=True, indicator_valid=False, indicator_curvature=None, assistant_valid=False, turn_hold_allowed=False, turn_pose=None,
             indicator_yaw_rate=None, atc_valid=False, turn_navigation=None, turn_map_valid=False, indicator_settings=None, post_timing=None):
    self.frame += 1
    self._update_params_periodic(indicator_settings)
    if self.kick_supported and carstate_updated:
      stamp = getattr(carstate, 'kickIndicatorMaskMonoTime', 0) / 1e9
      if self.indicator_journal_time < stamp and carstate.kickIndicatorMask in (1, 2):
        now = time.monotonic()
        if 0 <= now - stamp < .2:
          self.boundary_indicator.own(now, carstate.kickIndicatorMask)
          self.indicator_journal_time = stamp
    # A cached carState cannot renew permission if card stopped publishing after PRE.
    source = lane_input(carstate, time.monotonic()) if self.kick_mode is not None and indicator_valid and carstate_updated else 0
    self.tbt_lane_signal = self.kick_mode == 2 and source == TBT_RIGHT
    self.bluetooth_lane_signal = source if source in (BT_LEFT, BT_RIGHT) else BLINKER_NONE
    if post_timing is not None:
      post_timing.mark("indicator_inputs")
    if self.boundary_indicator_supported:
      indicator_now = time.monotonic()
      # Reset parking maneuver evidence while CANCEL is latched. Keep updating
      # lamp isolation so an OEM one-touch tail cannot become a steering request.
      lamp_busy = getattr(carstate, 'autoBlinkerPaused', False) or self.lane_change_state in (
        LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
      self.boundary_indicator.update(indicator_now, carstate, modeldata,
        enabled=self.boundary_indicator_enabled, valid=indicator_valid,
        # Navigation preparation is not driver intent. Reserve only an executing
        # lane-change maneuver; model desire probabilities also predict manual moves.
        busy=lamp_busy)
      if self.model_indicator.active and self.model_indicator.active.source == 'manual' and not self.boundary_indicator_enabled:
        self.model_indicator.active = None
      feedback = None
      if self.model_indicator.active:
        feedback = self.hold.get(.1, {}) if self.hold is not None else read_json(HOLD_PATH, {})
      self.model_indicator.update(indicator_now, carstate, modeldata,
        valid=indicator_valid, lateral_active=lateral_active,
        desire_enabled=self.model_desire_indicator_enabled, path_enabled=self.model_path_indicator_enabled,
        busy=lamp_busy,
        isolation=self.boundary_indicator, manual_edge=self.boundary_indicator.request_direction, command_curvature=indicator_curvature,
        feedback=feedback,
        manual_turn_enabled=self.manual_turn_indicator_enabled, yaw_rate=indicator_yaw_rate,
        manual_minimum=self.manual_indicator_minimum)

    elif self.boundary_indicator.blocked or not self.boundary_indicator.initialized:
      # Expire a voice-owned lamp mask without enabling PE-only geometry observation.
      self.boundary_indicator.update(time.monotonic(), carstate, modeldata, enabled=False, valid=assistant_valid, busy=False)

    # counts
    self.carrot_lane_change_count = max(0, self.carrot_lane_change_count - 1)
    self.lane_change_delay = max(0.0, self.lane_change_delay - DT_MDL)

    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    trailer_maneuver_blocked = carstate.trailerConnected

    prev_lane_change_state = self.lane_change_state
    lever_decided_turn = False

    self.desireLog = ""
    # per-side compute (좌/우 모두)
    self._process_sides(carstate, modeldata, radarState)
    if trailer_maneuver_blocked:
      self.left.lane_change_available = False
      self.right.lane_change_available = False
      self.lane_change_available_left = False
      self.lane_change_available_right = False
      self.auto_lane_change_enable = False
      self.next_lane_change = False
      self.desireLog = "TRAILER:MANEUVER_BLOCKED"

    # desire state from model
    self._check_desire_state(modeldata, carstate, self.maneuver_type)
    track_turn = (turn_navigation is not None and lateral_active and atc_valid and carstate.canValid and
                  carrotMan.externalRouteActive)
    successor = None
    if track_turn:
      successor = self.turn_sequence.update(time.monotonic(), turn_navigation, carstate.vEgo, carstate.steeringAngleDeg,
                                            indicator_yaw_rate, carstate.steeringPressed or carstate.brakePressed, turn_map_valid)
    elif self.turn_sequence.route is not None:
      self.turn_sequence.reset()

    # blinkers
    driver_input_valid = not self.kick_supported or indicator_valid and carstate.canValid
    driver_st, driver_changed, driver_enabled = self._update_driver_blinker(carstate, valid=driver_input_valid)
    physical_stalk_press = self._update_stalk(carstate, valid=driver_input_valid)
    stalk_press = (physical_stalk_press if self.kick_supported and getattr(carstate, 'turnSignalDriverValid', False)
                   else self.boundary_indicator.filter_lamp(physical_stalk_press))
    lever = getattr(carstate, "blinkerLever", 0)
    if stalk_press != BLINKER_NONE:
      if (stalk_press == self.last_press_side and lever != LEVER_LATCHED and
          (self.frame - self.last_press_frame) * DT_MDL <= DOUBLE_TAP_S + 1e-6):
        self.double_tap_side = stalk_press
      self.last_press_side, self.last_press_frame = stalk_press, self.frame
    forced_turn = self.lever_forced_turn.update(lever, getattr(carstate, "blinkerLamp", 0))
    if self.lever_wait.update(self.laneChangeLeverWait, stalk_press, lever, driver_st, self.lane_change_state,
                              self.laneChangeDelay):
      driver_enabled = driver_changed = False  # one-touch request timed out: ignore the lamp until it goes dark
    remote = self.bluetooth_commands.read(allowed=(lateral_active and carstate.canValid and
      not below_lane_change_speed and not trailer_maneuver_blocked))
    wheel_event = getattr(carstate, "teslaWheelLaneEvent", 0)
    if wheel_event and self.tesla_wheel_supported and abs(wheel_event) > getattr(self, "last_wheel_event", 0):
      self.last_wheel_event = abs(wheel_event)
      age = time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)) - abs(wheel_event)
      if (not remote and lateral_active and carstate.canValid and not below_lane_change_speed and not trailer_maneuver_blocked
          and not driver_enabled and not stalk_press and not lever and 0 <= age < 150_000_000):
        remote = "laneRight" if wheel_event > 0 else "laneLeft"
    # Separate authenticated voice intent; never synthesize physical remote events,
    # steering torque or turn-signal acknowledgement. All normal FSM gates remain.
    assistant_direction = None
    try:
      voice_side = self.assistant_lane.active.get('direction') if self.assistant_lane.active else None
      opposite_torque = carstate.steeringPressed and ((voice_side == 'left' and carstate.steeringTorque < 0) or
                                                     (voice_side == 'right' and carstate.steeringTorque > 0))
      owned_signal = self.assistant_lane.signal_id
      raw_lamps = int(carstate.leftBlinker) | (int(carstate.rightBlinker) << 1)
      expected_lamps = (BLINKER_LEFT if voice_side == 'left' else BLINKER_RIGHT) if owned_signal else BLINKER_NONE
      if owned_signal and raw_lamps and raw_lamps != expected_lamps and not (lever or physical_stalk_press):
        # Unexplained opposite/hazard feedback must not re-enter the FSM as a driver request.
        self.boundary_indicator.own(time.monotonic(), raw_lamps)
        driver_st = BLINKER_NONE
        driver_changed = driver_enabled = False
      signal_driver_busy = not self.tesla_auto_signals and (
        (raw_lamps and raw_lamps != expected_lamps) or
        ((lever or physical_stalk_press) and not self.assistant_lane.own_tap(carstate)))
      assistant_state = {
        'valid': assistant_valid and carstate.canValid and not getattr(carstate, 'vehicleSensorsInvalid', True),
        'lateral_active': lateral_active, 'drive': str(getattr(carstate, 'gearShifter', '')) == 'drive',
        'trailer': trailer_maneuver_blocked, 'speed': v_ego,
        'phase': {LaneChangeState.off: 'off', LaneChangeState.preLaneChange: 'preLaneChange',
                  LaneChangeState.laneChangeStarting: 'laneChangeStarting', LaneChangeState.laneChangeFinishing: 'laneChangeFinishing'
                  }.get(self.lane_change_state, 'unknown'),
        'driver_busy': bool(driver_enabled or stalk_press or opposite_torque),
        'indicator_driver_busy': signal_driver_busy,
        'driver_override': bool(stalk_press or opposite_torque or (owned_signal and signal_driver_busy)),
        'other_request': bool(remote or self.desire_disable_count or self.turn_desire_state or self.turn_direction != TurnDirection.none or
                              carrotMan.atcType not in ('', 'none', 'none prepare', 'straight', 'straight prepare') or
                              (carrotMan.carrotCmd == 'LANECHANGE' and carrotMan.carrotCmdIndex != self.carrot_cmd_index_last)),
      }
      for side_name, side_value in (('left', self.left), ('right', self.right)):
        assistant_state[side_name] = {'available': side_value.lane_change_available and side_value.lane_change_available_geom,
                                     'blindspot': bool((getattr(carstate, side_name + 'Blindspot', True) and not side_value.bsd_rear_receding) or
                                                      side_value.bsd_hold_counter or
                                                      side_value.side_object_detected)}
      assistant_direction, cancel_voice = self.assistant_lane.before(assistant_state)
      if cancel_voice:
        self.carrot_lane_change_count = 0
        self._auto_app_direction = BLINKER_NONE
        if self.lane_change_state == LaneChangeState.preLaneChange:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
      if assistant_direction:
        remote = 'laneLeft' if assistant_direction == 'left' else 'laneRight'
    except (OSError, ValueError, TypeError, KeyError):
      # A failed intent/status channel cannot take down the model loop.
      assistant_direction = None
    if self.tesla_auto_signals:
      self._update_auto_app_request(carstate, lateral_active, carrotMan, remote, driver_st, stalk_press)
    self._own_kick_turn(carrotMan.atcType, driver_enabled, int(carstate.leftBlinker) | (int(carstate.rightBlinker) << 1))
    earlier_exit = self._earlier_exit(carstate, carrotMan)
    atc_st, atc_enabled = self._update_atc_blinker(carrotMan, driver_st, remote)
    # An unconfirmed lamp opposite to ATC cancels ATC but still needs driver torque to change lanes.
    confirmed_driver = bool(lever or physical_stalk_press or
                            (getattr(carstate, "turnSignalDriverValid", False) and
                             getattr(carstate, "turnSignalDriverDirection", 0) == driver_st))
    # A tap can finish before the lamp does. Preserve physical driver
    # ownership for the entire wait, even with matching turn guidance.
    if prev_lane_change_state != LaneChangeState.preLaneChange:
      self.waiting_driver_request = False
    if driver_enabled and (confirmed_driver or self.bluetooth_lane_signal):
      self.waiting_driver_request = True
    if driver_st != self.atc_unverified_lamp:
      self.atc_unverified_lamp = BLINKER_NONE
    if confirmed_driver:
      self.atc_unverified_lamp = BLINKER_NONE
    elif self.atc_lamp_conflict != BLINKER_NONE:
      self.atc_unverified_lamp = self.atc_lamp_conflict

    desire_enabled = driver_enabled or atc_enabled
    blinker_state = driver_st if driver_enabled else atc_st

    # 선택된 side (FSM은 이 side만 참고)
    side = self._get_selected_side(blinker_state) if blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) else None
    atc_lane_change_requested = (
      atc_enabled and not self._auto_app_direction and
      self.atc_type in ("fork left", "fork right", "atc left", "atc right")
    )
    atc_lane_change_manual_only = (
      atc_lane_change_requested and
      not driver_enabled and
      self.atc_type in ("fork left", "atc left")
    )
    atc_lane_change_only = atc_lane_change_requested and not driver_enabled
    # Re-evaluate the complete admission, not just the one-frame dashed edge.
    # A yellow dashed -> white dashed transition otherwise loses that edge, as
    # does a dashed line reached while BSD/geometry still blocks the maneuver.
    # Manual blinkers retain torque confirmation.
    right_atc_lane_change = (atc_lane_change_only and blinker_state == BLINKER_RIGHT and
                             self.atc_type in ("fork right", "atc right"))
    target_left = blinker_state == BLINKER_LEFT
    target_bsd = (getattr(carstate, 'leftBlindspot', True) if target_left else
                  getattr(carstate, 'rightBlindspot', True) or getattr(carstate, 'tbtRightRearBlocked', True))
    line_stamp = getattr(carstate, 'laneLineInfoMonoTime', 0) * 1e-9
    atc_now = time.monotonic()
    atc_inputs_clear = (
      right_atc_lane_change and
      self.lane_change_state == LaneChangeState.preLaneChange and self.laneChangeNeedTorque == 0 and
      (not self.next_lane_change or self.atc_repeat_crossed) and
      atc_valid and lateral_active and carstate.canValid and not trailer_maneuver_blocked and
      math.isfinite(v_ego) and not below_lane_change_speed and not carstate.steeringPressed and not self.desire_disable_count and
      not getattr(carstate, 'cruiseCancelState', False) and str(getattr(carstate, 'gearShifter', '')) == 'drive' and
      not getattr(carstate, 'steerFaultTemporary', True) and not getattr(carstate, 'steerFaultPermanent', True) and
      line_stamp > 0 and 0 <= atc_now - line_stamp < .35 and
      side.lane_change_available and side.bsd_hold_counter == 0 and not side.side_object_detected and
      not target_bsd and getattr(carstate, 'tbtRearInputsAvailable', False) and target_front_clear(radarState, left=target_left)
    )
    # Only known white/blue dashed and inner-dashed lines qualify for continuous retry.
    atc_dashed_clear = atc_inputs_clear and side.lane_line_info_raw in (10, 15, 30, 35)
    if not 0 <= atc_now - self.atc_dashed_time <= .15:
      self.atc_dashed_count = 0
    self.atc_dashed_time = atc_now
    self.atc_dashed_count = self.atc_dashed_count + 1 if atc_dashed_clear else 0
    atc_dashed_ready = self.atc_dashed_count > round(ATC_DASHED_CONFIRM_S / DT_MDL)
    # Do not treat a blocked->available retry as permission to cross solid/unknown lines.
    # Geometry-based ATC at the last lane still works when the lane/road edge opens up.
    atc_lane_change_retry_line_blocked = (
      atc_lane_change_only and
      side is not None and
      side.lane_line_info_mod not in (0, 5)
    )

    # auto lane change trigger (기존 로직 유지하되 side 기반)
    auto_lane_change_trigger = False
    if desire_enabled and side is not None and not trailer_maneuver_blocked:
      # carrot_lane_change_count>0이면 강제 허용
      if self.carrot_lane_change_count > 0 or (self.tesla_auto_signals and self._auto_app_direction):
        auto_lane_change_trigger = side.lane_change_available
      else:
        # 기존 조건: edge_available + (trigger or appeared) + not side_object_detected
        auto_lane_change_trigger = (
          self.auto_lane_change_enable and
          (not atc_lane_change_manual_only) and
          side.edge_available and
          (side.lane_available_trigger or side.lane_appeared) and
          (not side.side_object_detected) and
          (side.bsd_hold_counter == 0)
        )
      self.desireLog = (
        f"{side.name}:ALC={self.auto_lane_change_enable}, "
        #f"L={side.lane_available},E={side.edge_available}, "
        #f"T={side.lane_available_trigger},A={side.lane_appeared}, "
        #f"OBJ={side.side_object_detected},BSD={side.bsd_hold_counter>0}"
      )
    else:
      self.auto_lane_change_enable = False
      self.next_lane_change = False

    # The fork cue may already say "canceled" when modeld samples the
    # driver's countersteer. The live blinker side is then gone. Use the
    # executing ATC maneuver's direction, never a new lamp, for this veto.
    cancel_atc_change = False
    if self.atc_lane_change and prev_lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      left = self.lane_change_direction == LaneChangeDirection.left
      right = self.lane_change_direction == LaneChangeDirection.right
      cancel_atc_change = (
        (left and self.atc_type == "fork left canceled") or (right and self.atc_type == "fork right canceled") or
        (carstate.steeringPressed and ((left and carstate.steeringTorque < 0) or (right and carstate.steeringTorque > 0)))
      )
    if cancel_atc_change:
      self.atc_active = 2
      self.blinker_ignore = True
      self.atc_dashed_count = 0
      self.atc_repeat_crossed = self.next_lane_change = False
      self.lane_change_ll_prob = 1.0

    # ───────────────────────── FSM ─────────────────────────
    if cancel_atc_change or not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or trailer_maneuver_blocked:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    elif self.desire_disable_count > 0:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    else:
      # classify maneuver type using selected side
      if desire_enabled and side is not None:
        new_type = classify_maneuver_type(
          blinker_state=blinker_state,
          carstate=carstate,
          side=side,
          turn_desire_state=self.turn_desire_state,
          atc_type=self.atc_type,
          old_type=self.maneuver_type,
          atc_dist=float(getattr(carrotMan, "xDistToTurn", 999.0)),
        )
      else:
        new_type = "none"
      if self.tesla_auto_signals and self._auto_app_direction:
        new_type = "lane_change"
      if self.assistant_lane.active and not self.assistant_lane.active['began'] and new_type != 'lane_change':
        try:
          self.assistant_lane.publish('rejected', 'not_a_lane_change')
        except OSError:
          pass
        self.carrot_lane_change_count = 0
        self._auto_app_direction = BLINKER_NONE
        desire_enabled = False
        new_type = 'none'

      # BlinkerLatchedTurn: the driver's lever replaces the speed/lane-line guess (see lever_maneuver).
      lever_type, lever_undecided = (None, False)
      if driver_enabled and side is not None:
        lever_type, lever_undecided = lever_maneuver(lever, v_ego, self.blinkerLatchedTurn, forced_turn)
      if lever_type is not None:
        new_type = lever_type
      lever_decided_turn = lever_type == "turn"

      if trailer_maneuver_blocked and new_type in ("lane_change", "turn"):
        new_type = "none"

      # At an explicit turn, an opening can pass the 2.5 m lane gate
      # before it passes the turn classifier's 4 m gate. Keep waiting for
      # that classifier instead of latching a new automatic lane change.
      # Never interrupt a crossing, promote a fork, or reinterpret a lever.
      turn_distance = getattr(carrotMan, "xDistToTurn", 999.)
      neutral_lamp = (self.kick_supported and indicator_valid and getattr(carstate, "turnSignalDriverValid", False)
                      and not carstate.turnSignalDriverDirection and not confirmed_driver)
      pending_turn = (
        atc_enabled and not self.waiting_driver_request and (not driver_enabled or neutral_lamp) and
        not remote and not assistant_direction and
        not self.carrot_lane_change_count and not self._auto_app_direction and
        side is not None and self.lane_change_state == LaneChangeState.preLaneChange and
        self.atc_type == ("turn left" if target_left else "turn right") and 0. <= turn_distance <= 40.
      )
      if pending_turn and new_type == "turn":
        clear = (atc_valid and carstate.canValid and not earlier_exit and not target_bsd and
                 not getattr(carstate, "leftBlindspotOem" if target_left else "rightBlindspotOem", False) and
                 not side.side_object_detected and not side.bsd_hold_counter and
                 not (carstate.steeringPressed and ((carstate.steeringTorque < 0) if target_left else (carstate.steeringTorque > 0))) and
                 target_front_clear(radarState, left=target_left))
        if not clear:
          new_type = "lane_change"

      # switching rules
      if self.maneuver_type == "lane_change" and new_type == "turn" and self.lane_change_state not in (
        LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting
      ):
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.maneuver_type = new_type

      # ─ TURN mode ─
      if desire_enabled and self.maneuver_type == "turn" and self.enable_turn_desires:
        self.lane_change_state = LaneChangeState.off
        confirmed = (successor and atc_enabled and atc_st == blinker_state and
                     blinker_state == (BLINKER_LEFT if successor == 'left' else BLINKER_RIGHT) and
                     carrotMan.atcType == 'turn ' + successor)
        if self.turn_disable_count > 0 and not confirmed:
          self.turn_direction = TurnDirection.none
          self.lane_change_direction = LaneChangeDirection.none
        else:
          self.turn_direction = TurnDirection.turnLeft if blinker_state == BLINKER_LEFT else TurnDirection.turnRight
          self.lane_change_direction = self.turn_direction

      # ─ Lane change FSM ─
      else:
        self.turn_direction = TurnDirection.none

        if self.lane_change_state == LaneChangeState.off:
          # A lever press while the lamp is still flashing has no lamp edge but is still a fresh request.
          driver_desire_started = driver_enabled and (driver_changed or stalk_press == blinker_state)
          if desire_enabled and (not self.prev_desire_enabled or driver_desire_started) and \
             not below_lane_change_speed and side is not None:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_ll_prob = 1.0
            self.lane_change_delay = self.laneChangeDelay

            # 맨 끝 차선이 아니면, ATC 자동 차선변경 비활성
            # (원본 유지: 차선 존재하거나 geom 가능하면 auto off, 아니면 on)
            self.auto_lane_change_enable = self._is_last_lane(side)
            self.next_lane_change = False

        elif self.lane_change_state == LaneChangeState.preLaneChange:
          if side is None:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          else:
            self.lane_change_direction = LaneChangeDirection.left if blinker_state == BLINKER_LEFT else LaneChangeDirection.right
            # An explicit lever press asks for this change: no steering-torque confirmation needed.
            if self.next_lane_change and driver_enabled and stalk_press == blinker_state:
              self.next_lane_change = False

            # torque direction cond
            torque_cond = (carstate.steeringTorque > 0) if blinker_state == BLINKER_LEFT else (carstate.steeringTorque < 0)
            torque_applied = carstate.steeringPressed and torque_cond

            # BSD config
            ignore_bsd = (self.laneChangeBsd < 0)
            block_lanechange_bsd = (self.laneChangeBsd == 1)
            bsd_active = (side.bsd_hold_counter > 0) and (not ignore_bsd)
            side_clear_without_line = (side.lane_available or side.edge_available) and \
                                      (not side.side_object_detected) and (not bsd_active)
            atc_driver_confirm = atc_lane_change_requested and driver_enabled
            # A new lane can trigger ATC, but must pass the current LaneLineCheck policy.
            atc_geometry_release = atc_lane_change_only and auto_lane_change_trigger and side.lane_change_available_geom
            atc_line_release = (atc_driver_confirm or atc_geometry_release) and side_clear_without_line
            # In a tunnel (lane changes banned) or just after a roundabout sign nothing starts without the driver's own
            # steering torque
            in_tunnel = bool(getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False))
            if in_tunnel:
              atc_line_release = False
            # A fresh opening can also admit a repeat after a confirmed crossing. Keep
            # dashed confirmation separate and never count a remote command as an opening.
            atc_repeat_ready = atc_dashed_ready or (
              atc_geometry_release and atc_inputs_clear and self.carrot_lane_change_count == 0 and
              side.lane_line_info_mod not in (0, 5)
            )

            # Arm automatic ATC only after this side has actually become the last lane.
            # Keep it latched so a newly appearing lane can start the maneuver later.
            if atc_lane_change_only and self._is_last_lane(side):
              self.auto_lane_change_enable = True

            if not desire_enabled or below_lane_change_speed:
              self.lane_change_state = LaneChangeState.off
              self.lane_change_direction = LaneChangeDirection.none
            else:
              # 차선변경 시작 조건:
              # - side.lane_change_available는 BSD+object 포함(요구사항)
              # - 하지만 BSD 중에도 torque override 허용해야 하므로, BSD 분기를 별도로 둠(원본 동작 유지)
              # LaneLineCheck=2: 실선에서도 토크 override 허용
              solid_line_blocked = (self.laneLineCheck >= 2) and (not side.lane_change_available_geom) and \
                                   (side.lane_available or side.edge_available)
              block_released = side.lane_change_available_released
              # A BSD/radar release must not start pure ATC unless ATC was armed at a last lane.
              # Driver blinkers retain the existing retry behavior.
              block_released_auto = block_released and (driver_enabled or self.auto_lane_change_enable) and \
                                    not atc_lane_change_retry_line_blocked
              start_gate = (side.lane_change_available_geom and self.lane_change_delay == 0) or \
                           side.lane_line_info_edge_detect or solid_line_blocked or block_released_auto or atc_line_release
              # Only automatic Tesla requests wait for their own echoed, physically confirmed lamp session.
              signal_ready = (not self.tesla_auto_signals or driver_enabled or
                              (self.auto_signal_request_id != 0 and
                               getattr(carstate, "autoTurnSignalReadyRequestId", 0) == self.auto_signal_request_id))
              can_start = False
              if start_gate and not lever_undecided and signal_ready:
                if solid_line_blocked:
                  if atc_line_release or (torque_applied and not (bsd_active and block_lanechange_bsd)):
                    can_start = True
                elif bsd_active:
                  if torque_applied and (not block_lanechange_bsd):
                    can_start = True
                elif self.laneChangeNeedTorque > 0 or (self.next_lane_change and not atc_repeat_ready) or in_tunnel:
                  if torque_applied:
                    can_start = True
                elif driver_enabled and self.atc_unverified_lamp == blinker_state:
                  can_start = torque_applied and (side.lane_change_available or atc_line_release)
                elif driver_enabled:
                  # driver blinker면 바로 시작(원본 유지)
                  # 단, object/bzd 막힘은 side.lane_change_available에서 걸림
                  if side.lane_change_available or atc_line_release:
                    can_start = True
                else:
                  if torque_applied or ((not atc_lane_change_manual_only) and (
                    auto_lane_change_trigger or side.lane_line_info_edge_detect or block_released_auto or atc_dashed_ready
                  )):
                    # 여기서는 시작 직전 안전성 체크
                    if side.lane_change_available or atc_line_release:
                      can_start = True
              if pending_turn and not torque_applied:
                can_start = False
              if can_start and atc_lane_change_only and not torque_applied:
                oem_bsd = getattr(carstate, "leftBlindspotOem" if target_left else "rightBlindspotOem", False)
                can_start = not earlier_exit and not oem_bsd
                # Raw 0 also occurs on cars without OEM lane-type input. Retain their geometry path.
                if right_atc_lane_change and side.lane_line_info_raw != 0:
                  can_start = can_start and (atc_dashed_ready if side.lane_line_info_mod in (0, 5) else atc_inputs_clear)
              if can_start and assistant_direction and not self.tesla_auto_signals and self.assistant_lane.signal_route != 'ordinary':
                # Reserve our lamp before publishing its intent. A delayed blink must never become driver input.
                self.boundary_indicator.own(time.monotonic(), blinker_state)
                can_start = self.assistant_lane.request_signal(assistant_direction, carstate)
              elif self.assistant_lane.signal_id:
                # Once armed, losing admission cancels the attempt rather than rearming a delayed maneuver.
                can_start = False
                self.assistant_lane.publish('rejected', 'lane_conditions_changed')
                self.carrot_lane_change_count = 0
                self.lane_change_state = LaneChangeState.off
                self.lane_change_direction = LaneChangeDirection.none
              if can_start and (not assistant_direction or self.assistant_lane.start_allowed()):
                if self.kick_model and not driver_enabled and not (carstate.leftBlinker or carstate.rightBlinker):
                  # carcontroller.kick_pulse lights this side on the Starting edge only when this mask bit rides in the
                  # same modelV2: the kicked lamp must never read back as the driver's blinker (re-entry, 2nd change)
                  self.boundary_indicator.own(time.monotonic(), blinker_state)
                self.lane_change_state = LaneChangeState.laneChangeStarting

        elif self.lane_change_state == LaneChangeState.laneChangeStarting:
          # A press before the car centre crossed the line re-lights this change's lamp and is ignored (never a second
          # lane at once); one after it asks for the next change. The model keeps the lane-change probability up
          # ~1.5 s past the crossing, so waiting for laneChangeFinishing missed them (2026-10-05 drive: 4/4 next-lane
          # presses came 0.1-1.1 s after the crossing, all still in laneChangeStarting).
          since_crossing = self.crossing.update(modeldata, self.lane_change_direction == LaneChangeDirection.left)
          if stalk_press != BLINKER_NONE and since_crossing >= 0.0:
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
          if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
            self.lane_change_state = LaneChangeState.laneChangeFinishing
            self.finishing_timer = 0.0

        elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
          self.finishing_timer += DT_MDL
          crossed = self.crossing.since >= 0.0  # the crossing was seen during laneChangeStarting
          if stalk_press != BLINKER_NONE and (crossed or self.finishing_timer >= STALK_QUEUE_GUARD_S):
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
          if self.lane_change_ll_prob > 0.99:
            self.lane_change_direction = LaneChangeDirection.none
            if desire_enabled:
              self.lane_change_state = LaneChangeState.preLaneChange
              # Holding the blinker through the change still needs torque for the next one; a lever press
              # made during finishing (same side as the lamp) is an explicit request and does not.
              self.next_lane_change = not (driver_enabled and self.queued_lane_change == blinker_state)
              self.atc_repeat_crossed = crossed
              if right_atc_lane_change:
                # Re-arm only at the new last lane. The previous opening may still be visible.
                self.auto_lane_change_enable = False
              self.queued_wait = 0.0
            else:
              self.lane_change_state = LaneChangeState.off

    # timer
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    # commit last per-side
    self.left.commit_last()
    self.right.commit_last()

    self.prev_desire_enabled = desire_enabled

    # 반대 방향 토크로 cancel (기존 유지)
    steering_pressed_cancel = carstate.steeringPressed and (
      (carstate.steeringTorque < 0 and blinker_state == BLINKER_LEFT) or
      (carstate.steeringTorque > 0 and blinker_state == BLINKER_RIGHT)
    )
    if steering_pressed_cancel and self.lane_change_state != LaneChangeState.off:
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_state = LaneChangeState.off
      self.blinker_ignore = True

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.crossing = LaneCrossing()
    # A queued request lives until the next change starts; waiting in preLaneChange (blocked) it gets the same
    # 5 flashes as a one-touch press, and it ends if the lamp side changes or everything goes off.
    if self.lane_change_state == LaneChangeState.preLaneChange and self.queued_lane_change != BLINKER_NONE:
      self.queued_wait += DT_MDL
    if self.lane_change_state == LaneChangeState.off or        (self.lane_change_state == LaneChangeState.laneChangeStarting and
        prev_lane_change_state == LaneChangeState.preLaneChange) or        (self.lane_change_state == LaneChangeState.preLaneChange and
        (self.queued_wait >= LEVER_REQUEST_WAIT_S or self.queued_lane_change != blinker_state)):
      self.queued_lane_change = BLINKER_NONE
    # A double one-touch becomes the queued next change once this change is under way (queued before the start
    # would be cleared by the start itself); the queue then keeps the lamp lit and skips the torque check.
    if self.double_tap_side != BLINKER_NONE:
      changing = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
      since_press = (self.frame - self.last_press_frame) * DT_MDL
      # the lamp (and so the FSM) can trail the presses by a few frames; the other side or no change at all ends it
      if (self.lane_change_state == LaneChangeState.off and since_press > 1.0) or \
         blinker_state not in (BLINKER_NONE, self.double_tap_side):
        self.double_tap_side = BLINKER_NONE
      elif changing and prev_lane_change_state != LaneChangeState.preLaneChange:
        self.queued_lane_change, self.double_tap_side = self.double_tap_side, BLINKER_NONE
        self.queued_from_double = True
    self.queued_from_double = self.queued_from_double and self.queued_lane_change != BLINKER_NONE
    self.lane_change_double = self.double_tap_side != BLINKER_NONE or self.queued_from_double

    hold = self.lever_wait.update_hold(self.lane_change_state, blinker_state)
    if self.queued_lane_change != BLINKER_NONE:
      # The lamp of a press made during a change may stop before that change ends (2026-10-05: ~2.5 s after the
      # press), which would drop the request just as it becomes due: keep it lit until the queued change starts.
      hold = self.queued_lane_change
    self.blinker_hold_direction = {BLINKER_LEFT: LaneChangeDirection.left,
                                   BLINKER_RIGHT: LaneChangeDirection.right}.get(hold, LaneChangeDirection.none)

    # final desire
    if self.turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.turn_direction]
      self.lane_change_direction = self.turn_direction
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]
    self.lever_turn = lever_decided_turn and self.turn_direction != TurnDirection.none
    if self.tesla_auto_signals:
      self._update_auto_signal(carstate, carrotMan, lateral_active, atc_enabled, atc_st, driver_st, prev_lane_change_state,
                               turn_hold_allowed, turn_pose)
    if self.tesla_auto_signals and (self.lane_change_state == LaneChangeState.off or self._auto_lane_completed):
      self._auto_app_direction = BLINKER_NONE

    try:
      phase = {LaneChangeState.off: 'off', LaneChangeState.preLaneChange: 'preLaneChange',
               LaneChangeState.laneChangeStarting: 'laneChangeStarting', LaneChangeState.laneChangeFinishing: 'laneChangeFinishing'
               }.get(self.lane_change_state, 'unknown')
      direction = {LaneChangeDirection.left: 'left', LaneChangeDirection.right: 'right'}.get(self.lane_change_direction, 'none')
      self.assistant_lane.after(phase, direction, crossed=self.crossing.since >= 0)
    except (OSError, ValueError, TypeError, KeyError):
      pass  # Missing feedback is not completion; the caller must report unknown.

    # keep pulse
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

    # Origin is latched before injected lamps can look like driver input.
    # preLaneChange is deliberately excluded: indicate only actual lane changes.
    turning = self.desire in (log.Desire.turnLeft, log.Desire.turnRight)
    changing = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    # Record the initiator once. A matching route or releasing the driver's
    # lever during a manual change must not turn it into an ATC announcement.
    if not changing:
      self.atc_lane_change = False
    elif prev_lane_change_state not in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      self.atc_lane_change = bool(
        not assistant_direction and not self._auto_app_direction and self.carrot_lane_change_count == 0 and
        ((atc_enabled and not driver_enabled and atc_lane_change_only) or
         (self.tbt_lane_input and driver_enabled and not physical_stalk_press))
      )
    continuing = changing if self.auto_turn_signal_lane_change else turning
    if not continuing or self.lane_change_direction != self.auto_turn_signal:
      self.auto_turn_signal = LaneChangeDirection.none
    if self.auto_turn_signal == LaneChangeDirection.none and atc_enabled and not driver_enabled and self.atc_active == 1:
      if turning and self.atc_type in ("turn left", "turn right"):
        self.auto_turn_signal = self.lane_change_direction
        self.auto_turn_signal_lane_change = False
      elif self.lane_change_state == LaneChangeState.laneChangeStarting and atc_lane_change_only:
        self.auto_turn_signal = self.lane_change_direction
        self.auto_turn_signal_lane_change = True
    return self.desire

  def _update_auto_signal(self, carstate, carrot_man, lateral_active, atc_enabled, atc_st, driver_st, previous,
                          turn_hold_allowed, turn_pose):
    direction = LaneChangeDirection.none
    if self.atc_type != self._auto_atc_type:
      self._auto_lane_completed = False
    self._auto_atc_type = self.atc_type
    if previous == LaneChangeState.laneChangeFinishing and self.lane_change_state != previous:
      self._auto_lane_completed = True
    if self.lane_change_state == LaneChangeState.laneChangeStarting and previous != self.lane_change_state:
      self._auto_lane_completed = False
    if ((self.carrot_lane_change_count > 0 or self._auto_app_direction) and previous == LaneChangeState.off and
        self.lane_change_state == LaneChangeState.preLaneChange):
      self._auto_lane_completed = False
    common = (self.tesla_auto_signals and not getattr(carstate, "cruiseCancelState", False) and carstate.canValid and not carstate.trailerConnected and
                 not getattr(carstate, "vehicleSensorsInvalid", False) and
                 str(getattr(carstate, "gearShifter", "drive")) == "drive" and carstate.turnSignalDriverValid and
                 not driver_st and not self._manual_signal_direction and
                 not (carstate.leftBlinker and carstate.rightBlinker) and self.desire_disable_count == 0)
    stopped_hold = (self.auto_turn_journey.direction and turn_hold_allowed and getattr(carstate, "standstill", False) and
                    math.isfinite(carstate.vEgo) and abs(carstate.vEgo) < .1 and self.auto_signal_request_id and
                    getattr(carstate, "autoTurnSignalReadyRequestId", 0) == self.auto_signal_request_id)
    turn_desire = (1 if self.desire == log.Desire.turnLeft else 2 if self.desire == log.Desire.turnRight else 0) if atc_enabled else 0
    direction = self.auto_turn_journey.update(time.monotonic(), carstate, turn_pose, self.atc_type,
      getattr(carrot_man, "xDistToTurn", None), turn_desire, common and (lateral_active or stopped_hold), lateral_active)
    permitted = common and lateral_active
    if not permitted or self.lane_change_state == LaneChangeState.off or self._auto_lane_completed:
      if not permitted and self._auto_lane_direction != LaneChangeDirection.none:
        self._auto_lane_completed = True
      self._auto_lane_direction = LaneChangeDirection.none
    elif (atc_enabled and self._auto_lane_direction == LaneChangeDirection.none and
          (self.lane_change_state == LaneChangeState.preLaneChange or previous == LaneChangeState.preLaneChange)):
      # The existing FSM owns the maneuver, including a bounded App preparation wait.
      self._auto_lane_direction = LaneChangeDirection.left if atc_st == BLINKER_LEFT else LaneChangeDirection.right
    if permitted and not direction and not self.auto_turn_journey.consumed:
      if self._auto_lane_direction != LaneChangeDirection.none:
        direction = self._auto_lane_direction
      elif (not self._auto_lane_completed and self.atc_active != 2 and not self.blinker_ignore and
            self.atc_type in ("atc left", "atc right") and getattr(carrot_man, "xTurnInfo", 0) in (1, 2) and
            0 < getattr(carrot_man, "xDistToTurn", 0) <= min(250, max(40, carstate.vEgo * 8 + 20))):
        direction = LaneChangeDirection.left if carrot_man.xTurnInfo == 1 else LaneChangeDirection.right
    if direction != LaneChangeDirection.none and direction != self.auto_signal_direction:
      self._auto_signal_counter += 1
    self.auto_signal_direction = direction
    self.auto_signal_request_id = self._auto_signal_counter if direction != LaneChangeDirection.none else 0
