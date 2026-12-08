import time
from types import SimpleNamespace
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


def make_car_state(left_blinker=False):
  return SimpleNamespace(
    canValid=True,
    leftBlinker=left_blinker,
    rightBlinker=False,
    vEgo=20.0,
    aEgo=0.0,
    trailerConnected=False,
    steeringTorque=0.0,
    steeringPressed=False,
  )


class TestDesireHelperDriverIntent:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0

    side = self.helper.left
    side.lane_available = True
    side.edge_available = False
    side.dist_to_edge_far = 2.0
    side.lane_change_available_geom = True
    side.lane_change_available = True
    side.side_object_detected = False
    side.bsd_hold_counter = 0
    side.lane_line_info_mod = 0
    side.lane_line_info_edge_detect = False
    side.lane_change_available_released = False
    side.lane_available_trigger = False
    side.lane_appeared = False
    side.lane_exist_count.counter = 10

    self.carrot_man = SimpleNamespace(
      atcType="fork left",
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
    )

  def update(self, left_blinker=False, lateral_active=True):
    self.helper.update(
      make_car_state(left_blinker),
      SimpleNamespace(),
      lateral_active,
      0.1,
      self.carrot_man,
      SimpleNamespace(),
    )

  def test_driver_blinker_rearms_lane_change_while_atc_desire_is_already_active(self):
    # The first ATC frame is intentionally ignored when its type changes.
    self.update()

    # ATC keeps the combined desire high while lateral control leaves the FSM off.
    self.update(lateral_active=False)
    assert self.helper.prev_desire_enabled
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # A new physical blinker request must be treated as fresh driver intent even
    # though the combined ATC/driver desire has no rising edge.
    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_atc_desire_alone_does_not_rearm_lane_change(self):
    self.update()
    self.update(lateral_active=False)

    self.update()

    assert self.helper.lane_change_state == log.LaneChangeState.off

  @pytest.mark.parametrize('block', ['inactive', 'can', 'speed', 'trailer'])
  def test_bluetooth_lane_request_rejected_by_existing_gates(self, block):
    state = make_car_state()
    state.canValid = block != 'can'
    state.vEgo = 0 if block == 'speed' else 20
    state.trailerConnected = block == 'trailer'
    self.carrot_man.atcType = ''
    seen = []
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: seen.append(allowed))
    self.helper.update(state, SimpleNamespace(), block != 'inactive', .1, self.carrot_man, SimpleNamespace())
    assert seen == [False]
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_bluetooth_lane_request_does_not_skip_blindspot(self):
    self.carrot_man.atcType = ''
    self.helper.laneChangeBsd = 1
    self.helper.left.bsd_hold_counter = 10
    self.helper.left.lane_change_available = False
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'laneLeft' if allowed else None)
    self.update()
    self.update()
    assert self.helper.lane_change_state != log.LaneChangeState.laneChangeStarting
class TestAtcPreLaneMove:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeDelay = 0.0
    self.helper.atcPreLaneChange = True
    for side in (self.helper.left, self.helper.right):
      side.lane_available = True
      side.edge_available = False
      side.dist_to_edge_far = 2.0
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.lane_line_info_raw = 15
      side.lane_line_info_mod = 5
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False
      side.lane_available_trigger = False   # no newly appearing exit lane: an existing lane to move into
      side.lane_appeared = False
      side.lane_exist_count.counter = 10    # a lane exists on that side -> not the last lane

  def step(self, car, carrot_man):
    car.gearShifter = "drive"
    car.steerFaultTemporary = car.steerFaultPermanent = False
    car.leftBlindspot = car.rightBlindspot = car.tbtRightRearBlocked = False
    car.tbtRearInputsAvailable = True
    car.laneLineInfoMonoTime = int((time.monotonic() - 0.01) * 1e9)
    radar = SimpleNamespace(radarErrors=SimpleNamespace(canError=False, radarFault=False,
                            wrongConfig=False, radarUnavailableTemporary=False),
                            leadsLeft=[], leadsRight=[], leadLeft=SimpleNamespace(status=False),
                            leadRight=SimpleNamespace(status=False))
    self.helper.update(car, SimpleNamespace(), True, 0.1, carrot_man, radar, atc_valid=True)

  def run(self, atc_type, dist, *, highway=True, frames=10, stock_atc=False):
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = highway
    carrot_man = SimpleNamespace(atcType=atc_type, xDistToTurn=dist, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    carrot_man.vehicleNaviAtcActive = stock_atc
    for _ in range(frames):
      self.step(car, carrot_man)
    return self.helper.lane_change_state, self.helper.lane_change_direction

  @pytest.mark.parametrize('atc_type,direction', [
    ('fork right prepare', log.LaneChangeDirection.right),   # 1.5 km before the exit, still in a middle lane
    ('fork left prepare', log.LaneChangeDirection.left),     # left forks move automatically too
    ('fork right', log.LaneChangeDirection.right),
    ('fork left', log.LaneChangeDirection.left),
  ])
  def test_moves_toward_fork_within_2km_on_freeway(self, atc_type, direction):
    state, lc_dir = self.run(atc_type, 1500)
    assert state == log.LaneChangeState.laneChangeStarting and lc_dir == direction

  @pytest.mark.parametrize('stock,separate,shared,stock_pre_move,expected', [
    (False, True, True, False, True),
    (False, True, False, True, False),
    (True, False, True, False, True),
    (True, False, False, True, False),
    (True, True, True, False, False),
    (True, True, False, True, True),
  ])
  def test_pre_lane_move_uses_settings_for_active_navigation(self, stock, separate, shared, stock_pre_move, expected):
    self.helper.atcPreLaneChange = shared
    self.helper.vehicleNaviAtcSeparateSettings = separate
    self.helper.vehicleNaviAtcPreLaneChange = stock_pre_move
    state, _ = self.run('fork left prepare', 1500, stock_atc=stock)
    assert (state == log.LaneChangeState.laneChangeStarting) == expected

  @pytest.mark.parametrize('kwargs', [
    {'atc_type': 'fork right prepare', 'dist': 2500},                    # beyond 2 km
    {'atc_type': 'fork right prepare', 'dist': 1500, 'highway': False},  # city road
  ])
  def test_no_pre_lane_move_outside_window(self, kwargs):
    state, _ = self.run(**kwargs)
    assert state == log.LaneChangeState.off

  def test_stops_in_last_lane_and_respects_blindspot(self):
    self.helper.right.lane_exist_count.counter = 0
    self.helper.right.lane_change_available_geom = False
    self.helper.right.lane_change_available = False
    assert self.run('fork right prepare', 1500)[0] == log.LaneChangeState.off   # already in the last lane
    self.setup_method()
    self.helper.right.bsd_hold_counter = 10
    self.helper.right.lane_change_available = False
    assert self.run('fork right prepare', 1500)[0] != log.LaneChangeState.laneChangeStarting

  def test_disabled_setting_keeps_previous_behavior(self):
    self.helper.atcPreLaneChange = False
    assert self.run('fork right prepare', 1500)[0] == log.LaneChangeState.off
    assert self.run('fork left', 150)[0] != log.LaneChangeState.laneChangeStarting   # left stays manual-only


  def test_city_left_atc_lane_change_is_automatic(self):
    # Left-turn pocket appearing on a city road: same automatic gate as a right one, no driver blinker needed.
    self.helper.left.lane_exist_count.counter = 0
    self.helper.left.lane_change_available_geom = False
    self.helper.left.lane_appeared = True
    self.helper.left.edge_available = True
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = False
    carrot_man = SimpleNamespace(atcType="atc left", xDistToTurn=120, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(2):
      self.step(car, carrot_man)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    self.helper.left.lane_change_available_geom = True
    self.helper.left.lane_change_available = True
    for _ in range(8):
      self.step(car, carrot_man)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left
