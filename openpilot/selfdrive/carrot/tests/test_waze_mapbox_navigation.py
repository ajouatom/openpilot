from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.carrot_man import CarrotMan
from openpilot.selfdrive.navigation.source import RouteSource


@pytest.fixture
def navigation(monkeypatch):
  values = {'IsMetric': 1, 'AutoTurnControl': 2, 'AutoTurnControlSpeedTurn': 30,
                'AutoTurnControlTurnEnd': 5, 'AutoNaviSpeedDecelRate': 150,
                'AutoNaviSpeedCtrlMode': 2, 'AutoNaviSpeedCtrlEnd': 6,
                'AutoNaviSpeedSafetyFactor': 100, 'AutoRoadSpeedLimitOffset': -1}

  class Params:
    def __init__(self, *_):
      pass

    def get(self, key):
      return str(values.get(key, 0))

    def get_int(self, key):
      return int(self.get(key))

    def get_float(self, key):
      return float(self.get(key))

    def get_bool(self, key):
      return bool(self.get_int(key))

  monkeypatch.setattr(carrot_serv, 'Params', Params)
  serv = carrot_serv.CarrotServ()
  monkeypatch.setattr(serv, '_update_gps', lambda *_: 0.)

  class SM(dict):
    def __init__(self):
      super().__init__(carState=car.CarState.new_message(vEgo=20.),
                       selfdriveState=NS(distanceTraveled=0.),
                       navInstruction=log.NavInstruction.new_message(
                         distanceRemaining=5000, timeRemaining=300, speedLimit=80 / 3.6,
                         maneuverDistance=250, maneuverPrimaryText='Mapbox right',
                         maneuverType='turn', maneuverModifier='right',
                         allManeuvers=[{'type': 'turn', 'modifier': 'right', 'distance': 250}]))
      self.alive = {'carState': True, 'selfdriveState': True, 'navInstruction': True, 'carrotNavi': False}
      self.valid = self.alive.copy()
      self.updated = self.alive.copy()

  sm, sent = SM(), {}

  def update():
    serv.update_navi('', sm, NS(send=lambda name, msg: sent.update({name: msg})),
                     250., [], [], 250., 'gpsLocationExternal')
    return sent['carrotMan'].carrotMan, sent['navInstructionCarrot']

  return serv, sm, values, update


@pytest.mark.parametrize('code, modifier', [(0x44, 'right'), (0x45, 'left'), (0x66, ''),
                                           (0x43, 'right'), (0x60, ''), (0x69, '')])
def test_roundabout_guidance_does_not_enable_atc(navigation, code, modifier):
  serv, sm, values, update = navigation
  values['VehicleNaviAtcControl'] = 1
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  if code in (0x43, 0x60, 0x69):
    sm['carState'].vehicleNaviTurnInfo = 2
    sm['carState'].vehicleNaviTurnDisplayType = 0x43
    sm['carState'].vehicleNaviTurnDistance = 15
    assert update()[0].desiredSource == 'hda_atc'
  sm['carState'].vehicleNaviTurnInfo = 10
  sm['carState'].vehicleNaviTurnDisplayType = code
  sm['carState'].vehicleNaviTurnDistance = 12

  result, inst = update()
  assert result.xTurnInfo == -1 and result.atcType == 'none' and not result.vehicleNaviAtcActive
  assert result.desiredSource != 'hda_atc'
  assert inst.valid
  assert inst.navInstructionCarrot.maneuverType == 'roundabout'
  assert inst.navInstructionCarrot.maneuverModifier == modifier
  assert inst.navInstructionCarrot.maneuverDistance == 12
  assert inst.navInstructionCarrot.maneuverPrimaryText

  sm['carState'].vehicleNaviTurnInfo = -1
  assert not update()[1].valid
  assert serv.vehicle_navi_guidance is None


@pytest.mark.parametrize('metric', [True, False])
def test_waze_limit_and_camera_coexist_with_mapbox_turn(navigation, metric):
  serv, sm, values, update = navigation
  values['IsMetric'] = int(metric)
  serv.update_params()
  road_limit = 60 if metric else 40
  serv.update_kisa({'kisawazeroadspdlimit': road_limit, 'kisawazereportid': 'camera', 'kisawazealertdist': '100'})
  result, inst = update()
  expected_limit = 60 if metric else 40 * 1.609344
  assert result.nRoadLimitSpeed == int(expected_limit)
  assert result.xSpdType == 101
  assert result.desiredSource == 'waze'
  assert result.xTurnInfo == 2 and result.xDistToTurn == 250
  assert result.atcType == 'turn right prepare'
  assert not result.externalRouteActive
  assert inst.valid and inst.navInstructionCarrot.maneuverPrimaryText == 'Mapbox right'
  assert inst.navInstructionCarrot.speedLimit == pytest.approx(expected_limit / 3.6)
  assert inst.navInstructionCarrot.allManeuvers[0].modifier == 'right'
  assert sm['navInstruction'].speedLimit == pytest.approx(80 / 3.6)  # never mutate the input


def test_waze_disconnect_resumes_mapbox_speed_without_losing_turn(navigation):
  serv, _, _, update = navigation
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  assert update()[0].nRoadLimitSpeed == 60
  serv.active_kisa_count = 1
  result, inst = update()
  assert result.nRoadLimitSpeed == 80
  assert result.xTurnInfo == 2 and inst.valid
  assert inst.navInstructionCarrot.speedLimit == pytest.approx(80 / 3.6)


@pytest.mark.parametrize('lost', ['alive', 'valid'])
def test_mapbox_loss_clears_turn_while_waze_remains(navigation, lost):
  serv, sm, _, update = navigation
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  assert update()[0].xTurnInfo == 2
  getattr(sm, lost)['navInstruction'] = False
  result, inst = update()
  assert result.nRoadLimitSpeed == 60
  assert result.xTurnInfo == -1 and result.xDistToTurn == 0
  assert result.atcType == 'none' and not inst.valid
  getattr(sm, lost)['navInstruction'] = True
  assert update()[0].xTurnInfo == 2


@pytest.mark.parametrize('source', ['legacy', 'v2'])
@pytest.mark.parametrize('guidance', [True, False])
def test_carrot_owns_guidance_with_or_without_a_turn(navigation, source, guidance):
  serv, sm, _, update = navigation
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  update()
  if source == 'legacy':
    # Legacy road-limit debounce is unchanged; supply repeated fresh packets.
    for _ in range(6):
      serv.update({'nRoadLimitSpeed': 50, 'nTBTTurnType': 12 if guidance else -1,
                       'nTBTDist': 100 if guidance else 0, 'szTBTMainText': 'Carrot left',
                       'nTBTDistNext': 400, 'nTBTTurnTypeNext': 13})
  else:
    sm['carrotNavi'] = {'schemaVersion': 1, 'connected': True, 'sessionId': 'carrot',
                           'speed': {'meta': {'present': True, 'sequence': 1}, 'roadLimitValid': True, 'roadLimitKph': 50},
                           'guidanceCurrent': {'meta': {'present': guidance, 'sequence': 1},
                                                'distanceM': 100, 'turnType': 12, 'mainText': 'Carrot left'},
                           'guidanceNext': {'meta': {'present': True, 'sequence': 1}, 'distanceM': 400, 'turnType': 13}}
    sm.alive['carrotNavi'] = sm.valid['carrotNavi'] = sm.updated['carrotNavi'] = True
  result, inst = update()
  assert result.externalRouteActive
  assert result.nRoadLimitSpeed == 50
  assert result.xTurnInfo == (1 if guidance else -1)
  assert inst.valid and inst.navInstructionCarrot.maneuverPrimaryText != 'Mapbox right'
  serv.update_kisa({'kisawazeroadspdlimit': 90, 'kisawazereportid': 'camera', 'kisawazealertdist': '50'})
  result, _ = update()
  assert result.nRoadLimitSpeed == 50 and result.xSpdType != 101
  if source == 'legacy':
    serv.active_count = 1
  else:
    sm.alive['carrotNavi'] = False
  result, inst = update()
  assert not result.externalRouteActive
  assert result.xTurnInfo == 2 and serv.xTurnInfoNext == -1
  assert result.nRoadLimitSpeed == 80 and inst.valid
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  assert update()[0].nRoadLimitSpeed == 60


def test_route_geometry_follows_guidance_owner(navigation):
  serv, _, _, update = navigation
  man = CarrotMan.__new__(CarrotMan)
  man.carrot_serv = serv
  man.route_source = RouteSource()
  man.route_source.mapbox = ((37., 127.), (37.1, 127.1))
  published = []
  man.send_routes = lambda points, **_: published.append(points)
  serv.update_kisa({'kisawazeroadspdlimit': 60})
  update()
  man._select_navigation_route(None)
  assert man.navi_points == [(127., 37.), (127.1, 37.1)]
  serv.active_count = 80
  man._select_navigation_route(None)
  assert not man.navi_points  # connected Carrot without geometry still owns the route
  man.route_source.legacy = ((38., 128.),)
  man._select_navigation_route(None)
  assert man.navi_points == [(128., 38.)]
  serv.active_count = 0
  man._select_navigation_route(None)
  assert man.navi_points == [(127., 37.), (127.1, 37.1)]


@pytest.mark.parametrize("separate,external,stock_mode,expected_turn,expected_speed", [
  (False, False, 0, True, 30),
  (True, False, 0, False, 15),
  (True, False, 1, True, 15),
  (True, False, 2, True, 15),
  (True, False, 3, False, 15),
  (True, True, 3, True, 30),
])
def test_stock_atc_applies_separate_settings_only_to_stock_guidance(
    navigation, separate, external, stock_mode, expected_turn, expected_speed):
  serv, sm, values, update = navigation
  values.update(VehicleNaviAtcControl=1, VehicleNaviAtcSeparateSettings=int(separate),
                VehicleNaviAtcMode=stock_mode, VehicleNaviAtcTurnSpeed=15,
                VehicleNaviAtcTurnEnd=12, VehicleNaviAtcMapChange=1)
  sm["carState"].vehicleNaviTurnInfo = 2
  sm["carState"].vehicleNaviTurnDistance = 35
  sm["carState"].vehicleNaviTurnDisplayType = 0x43
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = external
  serv.atc_activate_count = 1
  result, _ = update()
  assert result.vehicleNaviAtcActive == (not external)
  assert (result.atcType != "none") == expected_turn
  assert serv.atcSpeed == expected_speed
  assert serv.atcDist == pytest.approx((12 if separate and not external else 5) * expected_speed / 3.6)
  if not external:
    assert (result.desiredSource == "hda_atc") == (not separate or stock_mode in (2, 3))
    assert (result.carrotCmd == "DISPLAY" and result.carrotArg == "MAP") == separate


@pytest.mark.parametrize("separate,stock_highway,stock_speed,expected", [
  (True, True, 70, 70),
  (True, True, 0, 57.6), # no fixed highway speed: adaptive, 80% of the 72 km/h approach (floor 50)
  (True, False, 70, 15),
  (False, True, 70, 57.6),
  (False, False, 70, 30),
])
def test_stock_atc_highway_speed_follows_road_class_and_settings(
    navigation, separate, stock_highway, stock_speed, expected):
  serv, sm, values, update = navigation
  values.update(VehicleNaviAtcControl=1,
                VehicleNaviAtcSeparateSettings=int(separate), VehicleNaviAtcMode=2,
                VehicleNaviAtcTurnSpeed=15, VehicleNaviAtcHighwaySpeed=stock_speed)
  state = sm["carState"]
  state.vehicleNaviControlledAccessRoad = stock_highway
  state.vehicleNaviTurnInfo = 2
  state.vehicleNaviTurnDistance = 20
  state.vehicleNaviTurnDisplayType = 0x43
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = False
  update()
  assert serv.atcSpeed == pytest.approx(expected)


@pytest.mark.parametrize("turn_info,expected", [(4, 65), (6, 100), (9, 0)])
def test_highway_speed_changes_forks_but_preserves_tollgates_and_straight_guidance(navigation, turn_info, expected):
  serv, sm, values, _ = navigation
  values.update(VehicleNaviAtcSeparateSettings=1, VehicleNaviAtcHighwaySpeed=65)
  serv.update_params()
  serv.vehicle_navi_tbt_active = True
  serv.nRoadLimitSpeed = 100
  assert serv.update_auto_turn(100, sm, turn_info, 100, highway=True)[2] == expected


@pytest.mark.parametrize("use_hipass,separate,expected_speed,expect_no_decel", [
  (0, 1, 40, False),
  (1, 1, 0, True),
  (1, 0, 40, False),
])
def test_use_hipass_skips_tollgate_atc_deceleration_and_preserves_legacy_when_off(
  navigation, use_hipass, separate, expected_speed, expect_no_decel,
):
  serv, sm, values, update = navigation
  values.update(UseHiPass=use_hipass, AutoTurnControl=2, VehicleNaviAtcControl=1, AutoTurnControlTurnEnd=5,
                VehicleNaviAtcSeparateSettings=separate, VehicleNaviAtcMode=2, VehicleNaviAtcTurnEnd=5)
  state = sm["carState"]
  state.vEgo = 70.0 / 3.6
  state.speedLimit = 40.0
  state.vehicleNaviTurnInfo = 6
  state.vehicleNaviTurnDistance = 60.0
  state.vehicleNaviTurnDisplayType = 0x30
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = False
  carrot_man = update()[0]
  assert serv.atcSpeed == expected_speed
  assert carrot_man.xTurnInfo == 6
  assert carrot_man.atcType == "straight"
  if expect_no_decel:
    assert carrot_man.desiredSource != "hda_atc"
    assert carrot_man.desiredSpeed >= 200
  else:
    assert carrot_man.desiredSource == "hda_atc"
    assert carrot_man.desiredSpeed == 40
  # Forks remain unaffected even when UseHiPass is enabled.
  assert serv.update_auto_turn(90, sm, 4, 120, highway=True)[2] > 0


@pytest.mark.parametrize("approach,road,expected", [
  (79., 40., 63.2),   # 00000380 s30: ramp fork, 40 km/h sign, nearly straight -> keep 80% of 79 km/h
  (68., 40., 54.4),   # 0000039c s11
  (76., 40., 60.8),   # 000003a2 s8
  (55., 40., 50.0),   # slow approach: 50 km/h floor
  (104., 100., 100.), # main-line fork at the posted 100: unchanged
])
def test_adaptive_highway_fork_speed_keeps_approach_speed(navigation, approach, road, expected):
  serv, sm, values, _ = navigation
  serv.update_params()
  serv.nRoadLimitSpeed = road
  serv.atc_approach = None
  # Approach speed is tracked until 400 m and frozen inside it, so the car's own braking does not lower the target.
  serv.update_auto_turn(approach, sm, 4, 600, True, highway=False, controlled_access=True)
  speed = serv.update_auto_turn(approach, sm, 4, 380, True, highway=False, controlled_access=True)[2]
  assert speed == pytest.approx(expected)
  assert serv.update_auto_turn(45., sm, 4, 120, True, highway=False, controlled_access=True)[2] == pytest.approx(expected)
  # A new maneuver restarts the approach measurement.
  assert serv.update_auto_turn(45., sm, 3, 900, True, highway=False, controlled_access=True)[2] == pytest.approx(max(road, 50.))


def test_city_turns_keep_configured_speed_and_slight_turns_are_eased(navigation):
  serv, sm, values, _ = navigation
  values["AutoTurnControlSpeedTurn"] = 25
  serv.update_params()
  serv.nRoadLimitSpeed = 60
  assert serv.update_auto_turn(50., sm, 2, 100, True)[2] == 25          # 90 deg city turn: unchanged
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = 0x47                              # bear left
  assert serv.update_auto_turn(50., sm, 1, 100, True)[2] == 40
  for exit_disp in (0x51, 0x2C):                                         # overpass right side-road exit (0x51 -> 0x2C dir=0x0C)
    serv.vehicle_navi_tbt_display_type = exit_disp
    assert serv.update_auto_turn(55., sm, 2, 100, True)[2] == 40
    assert serv._vehicle_navi_tbt_label(exit_disp, 2) in ("Right exit", "우측 출구", "右侧出口")
    assert serv._vehicle_navi_tbt_maneuver(exit_disp, 2) == ("off ramp", "right")
  serv.vehicle_navi_tbt_display_type = 0x47
  serv.nRoadLimitSpeed = 30
  assert serv.update_auto_turn(50., sm, 1, 100, True)[2] == 30          # never above the posted limit
  # A fixed highway ATC speed still wins on freeways.
  values.update(VehicleNaviAtcSeparateSettings=1, VehicleNaviAtcHighwaySpeed=70)
  serv.update_params()
  assert serv.update_auto_turn(100., sm, 4, 100, True, highway=True)[2] == 70


@pytest.mark.parametrize("main_limit,approach,expected", [
  (110., 70., 66.0),  # expressway, slowed by traffic: floor 0.6 x 110
  (100., 70., 60.0),  # expressway: floor 60
  (80., 70., 56.0),   # motorway-only road: 80% of approach (floor 50)
  (100., 100., 80.0), # expressway at 100 km/h: 80 km/h at the ramp fork
  (80., 80., 64.0),   # motorway-only road at 80 km/h: 64 km/h
])
def test_adaptive_fork_floor_is_higher_on_expressways(navigation, main_limit, approach, expected):
  serv, sm, values, _ = navigation
  serv.update_params()
  serv.atc_approach = None
  serv.nRoadLimitSpeed = main_limit
  serv.update_auto_turn(approach, sm, 4, 700, True, controlled_access=True)
  serv.nRoadLimitSpeed = 40     # the ramp's sign appears as the car reaches the fork
  assert serv.update_auto_turn(approach, sm, 4, 300, True, controlled_access=True)[2] == pytest.approx(expected)
  assert serv.update_auto_turn(45., sm, 4, 80, True, controlled_access=True)[2] == pytest.approx(expected)


@pytest.mark.parametrize("angle,road,approach,expected", [
  (None, 60., 60., 25.),  # no map measurement: configured speed
  (90., 60., 60., 25.),   # real 90 deg corner
  (70., 60., 60., 25.),
  (50., 60., 60., 32.5),  # halfway between 40 and 25
  (30., 60., 60., 40.),
  (22.5, 60., 60., 44.),  # blend toward 80% of approach
  (10., 60., 60., 48.),   # near-straight "turn": 80% of 60 km/h
  (10., 30., 60., 30.),   # never above the posted limit
  (10., 60., 40., 40.),   # slow approach keeps the moderate 40 km/h
])
def test_atc_city_turn_speed_follows_junction_angle(angle, road, approach, expected):
  assert carrot_serv.atc_city_turn_speed(angle, 25., road, approach) == pytest.approx(expected)


def test_stock_city_turn_uses_measured_angle_and_latches_sharpest(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  values.update(AutoTurnControlSpeedTurn=25, AutoTurnControlHighwaySpeed=0)
  serv.update_params()
  serv.nRoadLimitSpeed = 60
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = 0x43
  now = [100.]
  status = {"type": "turn", "modifier": "right", "distance": 180., "angle": 12., "mono": now[0]}
  monkeypatch.setattr(carrot_serv.time, "monotonic", lambda: now[0])
  monkeypatch.setattr(carrot_serv, "read_turn_status", lambda: dict(status))

  serv.update_auto_turn(62., sm, 2, 500, True)                     # approach measured before braking
  assert serv.update_auto_turn(62., sm, 2, 180, True)[2] == pytest.approx(49.6)
  # The measurement for the other side, a stale one, or a far-off distance is ignored (latched value kept).
  status.update(modifier="left", angle=90.)
  now[0] += 1.
  assert serv.update_auto_turn(50., sm, 2, 120, True)[2] == pytest.approx(49.6)
  status.update(modifier="right", angle=85., distance=100., mono=now[0] - 5.)
  now[0] += 1.
  assert serv.update_auto_turn(45., sm, 2, 100, True)[2] == pytest.approx(49.6)
  # A sharper junction found closer in wins and never relaxes again.
  status.update(mono=now[0] + .5, distance=80.)
  now[0] += 1.
  assert serv.update_auto_turn(40., sm, 2, 80, True)[2] == 25
  status.update(angle=10., mono=now[0] + .5, distance=60.)
  now[0] += 1.
  assert serv.update_auto_turn(35., sm, 2, 60, True)[2] == 25
  # A new turn starts over; without a measurement the configured speed is used.
  monkeypatch.setattr(carrot_serv, "read_turn_status", lambda: None)
  now[0] += 1.
  assert serv.update_auto_turn(50., sm, 1, 300, True)[2] == 25


@pytest.mark.parametrize("disp_type,expected", [
  (0x11, 84.0),  # Dunnae IC right off-ramp exit: 80% of 105 km/h approach (not raised back to 100 km/h mainline limit)
  (0xA4, 84.0),
  (0x51, 84.0),
  (0x93, 84.0),
  (0x95, 84.0),
  (0x2C, 84.0),  # close-range off-ramp exit (turn_info=4)
  (0x42, 100.0), # mainline highway fork stays at posted 100 km/h
])
def test_stock_off_ramp_exit_uses_adaptive_speed_below_mainline_limit(navigation, disp_type, expected):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
  serv.update_params()
  serv.atc_approach = None
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = disp_type
  serv.nRoadLimitSpeed = 100
  serv.update_auto_turn(105., sm, 4, 600, True, highway=True, controlled_access=True)
  assert serv.update_auto_turn(105., sm, 4, 300, True, highway=True, controlled_access=True)[2] == pytest.approx(expected)
  # When a 40 km/h ramp sign appears near the fork, adaptive speed is still held (no panic drop to 40 km/h).
  serv.nRoadLimitSpeed = 40
  assert serv.update_auto_turn(80., sm, 4, 150, True, highway=True, controlled_access=True)[2] == pytest.approx(84.0)
