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


@pytest.mark.parametrize(("turn", "junction_side", "lane", "taper_distance", "advance"), (
  (4, 2, 4, 130, True), (3, 1, 1, 130, True), (4, 1, 4, 130, False),
  (4, 2, 2, 130, False), (4, 2, 4, 10, False),
))
def test_armed_ramp_speed_anticipates_only_the_confirmed_exit_taper(navigation, turn, junction_side, lane, taper_distance, advance):
  serv, sm, values, update = navigation
  values.update(VehicleNaviRouteDrive=1, VehicleNaviRampCurveControl=1,
                VehicleNaviCurveMppControl=1, VehicleNaviCurveCtrlEnd=3)
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  cs = sm['carState']
  cs.canValid = cs.vehicleNaviControlledAccessRoad = cs.vehicleNaviCurveRoadAllowed = True
  cs.vEgo = 96 / 3.6
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = turn, 0x93 if turn == 4 else 0x41, 285
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide = 1, junction_side
  cs.vehicleNaviJunctionDistance, cs.vehicleNaviJunctionLane = taper_distance, 5 if junction_side == 2 else 1
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = lane, 4
  cs.vehicleNaviCurveIsRamp, cs.vehicleNaviCurveRouteState = True, 0
  cs.vehicleNaviCurveSpeed, cs.vehicleNaviCurveDistance, cs.vehicleNaviCurveCurvature = 47, 415, 0.007

  result, _ = update()
  baseline = serv.calculate_current_speed(result.xDistToTurn - serv.atcDist, serv.atcSpeed, 2, serv.autoNaviSpeedDecelRate)
  assert result.desiredSource == 'hda_atc'
  if advance:
    assert serv.atcSpeed <= result.desiredSpeed + 1 < baseline
  else:
    assert result.desiredSpeed == int(baseline)


@pytest.mark.parametrize(("turn", "junction_side", "taper_distance", "ramp", "mainline", "slows"), (
  (3, 2, 249, False, True, False),  # 000003c7 17:42: fork left, branch on the right -> mainline, no slowdown
  (3, 1, 249, False, True, True), (3, 2, 249, True, True, True), (3, 2, 20, False, True, True),  # our side/ramp/far
  (3, 2, 249, False, False, True),  # 000003d0 21:00:56: a split on an IC/JC ramp keeps its slowdown
  (4, 2, 249, False, True, True), (4, 1, 249, False, True, True),
))
def test_freeway_fork_left_staying_on_mainline_does_not_slow(navigation, turn, junction_side, taper_distance, ramp, mainline,
                                                            slows):
  serv, sm, values, update = navigation
  values.update(VehicleNaviRouteDrive=1)
  sm.alive['navInstruction'] = sm.valid['navInstruction'] = False
  cs = sm['carState']
  cs.canValid = cs.vehicleNaviCurveRoadAllowed = True
  cs.vehicleNaviControlledAccessRoad = mainline
  cs.vEgo = 103 / 3.6
  cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnDistance = turn, 0x93 if turn == 4 else 0x41, 408
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance = 1, junction_side, taper_distance
  cs.vehicleNaviCurveIsRamp = ramp
  result, _ = update()
  assert ('fork' in result.atcType) and (result.desiredSource == 'hda_atc') == slows
  # The latch survives the junction side going unknown nearer the gore.
  cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance, cs.vehicleNaviTurnDistance = 0, 500, 60
  result, _ = update()
  assert (result.desiredSource == 'hda_atc') == slows


@pytest.mark.parametrize('code, modifier', [(0x44, 'right'), (0x45, 'left'), (0x66, ''),
                                           (0x43, 'right'), (0x60, ''), (0x69, '')])
def test_roundabout_guidance_does_not_enable_atc(navigation, code, modifier):
  serv, sm, values, update = navigation
  values['VehicleNaviRouteDrive'] = 1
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


def test_waze_camera_still_has_priority_with_carrot_sdi_off(navigation):
  serv, sm, values, update = navigation
  values.update(VehicleSpeedCameraControlMode=1, AutoNaviSpeedCtrlMode=0)
  cs = sm["carState"]
  cs.speedLimit, cs.speedLimitDistance = 30, 10
  serv.update_kisa({"kisawazeroadspdlimit": 60, "kisawazereportid": "camera", "kisawazealertdist": "50"})
  result = update()[0]
  assert (result.desiredSource, result.desiredSpeed) == ("waze", 60)
  sm["selfdriveState"].distanceTraveled = 301
  result = update()[0]
  assert (result.desiredSource, result.desiredSpeed) == ("hda", 30)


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


@pytest.mark.parametrize("source", ["legacy", "v2"])
def test_camera_time_follows_hazard_during_guidance_and_reacquisition(navigation, source):
  serv, sm, values, update = navigation
  values.update(AutoNaviSpeedCtrlEnd=3, VehicleNaviSpeedCtrlEnd=12, AutoNaviSpeedDecelRate=135,
                VehicleSpeedCameraControlMode=1, VehicleNaviCanControl=1, AutoNaviCountDownMode=2)
  cs = sm["carState"]
  cs.speedLimit = cs.vehicleNaviSpeed = 60
  cs.speedLimitDistance = 180
  cs.vehicleNaviActive = True
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance = 1, 2, 130

  def send(sequence, distance, guiding=True):
    if source == "legacy":
      serv.update({"nRoadLimitSpeed": 80, "nGoPosDist": 3000 if guiding else 0,
                   "nSdiType": 1 if distance else -1, "nSdiDist": distance, "nSdiSpeedLimit": 60})
    else:
      meta = {"present": True, "sequence": sequence}
      sm["carrotNavi"] = {"schemaVersion": 1, "connected": True, "sessionId": "camera",
                          "navigationStatus": {"meta": meta, "guidanceActive": guiding},
                          "speed": {"meta": meta, "sdiPresent": bool(distance), "sdiType": 1,
                                    "sdiDistanceM": distance, "sdiSpeedLimitKph": 60}}
      sm.alive["carrotNavi"] = sm.valid["carrotNavi"] = sm.updated["carrotNavi"] = True
    return update()[0]

  # At 60 km/h the 12 s stock margin is 200 m. The 3 s external margin is 50 m.
  result = send(1, 0, False)
  assert result.externalNavigationConnected
  assert (result.vehicleNaviJunctionType, result.vehicleNaviJunctionSide, result.vehicleNaviJunctionDistance) == (1, 2, 130)
  assert (result.desiredSource, result.desiredSpeed, result.vehicleNaviSpeed) == ("hda", 60, 60)
  result = send(2, 180)
  assert result.vehicleNaviJunctionType == 0
  assert (result.desiredSource, result.desiredSpeed, result.vehicleNaviActive) == ("cam", 90, False)
  sm["selfdriveState"].distanceTraveled = 180
  result = update()[0]
  assert result.externalNavigationConnected and result.externalRouteActive
  assert (result.desiredSource, result.desiredSpeed, result.xSpdCountDown) == ("hda", 60, 8)
  values["AutoNaviSpeedCtrlEnd"] = 5
  assert update()[0].desiredSpeed == 60
  cs.speedLimitDistance = 0
  assert update()[0].desiredSource == "road"
  cs.speedLimitDistance = 180
  values["VehicleNaviSpeedCtrlEnd"] = 10
  result = update()[0]
  assert (result.desiredSource, result.desiredSpeed) == ("hda", 63)
  result = send(3, 190)
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 85)
  result = send(4, 0, False)
  assert (result.desiredSource, result.vehicleNaviJunctionType) == ("hda", 1)


def test_junction_returns_when_only_legacy_turn_expires(navigation):
  serv, sm, _, update = navigation
  cs = sm["carState"]
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionDistance = 2, 150
  serv.update({"nRoadLimitSpeed": 80, "nTBTTurnType": 12, "nTBTDist": 100})
  assert update()[0].vehicleNaviJunctionType == 0
  sm["selfdriveState"].distanceTraveled = 151
  result = update()[0]
  assert result.externalNavigationConnected and result.vehicleNaviJunctionType == 2


def test_off_route_restores_stock_camera_and_junction_while_connected(navigation):
  _, sm, values, update = navigation
  values.update(VehicleSpeedCameraControlMode=1, VehicleNaviSpeedCtrlEnd=12)
  cs = sm["carState"]
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionDistance = 1, 120
  cs.speedLimit, cs.speedLimitDistance = 30, 10
  meta = {"present": True, "sequence": 1}
  sm["carrotNavi"] = {"schemaVersion": 1, "connected": True, "sessionId": "off-route",
                      "navigationStatus": {"meta": meta, "guidanceActive": True},
                      "speed": {"meta": meta, "sdiPresent": True, "sdiType": 1, "sdiDistanceM": 20, "sdiSpeedLimitKph": 60}}
  sm.alive["carrotNavi"] = sm.valid["carrotNavi"] = sm.updated["carrotNavi"] = True
  result = update()[0]
  assert (result.desiredSource, result.vehicleNaviJunctionType) == ("cam", 0)
  sm["carrotNavi"]["navigationStatus"]["offRoute"] = True
  result = update()[0]
  assert result.externalNavigationConnected
  assert (result.desiredSource, result.vehicleNaviJunctionType) == ("hda", 1)


def test_stock_camera_reloads_its_own_margin_on_pedal_release(navigation):
  serv, sm, values, update = navigation
  values.update(VehicleSpeedCameraControlMode=3, AutoNaviSpeedCtrlEnd=3, VehicleNaviSpeedCtrlEnd=12,
                AutoNaviSpeedDecelRate=135)
  cs = sm["carState"]
  cs.speedLimit, cs.speedLimitDistance = 60, 180
  serv.update({"nRoadLimitSpeed": 80})
  assert update()[0].desiredSpeed == 60
  cs.gasPressed = True
  assert update()[0].desiredSource != "hda"
  values.update(AutoNaviSpeedCtrlEnd=12, VehicleNaviSpeedCtrlEnd=3)
  cs.gasPressed = False
  result = update()[0]
  assert (result.desiredSource, result.desiredSpeed) == ("hda", 90)
  values["VehicleSpeedCameraControlMode"] = 0
  assert update()[0].desiredSource != "hda"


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
  values.update(VehicleNaviRouteDrive=1, VehicleNaviAtcSeparateSettings=int(separate),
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
  (False, True, 70, 65),
  (False, False, 70, 30),
])
def test_stock_atc_highway_speed_follows_road_class_and_settings(
    navigation, separate, stock_highway, stock_speed, expected):
  serv, sm, values, update = navigation
  values.update(AutoTurnControlHighwaySpeed=65, VehicleNaviRouteDrive=1,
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
  values["AutoTurnControlHighwaySpeed"] = 65
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  assert serv.update_auto_turn(100, sm, turn_info, 100, highway=True)[2] == expected


@pytest.mark.parametrize('inactive_field', ['alive', 'valid'])
def test_active_mapbox_instruction_keeps_priority_over_stock_navi_near_arrival(navigation, inactive_field):
  serv, sm, values, update = navigation
  values["VehicleNaviRouteDrive"] = 1
  sm["carState"].vehicleNaviTurnInfo = 2
  sm["carState"].vehicleNaviTurnDistance = 35
  sm["carState"].vehicleNaviTurnDisplayType = 0x43
  sm.alive["navInstruction"] = sm.valid["navInstruction"] = True
  sm["navInstruction"].distanceRemaining = 0.4
  sm["navInstruction"].maneuverType = "arrive"
  sm["navInstruction"].maneuverModifier = "straight"
  sm["navInstruction"].maneuverDistance = 0.4
  result, inst = update()
  assert not result.vehicleNaviAtcActive
  assert inst.valid and inst.navInstructionCarrot.maneuverType == "arrive"
  # Arrival priority must not latch after the Mapbox route ends or goes stale.
  getattr(sm, inactive_field)['navInstruction'] = False
  result, inst = update()
  assert result.vehicleNaviAtcActive
  assert inst.valid and inst.navInstructionCarrot.maneuverType == 'turn'


@pytest.mark.parametrize("use_hipass,expected_speed,expect_no_decel", [
  (0, 40, False),
  (1, 0, True),
])
def test_use_hipass_skips_tollgate_atc_deceleration_and_preserves_legacy_when_off(
  navigation, use_hipass, expected_speed, expect_no_decel,
):
  serv, sm, values, update = navigation
  values.update(UseHiPass=use_hipass, AutoTurnControl=2, VehicleNaviRouteDrive=1, AutoTurnControlTurnEnd=5)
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


@pytest.mark.parametrize("roadcate,age,expected", [(0, 0, 65), (1, 0, 65), (5, 0, 30),
                                                   (None, 0, 30), (1, 11, 30)])
def test_legacy_atc_requires_explicit_recent_road_category(navigation, monkeypatch, roadcate, age, expected):
  serv, sm, values, update = navigation
  values["AutoTurnControlHighwaySpeed"] = 65
  now = 100.
  monkeypatch.setattr(carrot_serv.time, "monotonic", lambda: now)
  payload = {"nRoadLimitSpeed": 100}
  if roadcate is not None:
    payload["roadcate"] = roadcate
  serv.update(payload)
  serv.xTurnInfo, serv.xDistToTurn = 2, 100
  now += age
  update()
  assert serv.atcSpeed == expected


@pytest.mark.parametrize("approach,road,expected", [
  (79., 40., 63.2),   # 00000380 s30: ramp fork, 40 km/h sign, nearly straight -> keep 80% of 79 km/h
  (68., 40., 54.4),   # 0000039c s11
  (76., 40., 60.8),   # 000003a2 s8
  (55., 40., 50.0),   # slow approach: 50 km/h floor
  (104., 100., 100.), # main-line fork at the posted 100: unchanged
])
def test_adaptive_highway_fork_speed_keeps_approach_speed(navigation, approach, road, expected):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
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
  values.update(AutoTurnControlSpeedTurn=25, AutoTurnControlHighwaySpeed=0)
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
  values["AutoTurnControlHighwaySpeed"] = 70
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
  values["AutoTurnControlHighwaySpeed"] = 0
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


def _ramp_curve(serv, state, curve_dist, ref_speed):
  serv.vehicle_navi_tbt_active = True
  serv.external_navigation_active = False
  serv.vehicleNaviRampCurveControl = serv.vehicleNaviCurveMppControl = True
  serv.vehicleNaviCurveSpeedFactor = 1.0
  serv.vehicleNaviCurveControlEnd = 3.0
  serv.autoNaviSpeedDecelRate = 1.0
  serv.autoCurveSpeedLowerLimit = 30
  state.vehicleNaviCurveRoadAllowed = True
  state.vehicleNaviCurveRouteActive = False
  state.vehicleNaviCurveRouteState = 0
  state.vehicleNaviCurveIsRamp = curve_dist is not None
  state.vehicleNaviCurveDistance = curve_dist or 0.
  state.vehicleNaviCurveSpeed = ref_speed
  state.vehicleNaviCurveCurvature = -0.01


@pytest.mark.parametrize("highway_speed", [0, 65])
def test_freeway_fork_speed_follows_ramp_curve(navigation, highway_speed):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = highway_speed
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  # Gentle ramp: 70 km/h curve 600 m past the fork -> keep the 95 km/h approach through the fork.
  _ramp_curve(serv, state, 900., 70.)
  serv.update_auto_turn(95., sm, 4, 450, True, highway=True, controlled_access=True)
  assert serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2] == pytest.approx(95.)
  # A 40 km/h loop 120 m past the fork: the fork speed still lets the car brake down to 40 by the loop.
  state.vehicleNaviCurveDistance, state.vehicleNaviCurveSpeed = 420., 40.
  speed = serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2]
  assert speed == pytest.approx(serv.calculate_current_speed(120., 40., 3.0, 1.0))
  assert 40. < speed < 65.
  # The ramp profile dropping out keeps the curve-based target instead of jumping back to the fixed speed.
  state.vehicleNaviCurveIsRamp = False
  assert serv.update_auto_turn(80., sm, 4, 250, True, highway=True, controlled_access=True)[2] == pytest.approx(speed)
  # A new fork without ramp curve data uses the existing fork speed.
  expected = highway_speed if highway_speed else max(100., 50., 0.8 * 95.)
  serv.update_auto_turn(95., sm, 3, 900, True, highway=True, controlled_access=True)
  assert serv.update_auto_turn(95., sm, 3, 300, True, highway=True, controlled_access=True)[2] == pytest.approx(expected)


def test_freeway_fork_uses_armed_ramp_curves_before_the_tbt_point(navigation):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 65
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  # 0000035d s139: TBT counts 430 m to the gore while the armed ramp profile's 84 km/h curve is 180 m ahead.
  _ramp_curve(serv, state, 180., 84.)
  assert serv.update_auto_turn(93., sm, 4, 430, True, highway=True, controlled_access=True)[2] == pytest.approx(84.)
  # A main-line curve (no armed ramp profile) never sets the fork speed.
  serv.atc_ramp_fork = None
  state.vehicleNaviCurveIsRamp = False
  assert serv.update_auto_turn(93., sm, 4, 900, True, highway=True, controlled_access=True)[2] == 65
  # Ramp curve control off: the fixed highway speed is kept.
  serv.atc_ramp_fork = None
  _ramp_curve(serv, state, 900., 70.)
  serv.vehicleNaviRampCurveControl = False
  assert serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2] == 65


def _map_ramp_setup(serv, state, monkeypatch, status):
  _ramp_curve(serv, state, None, 0.)          # stock navi: no curve data at all (route state 3)
  state.vehicleNaviCurveRouteState = 3
  serv.map_ramp_time = None
  serv.map_ramp_read = -1.
  serv.map_ramp_odo = 0.
  serv.map_ramp_apexes, serv.map_ramp_fresh_odo, serv.map_ramp_curves = [], None, []
  monkeypatch.setattr(carrot_serv, "read_ramp_status", lambda: status[0])


def test_map_ramp_curves_slow_for_the_loop_without_stock_curve_data(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  state = sm["carState"]
  status = [{"mono": 100., "curves": [[300., 60.]]}]   # 60 m radius loop 300 m ahead -> 50 km/h table speed
  _map_ramp_setup(serv, state, monkeypatch, status)
  curves = serv._update_map_ramp_curves(state, 25., now=100.)
  assert curves == [(pytest.approx(300.), pytest.approx(carrot_serv.curve_speed_for_radius(60.)))]
  assert serv._map_ramp_curve_speed() == pytest.approx(serv.calculate_current_speed(300., curves[0][1], 3.0, 1.0))
  # The map goes quiet: the apex is tracked on odometry for up to 150 m.
  status[0] = None
  for t in (101., 102., 103., 104.):                      # 100 m travelled
    serv._update_map_ramp_curves(state, 25., now=t)
  assert serv.map_ramp_curves[0][0] == pytest.approx(200.)
  for t in range(105, 118):
    serv._update_map_ramp_curves(state, 25., now=float(t))
  assert serv.map_ramp_curves == []                       # beyond the hold distance
  # Steering away from the fork drops the ramp curves at once.
  status[0] = {"mono": 120., "curves": [[300., 60.]]}
  assert serv._update_map_ramp_curves(state, 25., now=120.) != []
  serv.atc_paused = True
  status[0] = None
  assert serv._update_map_ramp_curves(state, 25., now=121.) == []
  serv.atc_paused = False


def test_map_ramp_curves_stay_off_when_stock_curve_data_exists(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  state = sm["carState"]
  status = [{"mono": 100., "curves": [[300., 60.]]}]
  _map_ramp_setup(serv, state, monkeypatch, status)
  _ramp_curve(serv, state, 900., 70.)                      # stock ramp profile present
  assert serv._update_map_ramp_curves(state, 25., now=100.) == []
  _map_ramp_setup(serv, state, monkeypatch, status)
  serv.vehicleNaviRampCurveControl = False
  assert serv._update_map_ramp_curves(state, 25., now=100.) == []
  _map_ramp_setup(serv, state, monkeypatch, [{"mono": 90., "curves": [[300., 60.]]}])   # stale
  assert serv._update_map_ramp_curves(state, 25., now=100.) == []


def test_freeway_fork_uses_map_ramp_curves_when_stock_has_none(navigation, monkeypatch):
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 65
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  # Gentle ramp: 300 m radius 400 m past the fork -> keep the approach speed instead of the fixed 65.
  _map_ramp_setup(serv, state, monkeypatch, [{"mono": 100., "curves": [[700., 300.]]}])
  serv._update_map_ramp_curves(state, 26., now=100.)
  assert serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2] == pytest.approx(95.)
  # A 60 m loop 120 m past the fork.
  serv.atc_ramp_fork = None
  _map_ramp_setup(serv, state, monkeypatch, [{"mono": 100., "curves": [[420., 60.]]}])
  serv._update_map_ramp_curves(state, 26., now=100.)
  target = carrot_serv.curve_speed_for_radius(60.)
  assert serv.update_auto_turn(95., sm, 4, 300, True, highway=True, controlled_access=True)[2] == \
    pytest.approx(serv.calculate_current_speed(120., target, 3.0, 1.0))


def test_ic_link_fork_accelerating_from_tollgate_uses_upcoming_curve(navigation):
  """000003b9 s2 (Dunnae IC): accelerating out of tollgate inside 350 m must not trap approach at 43 km/h or brake to 50 before a straight fork."""
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
  serv.update_params()
  serv.nRoadLimitSpeed = 40
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  _ramp_curve(serv, state, 157., 95.)
  state.vehicleNaviCurveIsRamp = False
  serv.vehicleNaviCurveControl = True

  # Exiting tollgate at 43 km/h, 292 m to fork, gentle 95 km/h curve before fork -> accelerating to 68 km/h raises approach.
  serv.update_auto_turn(43., sm, 3, 292, True, highway=False, controlled_access=True)
  serv.update_auto_turn(65., sm, 3, 200, True, highway=False, controlled_access=True)
  assert serv.atc_approach[2] == pytest.approx(65.)

  # At 184 m to fork, stock navi announces the actual 50 km/h ramp curve 200 m BEYOND the fork (381 m ahead).
  state.vehicleNaviCurveDistance, state.vehicleNaviCurveSpeed = 381., 50.
  atc_desired, atc_type, atc_speed, _ = serv.update_auto_turn(68., sm, 3, 184, True, highway=False, controlled_access=True)
  assert atc_type == "fork left prepare"
  assert atc_speed == pytest.approx(68.)
  assert atc_desired >= 68.

  # Approaching right up to the fork (20 m left, curve still 220 m ahead): no 50 km/h braking before the fork.
  state.vehicleNaviCurveDistance, state.vehicleNaviCurveSpeed = 220., 50.
  atc_desired_near, atc_type_near, atc_speed_near, _ = serv.update_auto_turn(68., sm, 3, 20, True, highway=False, controlled_access=True)
  assert atc_type_near == "fork left"
  assert atc_speed_near == pytest.approx(68.)
  assert atc_desired_near >= 68.

  # If a sharp 40 km/h curve lies only 60 m past the fork, the fork still slows down to meet it safely.
  serv.atc_approach = serv.atc_ramp_fork = None
  state.vehicleNaviCurveDistance, state.vehicleNaviCurveSpeed = 244., 40.
  _, _, tight_speed, _ = serv.update_auto_turn(68., sm, 3, 184, True, highway=False, controlled_access=True)
  assert tight_speed == pytest.approx(serv.calculate_current_speed(60., 40., 3.0, 1.0))
  assert 40. < tight_speed < 60.


def test_canceled_fork_releases_atc_deceleration(navigation):
  """000003bc s33: steering away from fork right cancels ATC and must release the 40 km/h speed limit."""
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 0
  serv.update_params()
  serv.nRoadLimitSpeed = 40
  serv.atc_approach = serv.atc_ramp_fork = None
  serv.atc_paused = False
  state = sm["carState"]
  state.steeringPressed = False
  state.steeringTorque = 0.0

  # Before canceling: fork right active and slowing toward 40 km/h.
  des_before, typ_before, _, _ = serv.update_auto_turn(60., sm, 4, 80, True, highway=False, controlled_access=False)
  assert typ_before == "fork right"
  assert des_before < 60.

  # Driver steers left (positive torque) away from fork right -> canceled and speed limit released.
  state.steeringPressed = True
  state.steeringTorque = 1.5
  des_after, typ_after, _, _ = serv.update_auto_turn(60., sm, 4, 75, True, highway=False, controlled_access=False)
  assert typ_after == "fork right canceled"
  assert des_after == 250


def test_stock_active_route_uses_path8_curve_for_highway_fork_and_carplay_0x42_slight_right(navigation):
  """Stock route (routeState=1) uses its path-8 curve past the fork like CarPlay path-9; CarPlay 0x42 surface slight-right eases to 40."""
  serv, sm, values, _ = navigation
  values["AutoTurnControlHighwaySpeed"] = 80
  values["AutoTurnControlSpeedTurn"] = 30
  serv.update_params()
  serv.nRoadLimitSpeed = 100
  serv.atc_approach = serv.atc_ramp_fork = None
  state = sm["carState"]
  _ramp_curve(serv, state, 462., 47.)
  state.vehicleNaviCurveIsRamp = False
  state.vehicleNaviCurveRouteActive = True
  state.vehicleNaviCurveRouteState = 1
  serv.vehicleNaviCurveControl = True
  # 3c7 s12: 47 km/h curve 165 m past the fork on stock active route -> slows to meet curve instead of fixed 80.
  expected = serv.calculate_current_speed(165., 47., 3.0, 1.0)
  assert serv.update_auto_turn(100., sm, 4, 297, True, highway=True, controlled_access=True)[2] == pytest.approx(expected)

  # Surface-road CarPlay TMAP 0x42 (turn_info=2): eased to slight-turn 40 km/h instead of 30 km/h 90-deg turn.
  serv.nRoadLimitSpeed = 60
  serv.vehicle_navi_tbt_active = True
  serv.vehicle_navi_tbt_display_type = 0x42
  assert serv.update_auto_turn(55., sm, 2, 100, True)[2] == 40
