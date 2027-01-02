import math
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car.parallax_auto import CROSSING, CURVE, OFF, READY, SECTION, SECTION_LONG, STOPPED_LEAD, ParallaxAuto
from openpilot.selfdrive.controls.lib.carrot_cruise import candidate, longitudinal_targets, uses_steering
from openpilot.selfdrive.modeld.parallax import policy


class Scene(dict):
  def __init__(self):
    super().__init__(carControl=car.CarControl(enabled=True, longActive=True, latActive=True),
                     carState=car.CarState(canValid=True, gearShifter='drive', vEgo=15.),
                     livePose=log.LivePose(inputsOK=True, sensorsOK=True, posenetOK=True,
                                           angularVelocityDevice={'valid': True, 'z': 0.}),
                     longitudinalPlan=log.LongitudinalPlan(trafficState=0, xState=1),
                     carrotMan=NS(externalRouteActive=True, vehicleNaviAtcActive=False,
                                  atcType='turn left', xTurnInfo=1, xDistToTurn=200),
                     radarState=log.RadarState(), modelV2=log.ModelDataV2(), controlsState=NS(curvature=0.), liveCalibration=None)
    self.valid = dict.fromkeys(self, True)
    self.alive = dict(self.valid)
    self.seen = dict(self.valid)
    self.auto = ParallaxAuto()
    self.auto.toggle_pause()
    self.now = 10.

  def step(self, stale=None):
    self.now += .05
    self.logMonoTime = {key: int((self.now - (1 if key == stale else 0)) * 1e9) for key in self}
    self.recv_time = dict.fromkeys(self, self.now)
    cs = self['carState']
    cs.parallaxAutoState = self.auto.update(cs, self, self.now, curves=True)
    assert cs.activateCruise == cs.carrotCruise == 0
    return cs.parallaxAutoState

  def enter(self):
    assert not self.step()
    for _ in range(5):
      self.step()
    assert self.auto.active


@pytest.mark.parametrize('turn,kind', [(1, 'turn left'), (2, 'turn right'), (3, 'fork left'), (4, 'fork right'),
                                       (1, 'atc left'), (2, 'atc right')])
@pytest.mark.parametrize('stock', [True, False])
def test_route_approach_and_exit(turn, kind, stock):
  sm = Scene()
  nav = sm['carrotMan']
  nav.vehicleNaviAtcActive, nav.externalRouteActive = stock, not stock
  nav.xTurnInfo, nav.atcType = turn, kind
  assert not any([sm.step() for _ in range(10)])
  nav.xDistToTurn = 90
  sm.enter()
  nav.xDistToTurn = 93
  assert sm.step() == 1
  nav.xDistToTurn = 0
  assert not sm.step()
  nav.xDistToTurn = -5
  assert not sm.step()


def test_tbt_without_automatic_turn_control_survives_braking_but_not_a_new_distant_point():
  sm = Scene()
  nav = sm['carrotMan']
  nav.atcType, nav.xDistToTurn = 'none', 88
  sm.enter()
  sm['carState'].vEgo = 6.
  nav.xDistToTurn = 77
  assert sm.step() == 1
  nav.xDistToTurn = 95
  assert not sm.step()


def at_point(kind=1):
  sm = Scene()
  nav = sm['carrotMan']
  nav.xTurnInfo, nav.xDistToTurn = kind, 8
  nav.atcType = ('turn left', 'turn right', 'fork left', 'fork right')[kind - 1]
  sm['carState'].vEgo = 6.
  sm.enter()
  nav.xDistToTurn = 0
  return sm


@pytest.mark.parametrize('kind,sign', [(1, 1), (2, -1)])
def test_turn_continues_past_tbt_until_heading_and_wheel_settle(kind, sign):
  sm = at_point(kind)
  nav, cs, rotation = sm['carrotMan'], sm['carState'], sm['livePose'].angularVelocityDevice
  assert sm.step() == 1
  nav.xDistToTurn = -2
  for _ in range(9):
    assert sm.step() == 1
  cs.steeringAngleDeg, rotation.z = sign * 80., -sign * math.radians(25)
  nav.xTurnInfo, nav.xDistToTurn, nav.atcType = 2, 300, 'turn right prepare'
  for _ in range(55):
    assert sm.step() == 1
  cs.steeringAngleDeg = 0.
  for _ in range(12):
    assert sm.step() == 1
  rotation.z = 0.
  for _ in range(8):
    assert sm.step() == 1
  cs.steeringAngleDeg = sign * 25.
  assert sm.step() == 1
  cs.steeringAngleDeg = 0.
  for _ in range(10):
    assert sm.step() == 1
  sm.step()
  assert not sm.step()


@pytest.mark.parametrize('speed,turning,limit', [(6., False, 1.5), (15., False, .8), (4., True, 8.), (13., True, 5.)])
def test_turn_exit_time_and_distance_limits(speed, turning, limit):
  sm = at_point()
  sm['carState'].vEgo = speed
  if turning:
    sm['carState'].steeringAngleDeg = 65.
    sm['livePose'].angularVelocityDevice.z = -.25
  start = sm.now + .05
  for _ in range(180):
    if not sm.step():
      break
  assert limit - .001 <= sm.now - start <= limit + .051
  assert not sm.step()


def test_tbt_zero_crossing_jitter_cannot_restart_the_turn_timer():
  sm = at_point()
  for i in range(34):
    sm['carrotMan'].xDistToTurn = i % 2
    sm.step()
  assert not sm.auto.active


@pytest.mark.parametrize('condition', ['stale', 'invalid', 'brake', 'cancel', 'stopped', 'opposite', 'nan', 'off_route', 'lfa'])
def test_turn_extension_has_no_priority_over_vetoes(condition):
  sm = at_point()
  cs = sm['carState']
  cs.steeringAngleDeg = 80.
  sm['livePose'].angularVelocityDevice.z = -.2
  assert sm.step() == 1
  if condition == 'invalid':
    sm['livePose'].sensorsOK = False
  elif condition == 'brake':
    cs.brakePressed = True
  elif condition == 'cancel':
    sm['carrotMan'].atcType = 'turn left canceled'
  elif condition == 'stopped':
    cs.standstill = True
  elif condition == 'opposite':
    cs.steeringAngleDeg = -60.
  elif condition == 'nan':
    sm['livePose'].angularVelocityDevice.z = math.nan
  elif condition == 'off_route':
    sm['carrotMan'].externalRouteActive = False
  elif condition == 'lfa':
    sm.auto.toggle_pause()
  assert sm.step('livePose' if condition == 'stale' else None) != 1
  assert sm.step() != 1


@pytest.mark.parametrize('kind,direction', [(3, 'left'), (4, 'right')])
def test_fork_exit_only_follows_a_matching_lane_change(kind, direction):
  sm = at_point(kind)
  meta = sm['modelV2'].meta
  meta.laneChangeDirection = direction
  for phase in ('laneChangeStarting', 'laneChangeFinishing', 'off'):
    meta.laneChangeState = phase
    assert sm.step() == (phase != 'off')
  for phase, side, stale in [('preLaneChange', direction, None), ('laneChangeStarting', 'none', None),
                             ('laneChangeFinishing', direction, 'modelV2')]:
    sm = at_point(kind)
    sm['modelV2'].meta.laneChangeState, sm['modelV2'].meta.laneChangeDirection = phase, side
    assert not sm.step(stale)


def test_interrupted_approach_needs_new_confirmation():
  sm = Scene()
  sm['carrotMan'].xDistToTurn = 40
  sm.enter()
  sm.now += .5
  assert not sm.step()
  sm.enter()


def test_signal_stop_then_green_and_no_false_entry():
  sm = Scene()
  plan = sm['longitudinalPlan']
  for traffic, state in [(2, 2), (1, 1), (0, 3), (1, 0)]:
    plan.trafficState, plan.xState = traffic, state
    assert not any([sm.step() for _ in range(8)])
  plan.trafficState, plan.xState = 1, 3
  sm.enter()
  assert sm.step() == SECTION_LONG
  assert not uses_steering(NS(parallaxMode=3, parallaxSection=SECTION_LONG))
  plan.xState = 5
  assert sm.step() == SECTION_LONG
  plan.trafficState = 2
  assert not sm.step()


@pytest.mark.parametrize('condition', ['stale_plan', 'stale_control', 'stale_nav', 'invalid', 'unseen', 'unavailable',
                                        'prepare', 'canceled', 'straight', 'off_route', 'cruise_off', 'long_off', 'cancel',
                                        'gasPressed', 'brakePressed', 'steeringPressed', 'brakeHoldActive', 'parkingBrake',
                                        'softHoldActive', 'cruiseCancelState', 'can', 'park', 'lfa'])
def test_immediate_exit_and_no_reentry(condition):
  sm = Scene()
  cs, nav, cc = sm['carState'], sm['carrotMan'], sm['carControl']
  nav.xDistToTurn = 45
  sm.enter()
  stale = {'stale_plan': 'longitudinalPlan', 'stale_control': 'carControl', 'stale_nav': 'carrotMan'}.get(condition)
  if stale:
    pass
  elif condition == 'invalid':
    sm.valid['carrotMan'] = False
  elif condition == 'unseen':
    sm.seen['carrotMan'] = False
  elif condition == 'unavailable':
    sm.alive['longitudinalPlan'] = False
  elif condition in ('prepare', 'canceled'):
    nav.atcType += ' ' + condition
  elif condition == 'straight':
    nav.xTurnInfo, nav.atcType = 5, 'straight'
  elif condition == 'off_route':
    nav.externalRouteActive = False
  elif condition == 'cruise_off':
    cc.enabled = False
  elif condition == 'long_off':
    cc.longActive = False
  elif condition == 'cancel':
    cs.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  elif condition == 'can':
    cs.canValid = False
  elif condition == 'park':
    cs.gearShifter = 'park'
  elif condition == 'lfa':
    sm.auto.toggle_pause()
  elif condition == 'softHoldActive':
    cs.softHoldActive = 1
  else:
    setattr(cs, condition, True)
  for _ in range(10):
    assert sm.step(stale) == (2 if condition == 'lfa' else 0)


def test_automatic_candidate_requires_live_request_and_matching_mode(monkeypatch):
  sm = Scene()
  sm['carrotMan'].xDistToTurn = 60
  sm.enter()
  cs, model = sm['carState'], sm['modelV2']
  params = NS(get_int=lambda _: 3)
  ts = int((sm.now - .05) * 1e9)
  model.timestampEof = ts
  meta = NS(frame_id=42, timestamp_eof=ts, timestamp_sof=ts)
  monkeypatch.setattr(policy, 'time', NS(monotonic=lambda: sm.now))
  policy.publish({'_parallax': (2, -.6, .001, False)}, model.action, 3, sm, meta, meta, True, sm.now - .03)
  action = candidate(sm, cs, True, sm.now, params)
  assert action.parallaxMode == 3
  assert action.parallaxAcceleration == pytest.approx(-.6)
  assert action.parallaxCurvature == pytest.approx(.001)
  assert candidate(sm, cs, False, sm.now, params) is None
  assert candidate(sm, cs, True, sm.now, NS(get_int=lambda _: 2)) is None
  assert candidate(sm, cs, True, sm.now + .3, params) is None
  sm['carrotMan'].xDistToTurn = 0
  assert not sm.step()
  assert candidate(sm, cs, True, sm.now, params) is None
  assert not policy.eligible(3, sm, meta, meta, True, sm.now)


def test_boot_off_then_ready_only_on_lfa():
  sm = Scene()
  sm.auto = ParallaxAuto()
  cs = sm['carState']
  sm['carrotMan'].xDistToTurn = 30
  for _ in range(20):
    assert sm.step() == OFF
  sm.auto.toggle_pause()
  sm['carControl'].enabled = False
  assert sm.auto.state(cs, sm, sm.now, True) == READY
  assert not cs.carrotCruise and not cs.activateCruise
  sm['carControl'].enabled = True
  sm.enter()
  sm.auto.toggle_pause()
  assert sm.step() == OFF
  sm.auto.toggle_pause()
  sm['carrotMan'].xDistToTurn = 500
  sm.step()
  assert sm.auto.state(cs, sm, sm.now, True) == READY


def departed(red=True, confirmed=True):
  sm = Scene()
  p, cs = sm['longitudinalPlan'], sm['carState']
  cs.vEgo, cs.standstill = -.00001, True
  p.trafficState, p.xState, p.shouldStop = 1, 5, True
  p.signalObservationColor, p.signalAssistAction = (1, 1) if red else (0, 0)
  sm.enter()
  p.trafficState, p.xState = 2, 2
  p.signalObservationColor, p.signalAssistAction = 2, 3 if confirmed else 0
  assert not sm.step()
  p.shouldStop = False
  for _ in range(12):
    assert not sm.step()
  cs.standstill, cs.vEgo = False, 1.
  assert not sm.step()
  p.signalAssistAction = 0
  cs.vEgo = 6.
  return sm


@pytest.mark.parametrize('red,confirmed', [(False, False), (False, True), (True, False)])
def test_green_or_motion_alone_never_select_crossing(red, confirmed):
  sm = departed(red, confirmed)
  assert not any(sm.step() for _ in range(50))


@pytest.mark.parametrize('speed,angle,expected', [(6., 0., 35 / 6 + .5), (2., 0., 9.), (12., 17., 65 / 12)])
def test_crossing_bounds_and_no_reentry(speed, angle, expected):
  sm = departed()
  sm['carState'].vEgo, sm['carState'].steeringAngleDeg = speed, angle
  start = sm.now + .05
  for _ in range(6):
    sm.step()
  assert sm.step() == CROSSING
  for _ in range(190):
    if not sm.step():
      break
  assert expected - .01 <= sm.now - start < expected + .11
  assert not any(sm.step() for _ in range(10))


@pytest.mark.parametrize('block', ['gasPressed', 'brakePressed', 'leftBlinker', 'steeringPressed', 'softHoldActive',
                                    'latActive', 'fcw', 'hasLead', 'shouldStop', 'signalDetectionSuspended',
                                    'signalAssistAction', 'radarState', 'livePose', 'modelV2', 'lfa', 'gap'])
def test_crossing_exit(block):
  sm = departed()
  for _ in range(6):
    sm.step()
  assert sm.step() == CROSSING
  if block == 'gap':
    sm.now += .3
  elif block == 'lfa':
    sm.auto.toggle_pause()
  elif block == 'latActive':
    sm['carControl'].latActive = False
  elif block in ('fcw', 'hasLead', 'shouldStop', 'signalDetectionSuspended', 'signalAssistAction'):
    setattr(sm['longitudinalPlan'], block, 1 if block == 'signalAssistAction' else True)
  elif block not in sm:
    setattr(sm['carState'], block, 1 if block == 'softHoldActive' else True)
  assert sm.step(block) != CROSSING
  assert sm.step() != CROSSING


def approach(stationary=False):
  sm = Scene()
  sm['modelV2'].velocity = {'t': [0., 2., 4., 6.], 'x': [15., 14., 13., 11.]}
  sm['carrotMan'].vTurnSpeed = -50
  if stationary:
    sm['radarState'].leadOne = {'status': True, 'radar': True, 'vLead': .2, 'vRel': -14.8,
                                'radarTrackId': 42, 'dRel': 70.}
  return sm


@pytest.mark.parametrize('stationary', [True, False])
def test_braking_requires_sustained_forecast_and_confirmation(stationary):
  sm = approach(stationary)
  assert not any(sm.step() for _ in range(10))
  sm.step()
  assert sm.step() == (STOPPED_LEAD if stationary else CURVE)
  if stationary:
    sm['radarState'].leadOne.radarTrackId = 43
  else:
    sm['carrotMan'].vTurnSpeed = 250
  assert not sm.step()
  assert not sm.step('modelV2')


@pytest.mark.parametrize('block', ['speed', 'far', 'radar', 'stale', 'mixed', 'nan', 'time', 'missing', 'moving', 'blinker'])
def test_approach_bad_inputs(block):
  sm = approach(True)
  lead, v = sm['radarState'].leadOne, sm['modelV2'].velocity
  if block == 'speed':
    v.x = [15.] * 4
  elif block == 'far':
    lead.dRel = 81.
  elif block == 'radar':
    lead.radar = False
  elif block == 'mixed':
    sm['longitudinalPlan'].signalObservationColor = 3
  elif block == 'nan':
    v.x[2] = math.nan
  elif block == 'time':
    v.t[2] = 2.
  elif block == 'missing':
    v.t = []
  elif block == 'moving':
    lead.vLead = 5.
  elif block == 'blinker':
    sm['carState'].leftBlinker = True
  assert not any(sm.step('radarState' if block == 'stale' else None) for _ in range(22))


@pytest.mark.parametrize('section', [SECTION, CROSSING, CURVE, STOPPED_LEAD, READY, OFF])
def test_selected_axes_and_late_replies(monkeypatch, section):
  sm = Scene()
  sm.step()
  cs, model = sm['carState'], sm['modelV2']
  cs.parallaxAutoState = section
  ts = int((sm.now - .05) * 1e9)
  model.timestampEof = ts
  meta = NS(frame_id=42, timestamp_eof=ts, timestamp_sof=ts)
  monkeypatch.setattr(policy, 'time', NS(monotonic=lambda: sm.now))
  wire = policy.request(3, sm, meta, meta, True, sm.now)[0]
  steer = section in (SECTION, CROSSING)
  assert wire == (2 if steer else READY if section == READY else 0 if section == OFF else 1)
  policy.publish({'_parallax': (1 if wire == 2 else 2, -.6, 0., 0)}, model.action, 3, sm, meta, meta, True, sm.now)
  assert model.action.parallaxMode == 0
  policy.publish({'_parallax': (wire, -.6, .002 if steer else 0., 1)}, model.action, 3, sm, meta, meta, True, sm.now)
  params = NS(get_int=lambda _: 3)
  action = candidate(sm, cs, True, sm.now, params)
  if wire in (0, READY):
    assert not model.action.parallaxMode and not model.action.parallaxAcceleration
    assert action is None
    return
  assert action.parallaxSection == section
  assert uses_steering(action) == steer
  assert action.parallaxShouldStop == steer
  if not steer:
    assert longitudinal_targets(action, 15., -.2, 14., False) == (-.2, 14., False)
    sm['longitudinalPlan'].aTarget = -1.
    assert candidate(sm, cs, True, sm.now, params) is None
    sm['longitudinalPlan'].aTarget = 0.
  cs.parallaxAutoState = SECTION if section != SECTION else CURVE
  assert candidate(sm, cs, True, sm.now, params) is None


def test_turn_has_priority_over_signal_and_loses_steering_on_signal_only():
  sm = Scene()
  p = sm['longitudinalPlan']
  p.trafficState, p.xState = 1, 3
  sm.enter()
  assert sm.step() == SECTION_LONG
  sm['carrotMan'].xDistToTurn = 50
  assert sm.step() == SECTION
  assert sm.step(stale='carrotMan') == SECTION_LONG
  sm['carState'].brakePressed = True
  assert not sm.step()
