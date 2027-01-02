import math
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car.parallax_trial import CROSSING, CROSSING_LONG, CURVE, OFF, READY, SECTION, SECTION_LONG, STOPPED_LEAD, ParallaxAuto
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


@pytest.mark.parametrize('mode', [-1, 0, 1, 2, 3])
@pytest.mark.parametrize('manual', [False, True])
def test_mode3_axis_selection(mode, manual):
  sm = Scene()
  cs = sm['carState']
  sm.auto = ParallaxAuto(mode)
  sm.auto.tap(sm.now)
  if not manual:
    sm['carrotMan'].xDistToTurn = 30
  for _ in range(12):
    sm.step()
  if manual:
    sm.auto.tap(sm.now)
    for _ in range(12):
      sm.step()
  selected = sm.auto.state(cs, sm, sm.now, True)
  steering = mode == 2 or (mode == 1 and manual)
  assert selected == (SECTION if steering else SECTION_LONG)
  cs.parallaxAutoState = selected
  assert policy.wire_mode(cs, 3) == (2 if steering else 1)
  sm.auto.tap(sm.now)
  assert sm.auto.state(cs, sm, sm.now, True) == READY
  sm.auto.tap(sm.now + .1)
  assert sm.auto.state(cs, sm, sm.now + .1, True) == OFF


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_mode3_crossing_preserves_tracking_and_braking_only(mode):
  sm = Scene()
  auto = ParallaxAuto(mode)
  auto.crossing.track = 42
  for section in (CROSSING, CURVE, STOPPED_LEAD):
    auto.update = lambda *_, value=section: value
    state = auto.state(sm['carState'], sm, sm.now, True)
    if section == CROSSING:
      assert state == (CROSSING if mode == 2 else CROSSING_LONG)
      assert auto.crossing_track(state) == 42
    else:
      assert state == section and auto.crossing_track(state) == -1


def test_lfa_off_ready_continuous_ready_off():
  sm = Scene()
  sm.auto = ParallaxAuto()
  sm.auto.tap(sm.now)
  assert not any(sm.step() for _ in range(12))
  assert not sm.auto.paused
  sm.auto.tap(sm.now)
  assert not any(sm.step() for _ in range(6))
  assert all(sm.step() == SECTION for _ in range(35))
  assert sm.auto.manual
  sm.auto.tap(sm.now)
  assert not sm.step() and not sm.auto.manual
  sm.auto.tap(sm.now)
  assert sm.step() == OFF
  assert all(sm.step() == OFF for _ in range(15))


@pytest.mark.parametrize('start', ['off', 'ready', 'automatic', 'manual'])
def test_lfa_double_tap_no_intermediate_request(start):
  sm = Scene()
  if start == 'off':
    sm.auto.toggle_pause()
  elif start == 'automatic':
    sm['carrotMan'].xDistToTurn = 30
    sm.enter()
  elif start == 'manual':
    sm.auto.tap(sm.now)
    for _ in range(12):
      sm.step()
    assert sm.auto.manual
  sm['carrotMan'].xDistToTurn = 30
  sm.auto.tap(sm.now)
  assert not any(sm.step() for _ in range(6))
  sm.auto.lfa_down(sm.now)
  assert not any(sm.step() for _ in range(4))
  sm.auto.tap(sm.now)
  assert all(sm.step() == OFF for _ in range(12))


def test_lfa_return_to_ready_skips_current_turn_then_rearms():
  sm = Scene()
  sm['carrotMan'].xDistToTurn = 30
  sm.enter()
  sm.auto.tap(sm.now)
  assert not any(sm.step() for _ in range(40))
  assert not sm.auto.paused
  sm['carrotMan'].xDistToTurn = 200
  assert not any(sm.step() for _ in range(24))
  sm['carrotMan'].xDistToTurn = 30
  sm.enter()
  assert sm.step() == SECTION


@pytest.mark.parametrize('pending', [True, False])
@pytest.mark.parametrize('block', ['enabled', 'longActive', 'brakePressed', 'gasPressed', 'steeringPressed',
                                   'cruiseCancelState', 'gear', 'cancel', 'fcw', 'modelV2', 'carControl', 'longitudinalPlan'])
def test_lfa_manual_request_does_not_resume_after_interruption(block, pending):
  sm = Scene()
  sm.auto.tap(sm.now)
  for _ in range(3 if pending else 12):
    sm.step()
  assert sm.auto.manual != pending
  cs, cc = sm['carState'], sm['carControl']
  if block in ('enabled', 'longActive'):
    setattr(cc, block, False)
  elif block == 'gear':
    cs.gearShifter = 'park'
  elif block == 'cancel':
    cs.buttonEvents = [{'type': 'cancel', 'pressed': True}]
  elif block == 'fcw':
    sm['longitudinalPlan'].fcw = True
  elif block not in sm:
    setattr(cs, block, True)
  assert not sm.step(stale=block)
  sm.update(Scene())
  assert not any(sm.step() for _ in range(20))
  assert not sm.auto.manual and not sm.auto.paused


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


@pytest.mark.parametrize('section', [SECTION, CROSSING, SECTION_LONG, CROSSING_LONG, CURVE, STOPPED_LEAD, READY, OFF])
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
  assert action.parallaxShouldStop == (section not in (CURVE, STOPPED_LEAD))
  if section in (SECTION_LONG, CROSSING_LONG):
    assert longitudinal_targets(action, 15., -.2, 14., False)[2]
    model.action.parallaxCurvature = .005
    assert candidate(sm, cs, True, sm.now, params) is None
    model.action.parallaxCurvature = 0.
  if section in (CURVE, STOPPED_LEAD):
    assert longitudinal_targets(action, 15., -.2, 14., False) == (-.2, 14., False)
    sm['longitudinalPlan'].aTarget = -1.
    assert candidate(sm, cs, True, sm.now, params) is None
    sm['longitudinalPlan'].aTarget = 0.
  cs.parallaxAutoState = SECTION if section != SECTION else CURVE
  assert candidate(sm, cs, True, sm.now, params) is None


def queued_at_light():
  sm = Scene()
  cs, plan = sm['carState'], sm['longitudinalPlan']
  cs.vEgo, cs.standstill = 0., True
  sm['carControl'].latActive = False
  sm['radarState'].leadOne = {'status': True, 'radar': True, 'radarTrackId': 0, 'dRel': 4.}
  plan.hasLead, plan.xState, plan.shouldStop = True, 0, True
  plan.trafficState, plan.signalObservationColor = 1, 1
  # While stopped behind a lead there is no signal departure action.
  assert not any(sm.step() for _ in range(8))
  return sm


def follow_green(sm, confirmed=True):
  plan = sm['longitudinalPlan']
  plan.trafficState, plan.signalObservationColor, plan.signalFollowGreen = 2, 2, confirmed
  assert not any(sm.step() for _ in range(6))
  lead = sm['radarState'].leadOne
  lead.vLead, lead.vRel, lead.dRel = 3., 3., 6.
  assert not any(sm.step() for _ in range(9))
  sm['carControl'].latActive = True
  sm['carState'].standstill, sm['carState'].vEgo = False, 3.
  lead.vRel, lead.dRel = 0., 8.
  plan.shouldStop, plan.signalFollowGreen = False, False


def test_lead_alone_or_raw_green_never_starts_assistance():
  sm = queued_at_light()
  follow_green(sm, False)
  assert not any(sm.step() for _ in range(40))
  sm = queued_at_light()
  sm['radarState'].leadOne.radarTrackId = 22
  follow_green(sm)
  assert not any(sm.step() for _ in range(40))


@pytest.mark.parametrize('block', ['gasPressed', 'brakePressed', 'steeringPressed', 'leftBlinker', 'rightBlinker',
                                    'standstill', 'fcw', 'shouldStop', 'hasLead', 'mixed', 'red', 'invalid', 'swap',
                                    'cutOut', 'closing', 'braking', 'stopped', 'gap', 'stale', 'drop', 'lat', 'turn',
                                    'cancel', 'suspended', 'lfa', 'nan', 'vision'])
def test_lead_crossing_aborts_without_rearming(block):
  sm = queued_at_light()
  follow_green(sm)
  for _ in range(8):
    sm.step()
  assert sm.step() == CROSSING
  assert sm.auto.crossing_track(CROSSING) == 0 and sm.auto.crossing_track(READY) == -1
  lead, plan = sm['radarState'].leadOne, sm['longitudinalPlan']
  if block in ('fcw', 'shouldStop', 'hasLead'):
    setattr(plan, block, block != 'hasLead')
  elif block in ('mixed', 'red'):
    plan.signalObservationColor = 3 if block == 'mixed' else 1
  elif block == 'invalid':
    sm.valid['radarState'] = False
  elif block == 'swap':
    lead.radarTrackId = 1
  elif block == 'cutOut':
    lead.cutOutConfidence = .5
  elif block == 'closing':
    lead.vRel = -2.
  elif block == 'braking':
    lead.aLeadK = -3.
  elif block == 'stopped':
    lead.vLead = 0.
  elif block == 'gap':
    lead.dRel = 3.
  elif block == 'nan':
    lead.vLead = math.nan
  elif block == 'vision':
    lead.radar = False
  elif block == 'drop':
    lead.status = False
  elif block == 'lat':
    sm['carControl'].latActive = False
  elif block == 'turn':
    sm['carState'].steeringAngleDeg = 30
  elif block == 'cancel':
    sm['carState'].cruiseCancelState = True
  elif block == 'suspended':
    plan.signalDetectionSuspended = True
  elif block == 'lfa':
    sm.auto.toggle_pause()
  elif block != 'stale':
    setattr(sm['carState'], block, True)
  assert sm.step('radarState' if block == 'stale' else None) != CROSSING
  assert sm.auto.crossing.track is None
  assert sm.step() != CROSSING


def test_follow_candidate_rechecks_radar_between_card_and_controls():
  sm = queued_at_light()
  follow_green(sm)
  for _ in range(8):
    sm.step()
  cs, model = sm['carState'], sm['modelV2']
  assert cs.parallaxAutoState == CROSSING
  cs.parallaxCrossingTrackId = sm.auto.crossing_track(CROSSING)
  model.timestampEof = int(sm.now * 1e9)
  model.action.parallaxMode, model.action.parallaxSection = 3, CROSSING
  model.action.parallaxAcceleration = .8
  params = NS(get_int=lambda _: 3)
  action = candidate(sm, cs, True, sm.now, params)
  assert action is not None and uses_steering(action)
  assert longitudinal_targets(action, 3., -1., 2., True) == (-1., 2., True)
  sm['radarState'].leadOne.radarTrackId = 1
  assert candidate(sm, cs, True, sm.now, params) is None
  sm['radarState'].leadOne.radarTrackId = 0
  sm.valid['radarState'] = False
  assert candidate(sm, cs, True, sm.now, params) is None


@pytest.mark.parametrize('restore,late', [(True, False), (False, False), (False, True)])
def test_witnessed_lane_gap_waits_for_recovery_with_finite_bounds(restore, late):
  sm = queued_at_light()
  follow_green(sm)
  sm['carState'].vEgo = 6. if late else 10.
  lead = sm['radarState'].leadOne
  lead.vLead, lead.dRel = sm['carState'].vEgo, 15.
  sm['modelV2'].laneLineProbs = [.1, .25, .9, .1]
  start = sm.now
  for _ in range(220):
    state = sm.step()
    if state == CROSSING and sm.auto.crossing.distance > 47 and restore:
      sm['modelV2'].laneLineProbs = [.1, .9, .9, .1]
    if state != CROSSING and sm.now - start > .4:
      break
  expected = 5.3 if restore else 9. if late else 6.5
  assert expected <= sm.now - start < expected + .2
  assert sm.step() == 0


def confirmed_turn(kind=1):
  sm = Scene()
  nav = sm['carrotMan']
  nav.xTurnInfo, nav.xDistToTurn, nav.atcType = kind, 25, 'turn left' if kind == 1 else 'turn right'
  cs = sm['carState']
  cs.vEgo = 4.
  sm.enter()
  sign = 1 if kind == 1 else -1
  cs.steeringAngleDeg, sm['livePose'].angularVelocityDevice.z = sign * 65., -sign * .2
  for _ in range(5):
    assert sm.step() == SECTION
  assert sm.auto.exit.turning
  return sm


@pytest.mark.parametrize('kind', [1, 2])
def test_physical_turn_ignores_early_next_tbt_and_requires_both_curvature_and_wheel(kind):
  sm = confirmed_turn(kind)
  nav, cs, rotation = sm['carrotMan'], sm['carState'], sm['livePose'].angularVelocityDevice
  nav.xTurnInfo, nav.xDistToTurn, nav.atcType = 3 - kind, 22, 'turn right' if kind == 1 else 'turn left'
  sign = 1 if kind == 1 else -1
  # Wheel centered at low speed. Yaw is below 3 deg/s but curvature still exceeds .003/m.
  cs.steeringAngleDeg, rotation.z = 0., -sign * .02
  for _ in range(15):
    assert sm.step() == SECTION and sm.auto.source == kind
  cs.steeringAngleDeg, rotation.z = sign * 21., 0.
  for _ in range(15):
    assert sm.step() == SECTION and sm.auto.source == kind
  cs.steeringAngleDeg = 0.
  for _ in range(9):
    assert sm.step() == SECTION
  rotation.z = -sign * .02
  assert sm.step() == SECTION
  rotation.z = 0.
  for _ in range(10):
    assert sm.step() == SECTION
  for _ in range(2):
    sm.step()
  assert not sm.auto.active
  for _ in range(6):
    sm.step()
  assert sm.auto.active and sm.auto.source == 3 - kind


def test_finished_turn_cannot_restart_on_late_gps():
  sm = confirmed_turn()
  sm['carState'].steeringAngleDeg = sm['livePose'].angularVelocityDevice.z = 0.
  for _ in range(12):
    sm.step()
  for d in [24, 23, 12, 5, 0, 2, 4] * 4:
    sm['carrotMan'].xDistToTurn = d
    assert not sm.step()
  sm.auto.toggle_pause()
  sm.auto.toggle_pause()
  assert sm.auto.finished_turn is None


@pytest.mark.parametrize('failure', ['gasPressed', 'brakePressed', 'steeringPressed', 'livePose', 'modelV2', 'carrotMan',
                                     'fcw', 'bad_pose', 'cancel', 'opposite', 'nan_speed'])
def test_veto_during_confirmed_turn(failure):
  sm = confirmed_turn()
  if failure.endswith('Pressed'):
    setattr(sm['carState'], failure, True)
  elif failure == 'fcw':
    sm['longitudinalPlan'].fcw = True
  elif failure == 'bad_pose':
    sm['livePose'].sensorsOK = False
  elif failure == 'cancel':
    sm['carrotMan'].atcType = 'turn left canceled'
  elif failure == 'opposite':
    sm['carState'].steeringAngleDeg = -45.
  elif failure == 'nan_speed':
    sm['carState'].vEgo = math.nan
  assert not sm.step(stale=failure)
  assert sm.auto.exit is None


def test_early_confirmation_does_not_consume_exit_budget_or_restart_on_jitter():
  sm = confirmed_turn()
  for _ in range(80):
    assert sm.step() == SECTION
  nav = sm['carrotMan']
  nav.xDistToTurn = 15
  assert sm.step() == SECTION
  start = sm.now
  for i in range(165):
    nav.xDistToTurn = i % 2
    if not sm.step():
      break
  assert 7.999 <= sm.now - start <= 8.051


def test_early_confirmation_does_not_reset_total_distance():
  sm = confirmed_turn()
  sm['carState'].vEgo = 10.
  for _ in range(80):
    assert sm.step() == SECTION
  sm['carrotMan'].xDistToTurn = 0
  for _ in range(52):
    sm.step()
  assert not sm.auto.active


def test_next_instruction_at_sixteen_metres_does_not_end_confirmed_right_turn():
  sm = confirmed_turn(2)
  nav = sm['carrotMan']
  nav.xDistToTurn = 16
  assert sm.step() == SECTION
  nav.xTurnInfo, nav.atcType, nav.xDistToTurn = 1, 'turn left prepare', 998
  for _ in range(40):
    assert sm.step() == SECTION and sm.auto.source == 2
  sm['carState'].steeringAngleDeg = sm['livePose'].angularVelocityDevice.z = 0.
  for _ in range(12):
    sm.step()
  assert not sm.auto.active


def test_no_early_confirmation_from_a_single_sample():
  sm = Scene()
  nav = sm['carrotMan']
  nav.xDistToTurn = 16
  sm.enter()
  sm['carState'].steeringAngleDeg = 55.
  sm['livePose'].angularVelocityDevice.z = -.2
  assert sm.step() == SECTION
  nav.xTurnInfo, nav.atcType, nav.xDistToTurn = 2, 'turn right prepare', 998
  assert not sm.step()


def test_frozen_tbt_has_an_approach_deadline():
  sm = confirmed_turn()
  for _ in range(162):
    sm.step()
  assert not sm.auto.active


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


def test_manual_section_not_reclassified_by_signal():
  sm = Scene()
  sm.auto.steering_mode = 2
  sm['longitudinalPlan'].trafficState, sm['longitudinalPlan'].xState = 1, 3
  sm.enter()
  sm.auto.manual = True
  assert sm.step() == SECTION
  sm.auto.manual = False
  assert sm.step() == SECTION_LONG


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_signal_only_rejects_late_turn_and_preserves_braking(monkeypatch, mode):
  from openpilot.selfdrive.controls.lib.parallax_steering import ParallaxSteering
  sm = Scene()
  sm.auto = ParallaxAuto(mode)
  sm.auto.toggle_pause()
  plan, cs, model = sm['longitudinalPlan'], sm['carState'], sm['modelV2']
  plan.trafficState, plan.xState = 1, 3
  sm.enter()
  cs.parallaxAutoState = sm.auto.state(cs, sm, sm.now, True)
  assert cs.parallaxAutoState == SECTION_LONG
  model.timestampEof = int((sm.now - .05) * 1e9)
  meta = NS(frame_id=42, timestamp_eof=model.timestampEof, timestamp_sof=model.timestampEof)
  params = NS(get_int=lambda _: 3)
  monkeypatch.setattr(policy, 'time', NS(monotonic=lambda: sm.now))
  assert policy.request(3, sm, meta, meta, True, sm.now)[0] == 1
  for reply in [(2, -.6, .001, 1), (1, -.6, .001, 1)]:
    policy.publish({'_parallax': reply}, model.action, 3, sm, meta, meta, True, sm.now)
    assert candidate(sm, cs, True, sm.now, params) is None
  policy.publish({'_parallax': (1, -.6, 0., 1)}, model.action, 3, sm, meta, meta, True, sm.now)
  action = candidate(sm, cs, True, sm.now, params)
  assert action is not None and action.parallaxShouldStop
  selector = ParallaxSteering()
  selector.active = True
  assert not selector.select(sm.now, cs, model.meta, action, True)
  assert not selector.active
  assert longitudinal_targets(action, 15., -1., 14., False) == (-1., 14., True)
  assert longitudinal_targets(action, 15., 0., 15., False)[0] == pytest.approx(-.6)
  for key in ('gasPressed', 'brakePressed', 'steeringPressed'):
    setattr(cs, key, True)
    assert candidate(sm, cs, True, sm.now, params) is None
    setattr(cs, key, False)
  cs.parallaxAutoState = SECTION
  assert candidate(sm, cs, True, sm.now, params) is None
