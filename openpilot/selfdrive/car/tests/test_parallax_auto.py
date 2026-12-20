import math
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car.parallax_auto import OFF, READY, SECTION, ParallaxAuto
from openpilot.selfdrive.controls.lib.carrot_cruise import candidate
from openpilot.selfdrive.modeld.parallax import policy


class Scene(dict):
  def __init__(self, armed=True):
    super().__init__(carControl=car.CarControl(enabled=True, longActive=True, latActive=True),
                     carState=car.CarState(canValid=True, gearShifter='drive', vEgo=15.),
                     livePose=log.LivePose(inputsOK=True, sensorsOK=True, posenetOK=True,
                                           angularVelocityDevice={'valid': True, 'z': 0.}),
                     longitudinalPlan=log.LongitudinalPlan(trafficState=0, xState=1),
                     carrotMan=NS(externalRouteActive=True, vehicleNaviAtcActive=False,
                                  atcType='turn left', xTurnInfo=1, xDistToTurn=200),
                     modelV2=log.ModelDataV2(), controlsState=NS(curvature=0.), liveCalibration=None)
    self.valid = dict.fromkeys(self, True)
    self.alive = dict(self.valid)
    self.seen = dict(self.valid)
    self.auto = ParallaxAuto()
    if armed:
      self.auto.toggle_pause()
    self.now = 10.

  def step(self, stale=None, *, published=False):
    self.now += .05
    self.logMonoTime = {key: int((self.now - (1 if key == stale else 0)) * 1e9) for key in self}
    self.recv_time = dict.fromkeys(self, self.now)
    cs = self['carState']
    select = self.auto.state if published else self.auto.update
    cs.parallaxAutoState = select(cs, self, self.now)
    assert cs.activateCruise == cs.carrotCruise == 0
    return cs.parallaxAutoState

  def enter(self):
    assert not self.step()
    for _ in range(5):
      self.step()
    assert self.auto.active


@pytest.mark.parametrize('trigger', ['signal', 'turn'])
def test_lfa_ready_cycle_and_reboot(trigger):
  sm = Scene(armed=False)
  cs, cc, nav, plan = sm['carState'], sm['carControl'], sm['carrotMan'], sm['longitudinalPlan']
  if trigger == 'turn':
    nav.xDistToTurn = 45
  else:
    plan.trafficState, plan.xState = 1, 3
  for _ in range(12):
    assert sm.step(published=True) == OFF
    assert not policy.engaged(cs, 3)

  cc.enabled = cc.longActive = False
  sm.auto.toggle_pause()
  for _ in range(10):
    assert sm.step(published=True) == READY
    assert not policy.engaged(cs, 3)
  cc.enabled = cc.longActive = True
  assert sm.step(published=True) == READY
  for _ in range(5):
    sm.step(published=True)
  assert cs.parallaxAutoState == SECTION and policy.engaged(cs, 3)
  assert sm.step('longitudinalPlan', published=True) == READY
  assert not policy.engaged(cs, 3)
  for _ in range(6):
    sm.step(published=True)
  assert cs.parallaxAutoState == SECTION
  nav.xDistToTurn, plan.trafficState = 200, 0
  assert sm.step(published=True) == READY
  sm.auto.toggle_pause()
  assert sm.step(published=True) == OFF
  sm.auto.toggle_pause()
  assert sm.step(published=True) == READY
  sm.auto = ParallaxAuto()
  assert sm.step(published=True) == OFF


def test_lfa_off_blocks_previous_model_reply():
  sm = Scene()
  sm['carrotMan'].xDistToTurn = 60
  sm.enter()
  cs, model = sm['carState'], sm['modelV2']
  model.timestampEof = int((sm.now - .03) * 1e9)
  model.action.parallaxMode = 3
  params = NS(get_int=lambda _: 3)
  assert candidate(sm, cs, True, sm.now, params) is not None
  sm.auto.toggle_pause()
  assert sm.step(published=True) == OFF
  assert candidate(sm, cs, True, sm.now, params) is None
  sm.auto.toggle_pause()
  assert sm.step(published=True) == READY
  assert candidate(sm, cs, True, sm.now, params) is None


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
  plan.xState = 5
  assert sm.step() == 1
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
