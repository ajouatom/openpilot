import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import signal_model_course as course
from openpilot.selfdrive.carrot.signal_stop_prepare import PrepareAccel
from openpilot.selfdrive.carrot.tests.test_signal_model_shadow import Inputs, mismatch


@pytest.mark.parametrize('fingerprint', ['HYUNDAI_IONIQ_5_PE', 'TOYOTA_RAV4', 'TESLA_MODEL_3', 'OTHER'])
def test_vehicle_capability_independent_of_fingerprint(fingerprint):
  from openpilot.cereal import car
  cp = car.CarParams.new_message(carFingerprint=fingerprint, openpilotLongitudinalControl=True)
  assert isinstance(course.CourseSession.for_vehicle(cp, None, None), course.CourseSession)
  for field, value in [('openpilotLongitudinalControl', False), ('passive', True), ('notCar', True)]:
    setattr(cp, field, value)
    assert course.CourseSession.for_vehicle(cp, None, None) is None
    setattr(cp, field, not value)


@pytest.fixture
def rig():
  path = Path(__file__).parents[2] / 'controls/lib/longitudinal_planner.py'
  method = next(n for n in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
                if isinstance(n, ast.FunctionDef) and n.name == 'apply_signal_stop_prepare')
  ns = {}
  exec(compile(ast.Module([method], type_ignores=[]), str(path), 'exec'), ns)
  sm = Inputs()
  c, cs = sm.carrot, sm['carState']
  sm['modelV2'].position.y[-1] = -10.
  sm['controlsState'] = NS(forceDecel=False)
  sm['selfdriveState'] = NS(enabled=False, experimentalMode=False)
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = sm.valid.copy()
  c.user_stop_distance, c.traffic_starting_count, c.soft_hold_active = -1., 0, 0
  c.prepare_decision.active = False
  cs.aEgo, cs.steeringAngleDeg = 0., 0.
  events = []
  params = NS(enabled=True)
  params.get_bool = lambda name: name == 'ModelVSignalDecel' and params.enabled
  session = course.CourseSession(params, lambda event, **kw: events.append(kw))
  planner = NS(dt=.05, _signal_prepare_time=None, _signal_prepare_previous=None, _signal_prepare_accel=PrepareAccel(),
               _model_course=session, fcw=False, mpc=NS(mode='acc', source='cruise', solution_status=0), output_should_stop=False)

  def step(park=False, target=0., dt=.05, camera=True, reset=False):
    sm.clock += dt
    cs.gearShifter = 'park' if park else 'drive'
    cs.standstill, cs.vEgo = park, 0. if park else 20.
    sm['carControl'].longActive = sm['selfdriveState'].enabled = not park
    sm.recv_time = dict.fromkeys(sm, sm.clock)
    sm.logMonoTime = {'modelV2': round(sm.clock*1e9)}
    sm['modelV2'].frameId += 1
    if camera:
      c._prepare_runtime.course_observation = {'timestamp': sm.clock-.12, 'session': 'test', 'frame_id': sm['modelV2'].frameId,
        'tracks': [{'state': 'red', 'age': 0., 'observations': 6, 'box': [620, 250, 670, 265], 'evidence': {'raw': 'red'}}]}
    planner.output_a_target, planner.a_desired = target, target
    planner.output_v_target_now, planner.output_j_target_now = cs.vEgo, 0.
    planner.coasting_target = 0.
    ns['apply_signal_stop_prepare'](planner, sm, c, park or reset, now=sm.clock+.01)
    assert planner.output_a_target <= target
    return planner.output_a_target

  return NS(step=step, sm=sm, c=c, cs=cs, params=params, session=session, planner=planner, events=events)


def activate(r):
  for _ in range(11):
    assert r.step() == 0.
  assert r.step() == pytest.approx(-.0125)
  assert r.planner._model_course_active and r.events[-1]['phase'] == 'start'


def test_switch_can_be_enabled_without_park_and_disabled_during_trial(rig):
  r = rig
  r.params.enabled = False
  for _ in range(50):
    assert r.step(target=.23) == .23
  assert not r.events
  r.params.enabled = True
  assert min(r.step() for _ in range(45)) < 0
  r.params.enabled = False
  assert r.step() == 0
  assert not r.planner._model_course_active and r.events[-1]['reason'] == 'off'


def test_rearm_requires_cooldown_and_green(rig):
  activate(rig)
  rig.c.signal_observation_color = 2
  assert rig.step() == 0
  rig.c.signal_observation_color = 1
  assert all(rig.step() == 0 for _ in range(220))
  rig.c.signal_observation_color = 2
  assert rig.step() == 0
  rig.c.signal_observation_color = 1
  assert min(rig.step() for _ in range(12)) < 0


def test_one_bounded_run_preserves_stronger_braking_and_never_stops(rig):
  r = rig
  activate(r)
  assert r.planner.output_v_target_now < r.cs.vEgo and r.planner.output_j_target_now < 0
  assert r.step(target=-1.7) == -1.7
  assert r.step(target=.8) >= .3
  results = [r.step() for _ in range(64)]
  assert min(results) == -.5 and results[-1] == 0
  assert r.events[-1]['reason'] == 'time_limit'
  assert not r.planner.output_should_stop and not r.c.prepare_control_active
  assert all(r.step() == 0 for _ in range(30))


@pytest.mark.parametrize('fault', ['brake', 'gas', 'lead', 'recovery', 'straight_green', 'lane_change', 'invalid',
                                   'stale_camera', 'green_camera', 'session', 'gap', 'repeat', 'force_decel', 'steering',
                                   'handover', 'fcw', 'solver', 'stop', 'park', 'mode', 'reset', 'params_error', 'malformed'])
def test_exits_without_rearming(rig, fault):
  r = rig
  activate(r)
  args = {}
  if fault == 'brake':
    r.cs.brakePressed = True
  elif fault == 'gas':
    r.cs.gasPressed = True
  elif fault == 'lead':
    r.sm['radarState'].leadOne = NS(status=True, dRel=40)
  elif fault == 'recovery':
    mismatch(r.sm, 0., 0.)
  elif fault == 'straight_green':
    r.c.signal_observation_color = 2
  elif fault == 'lane_change':
    r.cs.rightBlinker = True
  elif fault == 'invalid':
    r.sm.valid['radarState'] = False
  elif fault in ('stale_camera', 'green_camera', 'session'):
    args['camera'] = False
    obs = r.c._prepare_runtime.course_observation
    if fault == 'stale_camera':
      obs['timestamp'] -= 1
    elif fault == 'green_camera':
      obs['tracks'][0]['evidence']['raw'] = 'green'
    else:
      obs['session'] = 'new'
  elif fault == 'gap':
    args['dt'] = .2
  elif fault == 'repeat':
    args['dt'] = 0.
  elif fault == 'force_decel':
    r.sm['controlsState'].forceDecel = True
  elif fault == 'steering':
    r.cs.steeringAngleDeg = 55.
  elif fault == 'handover':
    r.c.xState.name = 'e2eStop'
  elif fault == 'fcw':
    r.planner.fcw = True
  elif fault == 'solver':
    r.planner.mpc.solution_status = 1
  elif fault == 'stop':
    r.planner.output_should_stop = True
  elif fault == 'park':
    args['park'] = True
  elif fault == 'mode':
    r.c._prepare_runtime.mode = 1
  elif fault == 'reset':
    args['reset'] = True
  elif fault == 'params_error':
    r.params.get_bool = lambda key: 1/0
  elif fault == 'malformed':
    args['camera'] = False
    r.c._prepare_runtime.course_observation['tracks'] = [None]
  assert r.step(**args) == 0
  assert not r.planner._model_course_active and r.session.run is None


def test_no_display_only_or_straight_entry(rig):
  r = rig
  r.step(park=True)
  r.c._prepare_runtime.course_observation = None
  assert all(r.step(camera=False) == 0 for _ in range(30))
  r.sm['modelV2'].position.y[-1] = 0.
  assert all(r.step() == 0 for _ in range(30))
  assert not r.events


def test_brief_mismatch_cannot_override_hard_veto(rig):
  activate(rig)
  mismatch(rig.sm)
  assert rig.step() < 0
  rig.c.signal_observation_color = 0
  assert rig.step() == 0
  assert rig.session.run is None


def test_normal_prepare_owns_handover_without_stacking_caps(rig):
  activate(rig)
  rig.c.prepare_control_active = rig.c.prepare_decision.active = True
  assert rig.step() == pytest.approx(-.025)
  assert not rig.planner._model_course_active and rig.session.run is None
  assert rig.events[-1]['reason'] == 'planner'


@pytest.mark.parametrize('field', ['active', 'warn', 'fault'])
def test_vehicle_traffic_control_has_priority(rig, field):
  rig.planner.tesla_traffic_decision = NS(active=False, warn=False, fault=False)
  activate(rig)
  setattr(rig.planner.tesla_traffic_decision, field, True)
  assert rig.step() == 0.
  assert not rig.planner._model_course_active and rig.session.run is None


def test_yaw_only_entry_and_temporary_speed_mismatch_expiry(rig):
  rig.sm['modelV2'].position.y[-1] = 0.
  rig.c._prepare_runtime.yaw_deg_s = -1.6
  activate(rig)
  mismatch(rig.sm)
  assert all(rig.step() < 0 for _ in range(5))
  assert rig.step() == 0 and rig.events[-1]['reason'] == 'speed_mismatch'


@pytest.mark.parametrize('mode', [0, 3])
def test_no_entry_without_valid_detection_mode(rig, mode):
  rig.c.trafficLightDetectMode = mode
  assert all(rig.step() == 0 for _ in range(30))
  assert not rig.events
