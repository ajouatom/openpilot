import ast
import math
import struct
from copy import copy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.stop_go_params import DEFAULT_STRENGTH
from openpilot.selfdrive.controls.lib import lead_close_brake
from openpilot.selfdrive.controls.lib.longitudinal_gap_recovery import (
  LeadGapState, advance_headroom, distance_recovery_weight, gap_reference, displayed_follow_distance,
)
from openpilot.selfdrive.controls.lib.longitudinal_braking_gap import LeadComfortState, braking_gap_reference, comfort_path_has_reserve


def load_mpc_update(path):
  """Run production wiring with a recording solver; this is not a solver test."""
  from openpilot.selfdrive.controls.lib import longitudinal_preview as preview
  from openpilot.selfdrive.carrot.traffic_stop import get_traffic_stop_distance_adjust, get_traffic_stop_obstacle_distance
  from openpilot.selfdrive.carrot.radar_motion.lane_change_gap import LaneChangeGapPlan
  from openpilot.selfdrive.controls.lib.longitudinal_cutout import cutout_obstacle_relief

  class RecordingSolver:
    def __init__(self, *args): self.weights = {}
    def reset(self): pass
    def set(self, *args): pass
    def cost_set(self, i, key, value): self.weights[i, key] = np.copy(value)
    def constraints_set(self, *args): pass

  ns = {'np': np, 'math': math, 'struct': struct, 'log': SimpleNamespace(LongitudinalPersonality=SimpleNamespace(standard=1, aggressive=0)),
            'DEFAULT_STRENGTH': DEFAULT_STRENGTH, 'lead_close_brake': lead_close_brake,
            'DT_MDL': .05, 'N': 12, 'COMFORT_BRAKE': 2.5, 'STOP_DISTANCE': 6., 'ACCEL_MIN': -3.5, 'LEAD_ACCEL_TAU': 1.5,
            'MODEL_NAME': 'long', 'ACADOS_SOLVER_TYPE': 'SQP_RTI', 'COST_DIM': 6, 'COST_E_DIM': 5, 'X_DIM': 3, 'PARAM_DIM': 8,
            'A_CHANGE_COST': 200., 'A_CHANGE_COST_STARTING': 10., 'LEAD_DANGER_FACTOR': .8, 'LIMIT_COST': 1e6,
            'DANGER_ZONE_COST': 100., 'CRASH_DISTANCE': .25, 'X_EGO_OBSTACLE_COST': 5., 'X_EGO_COST': 0.,
            'V_EGO_COST': 0., 'A_EGO_COST': 0., 'SOURCES': ['lead0','lead1','cruise','e2e'],
            'AcadosOcpSolverCython': RecordingSolver, 'LEAD_ACCEL_MIN_TRACK_FRAMES': 3,
            'LeadAccelResponseState': preview.LeadAccelResponseState, 'get_lead_accel_mpc_request': preview.get_lead_accel_mpc_request,
            'LeadGapState': LeadGapState, 'gap_reference': gap_reference, 'displayed_follow_distance': displayed_follow_distance,
            'LeadComfortState': LeadComfortState, 'braking_gap_reference': braking_gap_reference,
            'comfort_path_has_reserve': comfort_path_has_reserve,
            'get_traffic_stop_distance_adjust': get_traffic_stop_distance_adjust,
            'get_traffic_stop_obstacle_distance': get_traffic_stop_obstacle_distance,
            'LaneChangeGapPlan': LaneChangeGapPlan, 'cutout_obstacle_relief': cutout_obstacle_relief}
  ns['T_IDXS'] = 10*(np.arange(13)/12)**2
  ns['T_DIFFS'] = np.diff(ns['T_IDXS'], prepend=0.)
  ns['A_CHANGE_FACTORS'] = tuple(np.interp(t, [0., 1., 2.], [1., 1., 0.]) for t in ns['T_IDXS'][:12])
  ns['FCW_IDXS'] = ns['T_IDXS'] < 5
  ns['PRED_DANGER_IDXS'] = (ns['T_IDXS'] > .2) & (ns['T_IDXS'] < 3.)
  tree = ast.parse(path.read_text(encoding='utf-8'))
  constants = [node for node in tree.body if isinstance(node, ast.Assign)
               and any(isinstance(target, ast.Name) and target.id in ('J_EGO_COST', 'MOVING_LEAD_DANGER_MAX') for target in node.targets)]
  nodes = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and not node.name.startswith('gen_')]
  exec(compile(ast.Module(body=constants+nodes, type_ignores=[]), str(path), 'exec'), ns)
  cls = ns['LongitudinalMpc']
  cls.run = lambda self: None
  return cls


def run_update(cls, level=1, *, distance=45.15, speed=79.04/3.6, lead_speed=None,
               frames=10, status=True, radar=True, enabled=True, reset=False, lane_change=False, mode='acc', lead_index=0,
               lead_accel=0., driving_mode=3, ego_accel=0., gap_enabled=True, relative_speed=None, stop_distance=6.,
               moving_lead_enabled=True, stop_x=1000., existing=None, stop_strengths=None):
  if lead_speed is None:
    lead_speed = speed-1.96
  lead = SimpleNamespace(status=status, radar=radar, radarTrackId=49, dRel=distance, vLead=lead_speed,
                         vRel=lead_speed-speed if relative_speed is None else relative_speed,
                         aLeadK=lead_accel, aLeadTau=1.5, modelProb=1.)
  absent = SimpleNamespace(status=False, radar=False, radarTrackId=-1, vRel=0., aLeadK=0., modelProb=0.)
  rs = SimpleNamespace(leadOne=lead if lead_index == 0 else absent, leadTwo=lead if lead_index == 1 else absent)
  carrot = SimpleNamespace(leadAccelResponse=level, myDrivingMode=driving_mode, jerk_factor=1., comfort_brake=2.4, stop_distance=stop_distance,
                           mode=mode, v_cruise=30., stop_dist=stop_x, trafficStopDistanceAdjust=0., lane_change_active=lane_change,
                           get_T_FOLLOW=lambda *args, **kwargs: .65)
  mpc = existing if existing is not None else cls(mode=mode)
  mpc.set_cur_state(speed, ego_accel)
  mpc.set_accel_limits(-1.2, 2.)
  for strength in stop_strengths if stop_strengths is not None else (0,) * 20:
    carrot.stopGoAssist = 1
    carrot.stopGoStopStrength = strength
    mpc.update(carrot, reset, rs, 30., *(np.zeros(13) for _ in range(4)), lead_accel_response_enabled=enabled, lead_gap_enabled=gap_enabled and enabled,
               lead_track_frames=(frames, frames), moving_lead_enabled=moving_lead_enabled)
  return mpc


@pytest.fixture
def mpc_class():
  return load_mpc_update(Path(__file__).resolve().parents[1]/'lib/longitudinal_mpc_lib/long_mpc.py')


def test_zero_stop_strength_clears_existing_mpc_extra(mpc_class):
  scenario = {'distance': 4., 'speed': 10., 'lead_speed': 7., 'lead_accel': -1.}
  high = run_update(mpc_class, **scenario, stop_strengths=[10] * 21)
  assert high.close_extra == pytest.approx(0.6)
  assert high.t_follow > 0.65
  assert high.solver.weights[0, 'W'][0, 0] == pytest.approx(5.0 * 7.0)
  disabled = run_update(mpc_class, **scenario, stop_strengths=[10] * 21 + [0])
  assert disabled.close_extra == 0.0
  assert disabled.t_follow == 0.65
  assert disabled.solver.weights[0, 'W'][0, 0] == 5.0


def test_moving_lead_scales_only_the_danger_bound(mpc_class):
  factors = []
  for speed in (0., 3., 7., 13.):
    args = dict(distance=14., speed=14., lead_speed=speed)
    old = run_update(mpc_class, moving_lead_enabled=False, **args)
    new = run_update(mpc_class, **args)
    assert new.source == old.source == 'lead0'
    np.testing.assert_array_equal(new.params[:, [0,1,2,3,4,6,7]], old.params[:, [0,1,2,3,4,6,7]])
    np.testing.assert_array_equal(new.yref, old.yref)
    safe = 14.**2 / 4.8 + .65 * 14. + 6.
    factors.append(new.params[0,5])
    assert factors[-1] == pytest.approx(min(.90, .8 + .2 * speed**2 / 5. / safe))
  assert factors[0] == .8 and factors[-1] == .9
  assert np.all(np.diff(factors) > 0.)


@pytest.mark.parametrize('kwargs', [{'reset': True}, {'frames': 1}, {'radar': False}, {'status': False},
                                    {'lead_index': 1}, {'lane_change': True}, {'moving_lead_enabled': False},
                                    {'stop_x': 1.}, {'distance': 150.}, {'lead_speed': 0., 'lead_accel': 1.},
                                    {'relative_speed': .2}, {'relative_speed': -.1}, {'relative_speed': np.nan}])
def test_moving_lead_factor_clears_on_ineligible_update(mpc_class, kwargs):
  args = dict(distance=14., speed=14., lead_speed=12.)
  mpc = run_update(mpc_class, **args)
  assert mpc.params[0,5] > .8
  run_update(mpc_class, existing=mpc, **(args | kwargs))
  np.testing.assert_array_equal(mpc.params[:,5], .8)


def test_moving_lead_uses_measured_closing_speed(mpc_class):
  # A stuck SCC target can report 10.4 m and +0.2 m/s while planned ego
  # speed exceeds its reported speed. Do not amplify that discrepancy.
  factors = [run_update(mpc_class, speed=16., distance=10.4, lead_speed=15., relative_speed=rel).params[0,5]
             for rel in (.2, 0., -.1, -.45, -.8, -2.)]
  np.testing.assert_allclose(factors, [.8, .8, .8, .85, .9, .9])


def test_moving_lead_ends_at_predicted_stop_or_other_obstacle(mpc_class):
  args = dict(distance=12., speed=14., lead_speed=8.)
  mpc = run_update(mpc_class, stop_x=38., **args)
  assert mpc.params[0,5] > .8
  assert mpc.params[-1,5] == .8
  # Margin reporting must use the actual per-node constraints, including a
  # later node where the signal has taken priority over the physical lead.
  mpc.x_sol[:,1] = 14.
  obstacle = np.full(13, 100.)
  obstacle[6] = 20.
  mpc.update_predicted_danger_margin(SimpleNamespace(status=True), obstacle, .65, 2.4, 6.)
  assert mpc.params[6,5] == .8
  assert mpc.predicted_danger_margin == pytest.approx(20. - .8 * (14.**2 / 4.8 + .65 * 14. + 6.))
  stopped = run_update(mpc_class, distance=12., speed=14., lead_speed=2., lead_accel=-5.)
  assert stopped.params[0,5] > .8
  assert stopped.params[-1,5] == .8
  blended = run_update(mpc_class, mode='blended', **args)
  np.testing.assert_array_equal(blended.params[:,5], 1.)


@pytest.mark.parametrize('level', range(6))
@pytest.mark.parametrize('lead_index', [0, 1])
def test_shared_braking_to_standstill_never_retains_onset_distance(mpc_class, level, lead_index):
  """Gap 1, short TF: no new reference margin after slowing or while stopped.

  Fixed measured inputs exercise production wiring, not vehicle response.
  The initial gap is inside the braking-aware target, so there is no legacy
  opening-gap reservoir. Both lead slots and every response level are covered.
  """
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=49, dRel=25.,
                         vLead=19., vRel=-1., aLeadK=-1.125, aLeadTau=1.5, modelProb=1.)
  absent = SimpleNamespace(status=False, radar=False, radarTrackId=-1, vRel=0., aLeadK=0., modelProb=0.)
  radar = SimpleNamespace(leadOne=lead if lead_index == 0 else absent,
                          leadTwo=lead if lead_index == 1 else absent)
  carrot = SimpleNamespace(leadAccelResponse=level, myDrivingMode=3, jerk_factor=.5,
                           comfort_brake=2.4, stop_distance=6., mode='acc', v_cruise=30.,
                           stop_dist=1000., trafficStopDistanceAdjust=0., lane_change_active=False,
                           get_T_FOLLOW=lambda *args: .6)
  mpc = mpc_class()
  mpc.set_accel_limits(-1.2, 2.)
  for frame in range(421):
    t = frame * .05
    if t < 8.:
      speed, lead.vLead = 20. - 1.25 * t, 19. - 1.125 * t
      ego_accel, lead.aLeadK = -1.25, -1.125
      lead.dRel = 25. - t + .0625 * t**2
    else:
      speed = lead.vLead = max(0., 10. - (t - 8.))
      ego_accel = lead.aLeadK = -1. if speed > 0. else 0.
      lead.dRel = 21.
    lead.vRel = lead.vLead - speed
    mpc.set_cur_state(speed, ego_accel)
    mpc.x_sol[:, 1] = speed
    mpc.x_sol[:, 2] = ego_accel
    mpc.update(carrot, False, radar, 30., *(np.zeros(13) for _ in range(4)),
               personality=0, lead_accel_response_enabled=True, lead_gap_enabled=True,
               lead_track_frames=(20, 20), measured_a_ego=ego_accel)
    np.testing.assert_allclose(mpc.lead_gap_margins, 0., atol=1e-10)
    np.testing.assert_allclose(mpc.yref[:, 0], 0., atol=1e-10)
    assert mpc.desired_distance == pytest.approx(mpc.base_desired_distances[lead_index])
  assert mpc.desired_distance == pytest.approx(6.)


def test_braking_slack_is_resolved_without_relief_if_new_trajectory_loses_reserve(mpc_class, monkeypatch):
  solves = []
  def solve(mpc):
    solves.append((mpc.params.copy(), mpc.yref.copy()))
    mpc.x_sol[:, 0] = 10000.0  # A trial trajectory which consumes the clearance.
    mpc.x_sol[:, 1] = 20.0
  monkeypatch.setattr(mpc_class, 'run', solve)
  def trial_relief(self, **kw):
    self.relief = .5 if kw['enabled'] else 0.
    return np.full_like(kw['times'], self.relief)
  monkeypatch.setattr(LeadComfortState, 'comfort_relief', trial_relief)
  result = run_update(mpc_class, level=5, distance=40., speed=20., lead_speed=19., lead_accel=-1.)
  assert len(solves) == 40
  for trial, fallback in zip(solves[::2], solves[1::2], strict=True):
    np.testing.assert_array_equal(trial[0], fallback[0])
    assert np.any(trial[1][:,0] < fallback[1][:,0])
    np.testing.assert_array_equal(fallback[1][:,0], 0.)
  assert not result.lead_gap_margins.any()


def step(state, **kwargs):
  # Legacy dynamics fixtures stay inside the hold band. Distance-band cases
  # below explicitly use realistic 4/6 m stop gaps instead of this large gap.
  args = {'level': 0, 'track_id': 49, 'enabled': True, 'dt': .05, 'ego_speed': 10., 'lead_speed': 10.,
          'distance': 40., 'desired_distance': 20., 'base_tf': .6, 'stop_distance': 34.}
  args.update(kwargs)
  args.setdefault('relative_speed', args['lead_speed'] - args['ego_speed'])
  return state.update(**args)


@pytest.mark.parametrize('ratio,expected', [(0., 0.), (1.2, 0.), (1.35, .5), (1.5, 1.), (3., 1.)])
@pytest.mark.parametrize('ego_speed,base_tf,stop_distance', [(0., .9, 6.), (3., .9, 4.), (20., 1.2, 8.)])
def test_distance_band_uses_tf_plus_configured_stop_gap(ratio, expected, ego_speed, base_tf, stop_distance):
  distance = ratio * (ego_speed * base_tf + stop_distance)
  assert distance_recovery_weight(distance, ego_speed, base_tf, stop_distance) == pytest.approx(expected)


def test_distance_band_has_zero_endpoint_slopes_and_handles_zero_reference():
  h = 1e-5
  for boundary in (1.2, 1.5):
    left = distance_recovery_weight((boundary-h)*6., 0., .9, 6.)
    right = distance_recovery_weight((boundary+h)*6., 0., .9, 6.)
    assert abs(right-left)/(2*h) < .001
  assert distance_recovery_weight(10., 0., 0., 0.) == 1.


@pytest.mark.parametrize('lead_speed', [0., 1., 10.])
@pytest.mark.parametrize('relative_speed', [-1., 0., 1.])
def test_far_gap_releases_at_level_rate_regardless_of_speed_or_opening(lead_speed, relative_speed):
  state = LeadGapState()
  args = {'level': 3, 'ego_speed': 3., 'lead_speed': lead_speed, 'relative_speed': relative_speed,
              'distance': 20., 'desired_distance': 20., 'base_tf': .9, 'stop_distance': 6.}
  step(state, **args)
  state.extra_tf = state.recovery_tf = .8
  for _ in range(100):
    step(state, **args)
  # Level 3 has k=1/s: equal initial states release through two filter stages.
  assert state.extra_tf == pytest.approx(.8 * 6. * np.exp(-5.))
  assert state.recovery_tf == pytest.approx(.8 * np.exp(-5.))


@pytest.mark.parametrize('lead_speed,relative_speed', [(0., -1.), (1., 1.), (10., 1.)])
def test_hold_weakens_progressively_across_distance_band(lead_speed, relative_speed):
  remaining = []
  for ratio in (1.2, 1.25, 1.35, 1.45, 1.5):
    state = LeadGapState()
    distance = ratio * (3.*.9 + 6.)
    args = {'level': 3, 'ego_speed': 3., 'lead_speed': lead_speed, 'relative_speed': relative_speed,
                'distance': distance, 'desired_distance': distance, 'base_tf': .9, 'stop_distance': 6.}
    step(state, **args)
    state.extra_tf = state.recovery_tf = .8
    for _ in range(100):
      step(state, **args)
    remaining.append(state.extra_tf)
  assert remaining[0] == pytest.approx(.8)
  assert all(a > b for a, b in zip(remaining, remaining[1:], strict=False))


def test_far_opening_does_not_replenish_after_buffer_has_released():
  state = LeadGapState()
  args = {'level': 3, 'ego_speed': 3., 'lead_speed': 4., 'relative_speed': 1.,
              'distance': 20., 'desired_distance': 6., 'base_tf': .9, 'stop_distance': 6.}
  step(state, **args)
  for _ in range(400):
    step(state, **args)
  assert state.candidate > 1.
  assert state.extra_tf < 1e-6


def test_partial_distance_release_is_stable_across_planner_intervals():
  remaining = []
  for dt in (.02, .05, .1):
    state = LeadGapState()
    args = {'level': 3, 'dt': dt, 'ego_speed': 3., 'lead_speed': 0., 'relative_speed': 1.,
                'distance': 1.35*8.7, 'desired_distance': 20., 'base_tf': .9, 'stop_distance': 6.}
    step(state, **args)
    state.extra_tf = state.recovery_tf = .8
    for _ in range(round(5./dt)):
      step(state, **args)
    remaining.append(state.extra_tf)
  assert max(remaining)-min(remaining) < .002


def test_projection_crosses_distance_band_like_live_updates_without_mutating_state():
  state = LeadGapState()
  args = {'level': 3, 'ego_speed': 3., 'lead_speed': 4., 'relative_speed': 1.,
              'distance': 7., 'desired_distance': 6., 'base_tf': .9, 'stop_distance': 4.}
  step(state, **args)
  times = np.arange(101)*.05
  saved = vars(state).copy()
  margins = state.margins(level=3, times=times, ego_speeds=np.full_like(times, 3.),
                          lead_speeds=np.full_like(times, 4.), base_tf=.9, stop_distance=4.,
                          lead_distances=7.+times, desired_distances=np.full_like(times, 6.))
  assert vars(state) == saved
  expected = [margins[0]]
  for t in times[1:]:
    expected.append(3.*step(state, **dict(args, distance=7.+t)))
  np.testing.assert_allclose(margins, expected, rtol=0, atol=1e-12)
  assert margins[-1] < max(margins)*.5


@pytest.mark.parametrize('stop_distance', [-1., np.nan, np.inf])
def test_invalid_stop_gap_clears_state(stop_distance):
  state = LeadGapState()
  step(state)
  assert step(state, stop_distance=stop_distance) == 0.
  assert state.key is None


def test_close_stopped_cutin_discards_far_lead_headroom():
  state = LeadGapState()
  args = {'level': 3, 'ego_speed': 4., 'lead_speed': 5., 'relative_speed': 1.,
          'distance': 20., 'desired_distance': 10., 'base_tf': .9, 'stop_distance': 6.}
  for _ in range(20):
    step(state, **args)
  assert state.extra_tf > 0.
  # New stopped lead lies inside its ordinary braking-aware target distance.
  args.update(track_id=50, lead_speed=0., relative_speed=-4., distance=8., desired_distance=4.**2/4.8+.9*4.+6.)
  assert step(state, **args) == 0.
  assert state.extra_tf == state.recovery_tf == 0.
  times = np.arange(13)*.1
  margins = state.margins(level=3, times=times, ego_speeds=np.full_like(times, 4.),
                          lead_speeds=np.zeros_like(times), base_tf=.9, stop_distance=6.)
  np.testing.assert_array_equal(margins, 0.)


@pytest.mark.parametrize('boundary', [1.2, 1.5])
def test_small_distance_noise_cannot_reset_or_jump_applied_tf(boundary):
  state = LeadGapState()
  args = {'level': 3, 'dt': .001, 'ego_speed': 3., 'lead_speed': 0., 'relative_speed': 1.,
          'distance': boundary*8.7, 'desired_distance': 20., 'base_tf': .9, 'stop_distance': 6.}
  step(state, **args)
  state.extra_tf = state.recovery_tf = .8
  for i in range(100):
    before = state.extra_tf
    step(state, **dict(args, distance=(boundary+(-1 if i%2 else 1)*1e-5)*8.7))
    assert 0. <= state.extra_tf <= before + 1e-12
    assert before-state.extra_tf < .001


def test_half_of_excess_is_captured_once_not_replenished_by_a_large_gap():
  state = LeadGapState()
  step(state)
  assert state.extra_tf == pytest.approx(1.)
  for _ in range(100):
    step(state, distance=60.)
  assert .40 < state.extra_tf < .41
  for _ in range(1000):
    step(state, distance=60. + .1*np.sin(_))
  assert state.extra_tf < .0001


def test_matched_gap_adds_nothing_and_existing_long_tf_is_not_shortened():
  state = LeadGapState()
  assert step(state, distance=20.) == 0.
  assert step(state, track_id=50, base_tf=3.) == 0.


@pytest.mark.parametrize('speed', [0., .01, .2, 1., 30.])
def test_low_speed_capture_is_finite_and_capped(speed):
  state = LeadGapState()
  step(state, ego_speed=speed, lead_speed=0., distance=1000.)
  assert np.isfinite(state.extra_tf)
  assert state.extra_tf == pytest.approx(1.9)


def test_stopped_lead_holds_tf_but_stopping_ego_loses_distance_margin():
  state = LeadGapState()
  step(state, lead_speed=0.)
  initial = state.extra_tf
  for _ in range(500):
    step(state, ego_speed=max(0., 10.-_*0.05), lead_speed=0.)
  assert state.extra_tf == initial
  step(state, lead_speed=0.)  # Align the live speed with the horizon's first node.
  times, speeds = np.array([0., 1., 2., 3.]), np.array([10., 5., 1., 0.])
  margin = state.margins(level=0, times=times, ego_speeds=speeds, lead_speeds=np.zeros(4), base_tf=.6, stop_distance=34.)
  np.testing.assert_allclose(margin, speeds*initial)
  assert margin[-1] == 0.


def test_slow_lead_recovers_more_slowly_and_tiers_are_ordered():
  values = []
  for level in range(6):
    state = LeadGapState()
    for _ in range(101):
      step(state, level=level)
    values.append(state.extra_tf)
  assert values[0] > values[1] > values[2] > values[3] > values[4] > values[5] == 0.
  state = LeadGapState()
  for _ in range(101):
    step(state, lead_speed=1.)
  assert values[0] < state.extra_tf < 1.


def test_filter_respects_elapsed_time_at_different_planner_rates():
  values = []
  for dt in (.02, .05, .1):
    state = LeadGapState()
    step(state, dt=dt)
    for _ in range(round(5./dt)):
      step(state, dt=dt)
    values.append(state.extra_tf)
  assert max(values)-min(values) < .004


def test_opening_recaptures_after_departure_and_later_reacceleration():
  state = LeadGapState()
  step(state, ego_speed=0., lead_speed=0., distance=6., desired_distance=6.)
  for i in range(120):
    step(state, ego_speed=1., lead_speed=2., distance=6. + .05*(i+1), desired_distance=6.)
  captured = state.extra_tf
  assert captured > .3
  for _ in range(100):
    step(state, ego_speed=10., lead_speed=10., distance=12.)
  assert state.extra_tf < captured
  without_opening = copy(state)
  for i in range(160):
    step(state, ego_speed=10., lead_speed=12., distance=12. + .1*(i+1), desired_distance=6.)
    step(without_opening, ego_speed=10., lead_speed=12., distance=12., desired_distance=6.)
  assert state.extra_tf > without_opening.extra_tf + .1


def test_opening_holds_headroom_even_after_candidate_falls():
  state = LeadGapState()
  step(state, relative_speed=1., lead_speed=11.)
  initial = state.extra_tf
  for _ in range(100):
    step(state, relative_speed=1., lead_speed=11., distance=20.)
  assert state.extra_tf == initial
  times = np.array([0., 1., 2., 3.])
  margins = state.margins(level=0, times=times, ego_speeds=np.full(4, 10.), lead_speeds=np.full(4, 11.), base_tf=.6, stop_distance=34.)
  np.testing.assert_allclose(margins, initial * 10.)
  # Once the lead matches speed, the buffer releases rather than holding
  # permanently just because the actual distance is still large.
  for _ in range(120):
    step(state, relative_speed=0., lead_speed=10., distance=60.)
  assert 0.0 < state.extra_tf < initial * .5


def test_relative_speed_noise_and_single_spike_do_not_replenish():
  state = LeadGapState()
  step(state, distance=20.)
  for i in range(200):
    step(state, distance=40., relative_speed=.06*np.sin(i))
  assert state.extra_tf == 0.
  step(state, distance=40., relative_speed=.4)
  assert state.extra_tf == 0.
  for _ in range(20):
    step(state, distance=40., relative_speed=1.)
  assert state.extra_tf > 0.  # sustained opening can replenish existing headroom


def test_capture_rise_is_limited_and_a_track_change_clears_opening_filter():
  state = LeadGapState()
  step(state, distance=20.)
  for i in range(160):
    before = state.extra_tf
    step(state, distance=20. + .1*(i+1), relative_speed=2.)
    assert state.extra_tf - before <= .025 + 1e-10
  assert state.extra_tf > .1
  step(state, track_id=50, distance=20., relative_speed=-2.)
  assert state.extra_tf == 0.
  assert state.filtered_relative_speed == -2.
  for _ in range(30):
    step(state, track_id=50, distance=100., relative_speed=-2.)
  assert state.extra_tf == 0.


def test_unchanged_opening_candidate_holds_buffer_without_accumulating():
  state = LeadGapState()
  for _ in range(100):
    step(state, level=1, distance=28., relative_speed=1., lead_speed=11.)
  before = state.extra_tf
  for _ in range(80):
    step(state, level=1, distance=28., relative_speed=1., lead_speed=11.)
  assert state.extra_tf == before == pytest.approx(.4)
  assert state.recovery_tf == pytest.approx(.4)


def test_braking_distance_and_speed_changes_alone_do_not_trigger_capture():
  state = LeadGapState()
  step(state, distance=20., relative_speed=0.)
  for i in range(60):
    step(state, distance=20., desired_distance=20.-i*.1, ego_speed=10.-i*.05, relative_speed=0.)
  assert state.recovery_tf == state.extra_tf == 0.


@pytest.mark.parametrize('level', range(5))
def test_recovery_starts_with_zero_slope_and_no_overshoot(level):
  state = LeadGapState()
  step(state, level=level)
  initial = state.extra_tf
  step(state, level=level, dt=.001)
  assert 0 <= initial - state.extra_tf < 3e-6
  previous = state.extra_tf
  for _ in range(1000):
    step(state, level=level)
    assert 0 <= state.extra_tf <= previous
    previous = state.extra_tf
  assert state.extra_tf < .0001


@pytest.mark.parametrize('opening', [False, True])
@pytest.mark.parametrize('lead_speed', [0., 1., 11.])
def test_horizon_matches_updates_including_entry_and_new_capture(opening, lead_speed):
  state = LeadGapState()
  v_rel = 1. if opening else 0.
  step(state, level=1, distance=28., relative_speed=v_rel, lead_speed=lead_speed)
  times = np.arange(81)*.05
  distances = 28. + v_rel*times
  desired = np.full_like(times, 20.)
  # Includes acquisition ramp: horizon must not freeze its current strength.
  saved = vars(state).copy()
  margins = state.margins(level=1, times=times, ego_speeds=np.full_like(times, 10.),
                          lead_speeds=np.full_like(times, lead_speed), base_tf=.6,
                          lead_distances=28. + (lead_speed - 10.)*times, desired_distances=desired, stop_distance=34.)
  assert vars(state) == saved
  live = copy(state)
  expected = [margins[0]]
  for distance in distances[1:]:
    expected.append(10.*step(live, level=1, distance=distance, relative_speed=v_rel, lead_speed=lead_speed))
  np.testing.assert_allclose(margins, expected, rtol=0, atol=1e-12)


def test_candidate_jump_is_rate_limited_and_does_not_accumulate_past_cap():
  state = LeadGapState()
  step(state, distance=20., relative_speed=2., lead_speed=12., stop_distance=1000.)
  step(state, distance=1000., relative_speed=2., lead_speed=12., stop_distance=1000.)
  assert state.recovery_tf == pytest.approx(.025)  # reservoir rise <= 0.5 TF/s
  assert 0.0 < state.extra_tf < state.recovery_tf
  for _ in range(1000):
    step(state, distance=1000., relative_speed=2., lead_speed=12., stop_distance=1000.)
    assert 0.0 <= state.extra_tf <= state.recovery_tf <= 1.9
  assert state.extra_tf == pytest.approx(1.9)


def test_horizon_distance_and_relative_speed_share_the_measured_anchor():
  state = LeadGapState()
  step(state, level=1, ego_speed=12., lead_speed=11., relative_speed=1., distance=28.)
  times = np.arange(81)*.05
  # Planned ego speed suggests closing, but the measured gap is still opening.
  # Both the relative speed AND the gap forecast must use the measured anchor.
  predicted = state.margins(level=1, times=times, ego_speeds=np.full_like(times, 12.),
                           lead_speeds=np.full_like(times, 11.), base_tf=.6,
                           lead_distances=28.-times, desired_distances=np.full_like(times, 20.), stop_distance=34.)
  expected = [predicted[0]]
  for t in times[1:]:
    expected.append(12.*step(state, level=1, ego_speed=12., lead_speed=11., relative_speed=1., distance=28.+t))
  np.testing.assert_allclose(predicted, expected, rtol=0, atol=1e-12)


def test_rising_candidate_is_consistent_across_update_intervals():
  results = []
  for dt in (.02, .05, .1):
    state = LeadGapState()
    step(state, level=1, dt=dt, distance=28., relative_speed=1., lead_speed=11.)
    for i in range(round(5./dt)):
      step(state, level=1, dt=dt, distance=28.+(i+1)*dt, relative_speed=1., lead_speed=11.)
    results.append(state.extra_tf)
  np.testing.assert_allclose(results, results[0], rtol=0., atol=.004)


def test_constant_envelope_charge_hold_release_is_interval_independent():
  results = []
  for dt in (.02, .05, .1, 1.):
    reservoir = extra = 0.
    for target, duration in ((1., 6.), (None, 4.)):
      for _ in range(round(duration / dt)):
        reservoir, extra = advance_headroom(reservoir, extra, target, dt, 10., 4., 1.9)
    results.append((reservoir, extra))
  np.testing.assert_allclose(results, [results[0]] * len(results), rtol=0., atol=1e-12)


@pytest.mark.parametrize('reservoir,extra', [(1., 1.), (1., .6), (.3, .6)])
def test_opening_to_release_preserves_output_slope(reservoir, extra):
  dt = 1e-5
  charged = advance_headroom(reservoir, extra, 1., dt, 10., 4., 1.9)[1]
  released = advance_headroom(reservoir, extra, None, dt, 10., 4., 1.9)[1]
  assert (charged - extra) / dt == pytest.approx((released - extra) / dt, abs=3e-6)


def test_level_one_keeps_opening_buffer_then_recovers_gradually():
  state = LeadGapState()
  step(state, level=1, distance=20., relative_speed=2., lead_speed=12.)
  # Existing excess is an absolute charge target, not a one-shot increment.
  for _ in range(160):
    step(state, level=1, distance=40., relative_speed=2., lead_speed=12.)
  assert .96 < state.extra_tf < 1.
  held = state.extra_tf
  # The lead's acceleration may be zero while vRel is still positive.
  for _ in range(80):
    step(state, level=1, distance=40., relative_speed=2., lead_speed=12.)
  assert held < state.extra_tf <= 1.
  for _ in range(100):
    step(state, level=1, distance=40., relative_speed=0., lead_speed=10.)
  assert .3 < state.extra_tf < .4


@pytest.mark.parametrize('kwargs', [{'enabled': False}, {'track_id': -1}, {'distance': np.nan},
                                   {'relative_speed': np.inf}, {'dt': 0.}, {'level': 5}])
def test_invalidation_clears_headroom(kwargs):
  state = LeadGapState()
  step(state)
  assert state.extra_tf > 0.
  assert step(state, **kwargs) == 0.
  assert state.key is None and state.extra_tf == 0.


def test_new_track_and_level_do_not_inherit_previous_extra_tf():
  state = LeadGapState()
  step(state, distance=100.)
  assert state.extra_tf > 1.
  assert step(state, track_id=50, distance=20.) == 0.
  assert step(state, level=1, distance=20.) == 0.


def test_reference_preserves_physical_obstacles_and_obeys_closer_cruise_target():
  obstacles = np.array([[100., 200., 110., 1000.], [100., 200., 80., 1000.]])
  saved = obstacles.copy()
  reference = gap_reference(obstacles, np.array([[6., 0.], [6., 0.]]), np.array([20., 20.]))
  np.testing.assert_array_equal(obstacles, saved)
  np.testing.assert_allclose(reference, [.2, 0.])


@pytest.mark.parametrize('lead_index', [0, 1])
def test_mpc_headroom_only_changes_comfort_reference(mpc_class, lead_index):
  args = {'level': 0, 'lead_index': lead_index}
  base = run_update(mpc_class, gap_enabled=False, **args)
  changed = run_update(mpc_class, **args)
  np.testing.assert_array_equal(base.params, changed.params)
  np.testing.assert_array_equal(base.yref[:,1:], changed.yref[:,1:])
  assert base.source == changed.source
  assert np.any(changed.yref[:,0] > 0.)
  assert changed.lead_gap_margins[0,lead_index] > 0.


@pytest.mark.parametrize('lead_index', [0, 1])
def test_mpc_capture_uses_measured_relative_speed_not_planned_ego_speed(mpc_class, lead_index):
  # Planned ego speed can exceed measured ego speed during departure. The
  # supplied radar vRel still says that the physical gap is opening.
  mpc = run_update(mpc_class, 0, speed=12., lead_speed=11., relative_speed=.8, lead_index=lead_index)
  assert mpc.lead_gap_states[lead_index].filtered_relative_speed == pytest.approx(.8)


@pytest.mark.parametrize('kwargs', [{'level': 5}, {'frames': 2}, {'status': False}, {'radar': False},
                                   {'enabled': False}, {'reset': True}, {'lane_change': True}, {'mode': 'blended'},
                                   {'speed': 50/3.6, 'lead_speed': 0., 'distance': 50.}])
def test_mpc_bypasses_or_has_no_excess_for_close_stationary_acquisition(mpc_class, kwargs):
  mpc = run_update(mpc_class, **kwargs)
  assert np.all(mpc.yref[:,0] == 0.)


@pytest.mark.parametrize('mode', [1, 2, 3, 4])
@pytest.mark.parametrize('lead_accel', [-4., 0., 2.])
def test_level_five_exact_wiring_parity(mpc_class, mode, lead_accel):
  args = {'level': 5, 'driving_mode': mode, 'lead_accel': lead_accel, 'ego_accel': 1.5}
  before = run_update(mpc_class, gap_enabled=False, **args)
  after = run_update(mpc_class, gap_enabled=True, **args)
  np.testing.assert_array_equal(before.params, after.params)
  np.testing.assert_array_equal(before.yref, after.yref)
  assert before.source == after.source
  for key in before.solver.weights:
    np.testing.assert_array_equal(before.solver.weights[key], after.solver.weights[key])


def test_mpc_reset_clears_gap_state(mpc_class):
  mpc = run_update(mpc_class, 0)
  assert np.any(mpc.lead_gap_margins > 0.)
  mpc.reset()
  assert np.all(mpc.lead_gap_margins == 0.)
  assert all(state.key is None for state in mpc.lead_gap_states)


@pytest.mark.parametrize('gas,reset,force,lane,expected', [(False, False, False, False, True),
  (True, False, False, False, False), (False, True, False, False, False),
  (False, False, True, False, False), (False, False, False, True, False)])
def test_planner_gap_gate_allows_zero_level_and_stopping_but_not_override(gas, reset, force, lane, expected):
  path = Path(__file__).resolve().parents[1]/'lib/longitudinal_planner.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  expression = next(node.value for node in ast.walk(tree) if isinstance(node, ast.keyword) and node.arg == 'lead_gap_enabled')
  assert eval(compile(ast.Expression(expression), str(path), 'eval'), {
    'reset_state': reset, 'sm': {'carState': SimpleNamespace(gasPressed=gas)}, 'force_slow_decel': force,
    'carrot': SimpleNamespace(leadAccelResponse=0, lane_change_active=lane),
    'self': SimpleNamespace(output_should_stop=True)}) == expected


def test_displayed_target_includes_headroom_and_uses_restrictive_valid_lead():
  assert displayed_follow_distance([20., 30.], [60., 70.], [60., 70.], [5., 25.], [True, True]) == 55.
  assert displayed_follow_distance([20., 30.], [60., 70.], [60., 70.], [5., 25.], [True, False]) == 25.
  assert displayed_follow_distance([20., 30.], [60., 70.], [60., 70.], [5., 25.], [False, False]) == 0.


def test_displayed_target_accounts_for_existing_relief_without_changing_inputs():
  obstacles = np.array([60., 70.])
  margins = np.array([5., 0.])
  assert displayed_follow_distance([20., 30.], [58., 70.], obstacles, margins, [True, False]) == 23.
  assert obstacles == pytest.approx([60., 70.])
  assert margins == pytest.approx([5., 0.])


@pytest.mark.parametrize('lead_index', [0, 1])
def test_mpc_publishes_current_dynamic_follow_target(mpc_class, lead_index):
  mpc = run_update(mpc_class, level=0, lead_index=lead_index)
  assert mpc.desired_distance == pytest.approx(mpc.base_desired_distances[lead_index] + mpc.lead_gap_margins[0, lead_index])
  assert mpc.desired_distance > mpc.base_desired_distances[lead_index]


def test_mpc_passes_configured_stop_distance_to_live_and_prediction(mpc_class, monkeypatch):
  calls = []
  for method in ('update', 'margins'):
    original = getattr(LeadGapState, method)
    def record(self, _method=method, _original=original, **kwargs):
      calls.append((_method, kwargs['stop_distance']))
      return _original(self, **kwargs)
    monkeypatch.setattr(LeadGapState, method, record)
  run_update(mpc_class, stop_distance=9.)
  assert {method for method, _ in calls} == {'update', 'margins'}
  assert all(distance == 9. for _, distance in calls)

def test_crawl_changes_reference_only_and_resolves_without_reserve(mpc_class, monkeypatch):
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=1, vLead=.6, dRel=6.1,
                         vRel=0., aLeadK=0., aLeadTau=1.5, modelProb=1.)
  radar = SimpleNamespace(leadOne=lead, leadTwo=SimpleNamespace(status=False, radar=False, radarTrackId=-1))
  carrot = SimpleNamespace(leadAccelResponse=5, jerk_factor=.5, comfort_brake=2.5, stop_distance=5.3,
                           mode='acc', v_cruise=8., stop_dist=1000., trafficStopDistanceAdjust=0.,
                           lane_change_active=False, get_T_FOLLOW=lambda *args: .6)
  calls = []
  def solve(self):
    calls.append(self.yref[:,0].copy())
    if len(calls) == 1:
      self.x_sol[2,0] = 3.
  def trial(relief):
    mpc = mpc_class(mode='acc')
    mpc.set_accel_limits(-1., 1.)
    mpc.set_cur_state(.6, 0.)
    mpc.update(carrot, False, radar, 8., *(np.zeros(13) for _ in range(4)),
               rolling_relief=relief, lead_gap_enabled=True, lead_track_frames=(10, 0))
    return mpc
  baseline, shifted = trial(0.), trial(.5)
  np.testing.assert_array_equal(baseline.params, shifted.params)
  assert baseline.desired_distance - shifted.desired_distance == pytest.approx(.5)
  assert np.min(shifted.yref[:,0]) < 0.
  monkeypatch.setattr(mpc_class, 'run', solve)
  fallback = trial(.5)
  assert len(calls) == 2
  np.testing.assert_array_equal(calls[0], shifted.yref[:,0])
  np.testing.assert_array_equal(calls[1], baseline.yref[:,0])
  assert fallback.desired_distance == baseline.desired_distance
