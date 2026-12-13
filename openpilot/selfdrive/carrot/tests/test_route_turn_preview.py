import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.carrot.route_speed import backward_route_speed, route_turn_speed_preview


@pytest.mark.parametrize('kph', [60., 80., 100.])
def test_large_speed_gap_moves_braking_onset_up_to_two_seconds_earlier(kph):
  v, t, a = kph / 3.6, 20. / 3.6, 1.5
  previous = (v ** 2 - t ** 2) / (2 * a) + v * 2.
  assert route_turn_speed_preview([300., 20.], previous + v * 1.5, v) < kph
  assert route_turn_speed_preview([300., 20.], previous + v * 2.01, v) > kph
  # With only 5 km/h to lose the old response already covers the gap.
  slow = 25. / 3.6
  onset = (slow ** 2 - t ** 2) / (2 * a) + slow * (slow - t) / a
  assert route_turn_speed_preview([300., 20.], onset, slow) == pytest.approx(25.)


@pytest.mark.parametrize('distance', [10., 50., 100., 200.])
def test_fast_approach_reserves_more_response_without_a_long_low_speed_plateau(distance):
  targets = [300.] * int(distance / 10) + [20.]
  slow = route_turn_speed_preview(targets, 10., 20 / 3.6)
  fast = route_turn_speed_preview(targets, 10., 100 / 3.6)
  assert 20. <= fast < slow
  if distance > 20 / 3.6 * 2.:
    assert fast > 20.
  assert slow == pytest.approx(math.sqrt((20 / 3.6) ** 2 + 2 * 1.5 * distance) * 3.6)


@pytest.mark.parametrize('target', [18., 25., 40., 60.])
def test_earlier_onset_does_not_extend_the_low_speed_plateau(target):
  boundary = target / 3.6 * 2.
  assert route_turn_speed_preview([300., target], boundary + 1., 30.) > target
  assert route_turn_speed_preview([300., target], boundary - 1., 30.) == pytest.approx(target)


@pytest.mark.parametrize('curve_length', [1, 10, 30])
@pytest.mark.parametrize('v', [0., 5., 20., 40.])
def test_allowance_does_not_flatten_approach_or_depend_on_curve_length(v, curve_length):
  speeds = [300.] * 30 + [20.] * curve_length + [300.] * 10
  ceiling = [route_turn_speed_preview(speeds[i:], 10., v) for i in range(31)]
  assert all(a > b for a, b in zip(ceiling[:-2], ceiling[1:-1], strict=True))
  assert all(a >= b for a, b in zip(ceiling[:-1], ceiling[1:], strict=True))
  assert ceiling[-1] == pytest.approx(20.)
  assert route_turn_speed_preview(speeds[30 + curve_length:], 10., v) == pytest.approx(300.)


def test_intervening_tighter_bend_cannot_be_skipped():
  assert route_turn_speed_preview([300., 20., 300., 300., 80.], 10., 30.) < 30.
  assert route_turn_speed_preview([20., 300., 300.], 10., 30.) == pytest.approx(20.)


@pytest.mark.parametrize('v', [0., -1., math.nan, math.inf])
def test_invalid_or_stationary_speed_keeps_distance_braking_without_extra_margin(v):
  targets = [300.] * 10 + [30.]
  assert route_turn_speed_preview(targets, 10., v) == pytest.approx(backward_route_speed(targets, 10., 1.5)[0])


def test_empty_and_short_horizon():
  assert route_turn_speed_preview([], 10., 20.) == 300.
  assert route_turn_speed_preview([70.], 10., 20.) == pytest.approx(70.)
  assert route_turn_speed_preview([70., 50.], 10., 100.) == pytest.approx(50.)


@pytest.mark.parametrize('speed', [20., 50., 100.])
def test_ceiling_continuous_as_speed_gap_closes(speed):
  targets = [300.] * 10 + [speed]
  values = [route_turn_speed_preview(targets, 10., v / 3.6) for v in np.arange(speed - 1., speed + 1., .01)]
  assert max(abs(np.diff(values))) < .011


@pytest.mark.parametrize('initial', [40., 80., 120.])
@pytest.mark.parametrize('target', [20., 35.])
@pytest.mark.parametrize('lag', [.5, 1.5])
def test_feedback_approach_with_bounded_acceleration_and_response_lag(initial, target, lag):
  # Sensitivity model, NOT the vehicle's MPC: first-order speed response,
  # 1 m/s³ jerk and 1.5 m/s² braking. Exercises recomputation as ego slows.
  v, distance, accel, dt = initial / 3.6, 500., 0., .1
  for _ in range(2000):
    ceiling = route_turn_speed_preview([300., target], distance, v) / 3.6
    wanted = np.clip((min(initial / 3.6, ceiling) - v) / lag, -1.5, 1.)
    accel = float(np.clip(wanted, accel - dt, accel + dt))
    v = max(0., v + accel * dt)
    distance -= v * dt
    if distance > 100.:
      assert v * 3.6 > target + 4.
    if distance <= 0.:
      break
  assert distance <= 0.
  assert target - .5 <= v * 3.6 <= target + 4.


@pytest.mark.parametrize('factor,floor', [(1., 18.), (1.17, 18.), (.8, 30.)])
def test_production_uses_physical_targets_once_and_reuses_geometry_cache(monkeypatch, factor, floor):
  from openpilot.selfdrive.carrot import carrot_man as module
  from openpilot.selfdrive.carrot.carrot_man import CarrotMan
  from openpilot.selfdrive.carrot.tests.test_route_geometry import lonlat

  path = lonlat([(0., 0.), (200., 0.), (200., 200.)])
  man = CarrotMan.__new__(CarrotMan)
  man.params = NS(get_bool=lambda _: True)
  man.navi_points_active, man.navd_active = True, False
  man.navi_points_start_index, man.navi_points = 0, path
  man.carrot_serv = NS(active_carrot=2, vpPosPointLon=path[0][0], vpPosPointLat=path[0][1], bearing=0.,
                       nRoadLimitSpeed=0., autoNaviSpeedDecelRate=1.5,
                       mapTurnSpeedFactor=factor, autoCurveSpeedLowerLimit=floor)
  man.sm = {'carState': NS(vEgo=20.)}
  seen = []

  def capture(targets, step, speed, deceleration):
    seen.append(list(targets))
    return route_turn_speed_preview(targets, step, speed, deceleration)

  monkeypatch.setattr(module, 'route_turn_speed_preview', capture)
  first = man.carrot_navi_route()
  cache = man._route_geometry
  assert man.carrot_navi_route() == first
  assert man._route_geometry is cache
  raw = cache.speeds(0., 400., 0.)[2]
  assert seen[0] == pytest.approx(np.maximum(raw[:len(seen[0])] * factor, floor))
  assert first[2] * factor == pytest.approx(route_turn_speed_preview(seen[0], 10., 20., 1.5))
  man.navi_points = list(path)
  man.carrot_navi_route()
  assert man._route_geometry is not cache
  man.navi_points_active = False
  assert man.carrot_navi_route() == ([], [], 300)
