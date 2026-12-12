import math

import numpy as np
import pytest

from openpilot.selfdrive.carrot.route_speed import (
  RouteGeometry, backward_route_speed, route_curvatures, route_horizon, route_turn_speed_preview,
)


def lonlat(points):
  scale = 40008000 / 360
  return [(127. + x / (scale * math.cos(math.radians(37.))), 37. + y / scale) for x, y in points]


def resample(points):
  xy = np.asarray(points, dtype=float)
  s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
  at = np.arange(0., s[-1] + 1e-6, 10.)
  return np.column_stack([np.interp(at, s, xy[:, i]) for i in (0, 1)])


@pytest.mark.parametrize('angle', [0., .5, 1., 2.])
def test_straight_heading_and_point_spacing_do_not_create_curve(angle):
  p = [(d * math.cos(angle), d * math.sin(angle)) for d in (0, 10, 21, 100, 500, 900)]
  g = RouteGeometry(lonlat(p))
  for at in (0, 100, 420, 700):
    _, _, speeds = g.speeds(at, 300, 0)
    assert np.min(speeds) > 299.9


@pytest.mark.parametrize('radius', [30., 60., 200., 400., 800.])
def test_sustained_circle_keeps_actual_curvature(radius):
  theta = np.arange(0., min(math.pi, 600 / radius), 1 / radius)
  p = resample(np.column_stack((radius * np.sin(theta), radius * (1 - np.cos(theta)))))
  k = route_curvatures(p)
  # Independent analytic radius, not another copy of the estimator.
  assert len(k)
  assert np.allclose(k, 1 / radius, rtol=.035, atol=1e-5)


def test_only_isolated_gentle_kink_is_relaxed():
  p = resample([(0, 0), (240, 0), (500, 260 * math.tan(math.radians(6)))])
  k = route_curvatures(p)
  # A six-degree angular vertex yields about 0.0026/m in the 80 m estimator.
  assert max(k) < .0015
  assert max(k) > .001  # Bounded relaxation, never declare it a straight.


def test_trimmed_route_keeps_supported_future_curve_and_conservative_boundary():
  tail = [(240, 0), (500, 260 * math.tan(math.radians(6)))]
  full = RouteGeometry(lonlat([(0, 0), *tail]))
  trimmed = RouteGeometry(lonlat([(200, 0), *tail]))
  _, _, expected = full.speeds(200., 300., 0.)
  _, _, actual = trimmed.speeds(0., 300., 0.)
  # The first 40 m lack past support: one-sided estimation is conservative.
  # Where the centred support is available, the same physical curve is kept.
  assert actual[4:] == pytest.approx(expected[4:], abs=.01)
  assert route_turn_speed_preview(actual, 10., 30.) <= route_turn_speed_preview(expected, 10., 30.)


@pytest.mark.parametrize('amplitude', [10., 20., 40.])
def test_s_bend_does_not_cancel_opposite_turns(amplitude):
  p = resample([(0, 0), (150, 0), (190, amplitude), (230, 0), (380, 0)])
  k = route_curvatures(p)
  assert max(k) > .006


@pytest.mark.parametrize('radius', [10., 20., 40.])
def test_hairpin_and_short_destination_still_limit_speed(radius):
  theta = np.linspace(0, math.pi, 100)
  p = [(0, d) for d in range(0, 101, 5)]
  p += [(radius * (1 - math.cos(t)), 100 + radius * math.sin(t)) for t in theta[1:]]
  g = RouteGeometry(lonlat(p))
  _, _, speeds = g.speeds(90., 300., 0.)
  assert min(speeds) < 45.
  assert g.speeds(g.distance[-1], 300., 0.)[2].size == 0


def test_collinear_reversal_is_not_straight():
  points = resample([(0, 0), (100, 0), (0, 0)])
  assert max(route_curvatures(points)) >= math.pi / 80.


def test_distance_braking_obeys_deceleration_and_releases_past_curve():
  speeds = [130.] * 30 + [40.] * 20 + [130.] * 30
  out = backward_route_speed(speeds, 10., 1.5)
  assert out[0] == pytest.approx(min(130., math.sqrt((40 / 3.6) ** 2 + 2 * 1.5 * 300) * 3.6))
  assert max(out[30:50]) == 40.
  assert min(out[50:]) == 130.
  assert route_turn_speed_preview(speeds[49:], 10., 30.) == pytest.approx(40.)
  assert route_turn_speed_preview(speeds[50:], 10., 30.) == pytest.approx(130.)


def test_geometric_curve_exit_does_not_keep_past_speed_limit():
  r = 40.
  theta = np.linspace(0, math.pi / 2, 100)
  path = [(r * math.sin(t), r * (1 - math.cos(t))) for t in theta]
  path += [(r, r + d) for d in range(10, 401, 10)]
  g = RouteGeometry(lonlat(path))
  end = float(g.distance[99])
  _, _, inside = g.speeds(max(0, end - 40), 300, 0)
  _, _, outside = g.speeds(end + .01, 300, 0)
  assert min(inside) < 60.
  assert route_turn_speed_preview(outside, 10., 20.) > 299.9


def test_right_angle_low_target_is_at_corner_not_start_of_support_window():
  g = RouteGeometry(lonlat([(0, 0), (300, 0), (300, 300)]))
  _, offsets, speeds = g.speeds(100., 400., 0.)
  low = offsets[:len(speeds)][speeds < 22.]
  assert len(low) and min(low) >= 190.
  assert min(low) <= 200.
  assert g.speeds(311., 200., 0.)[2].min() > 299.


@pytest.mark.parametrize('radius', [30., 60., 200., 400.])
def test_centered_speed_table_preserves_sustained_arc(radius):
  theta = np.arange(0., min(math.pi, 1000 / radius), 1 / radius)
  g = RouteGeometry(lonlat(np.column_stack((radius * np.sin(theta), radius * (1 - np.cos(theta))))))
  _, _, speeds = g.speeds(50., 100., 0.)
  expected = np.interp(1 / radius, [0., 1/800, 1/670, 1/560, 1/440, 1/360, 1/265, 1/190, 1/135, 1/85, 1/55, 1/30, 1/25],
                       [300, 150, 120, 110, 100, 90, 80, 70, 60, 50, 40, 15, 5])
  assert np.allclose(speeds, expected, rtol=.06)


@pytest.mark.parametrize('points', [[(0, 0), (0, 0), (500, 0)], [(0, 0), (0, 0)], [(0, 0), (5, 0)]])
def test_duplicate_points_and_short_routes(points):
  g = RouteGeometry(lonlat(points))
  xy, distances, speeds = g.speeds(0., 300., 50.)
  assert np.isfinite(xy).all() and np.isfinite(speeds).all()
  assert distances[-1] <= 300.


def test_horizon_covers_braking_and_lead_but_bounds_work():
  assert route_horizon(0., 1.5) == 300.
  assert route_horizon(100 / 3.6, 1.5) > 470.
  assert route_horizon(100., .1) == 800.


@pytest.mark.parametrize('length', [300., 377., 438., 700.])
def test_first_long_segment_clips_without_false_return(length):
  from openpilot.selfdrive.carrot.carrot_man import get_path_after_distance, haversine
  p = lonlat([(0, 0), (length, 0), (length + 50, 10)])
  path, index, closest = get_path_after_distance(0, p, p[0], 300.)
  assert index == 0 and closest == p[0]
  distance = sum(haversine(*a, *b) for a, b in zip(path, path[1:], strict=False))
  assert distance == pytest.approx(300., abs=.02)
  assert all(b[0] >= a[0] for a, b in zip(path, path[1:], strict=False))
  assert all(q[1] == p[0][1] for q in path)


def test_destination_and_uturn_matching_keep_route_order():
  from openpilot.selfdrive.carrot.carrot_man import get_path_after_distance
  p = lonlat([(0, 0), (100, 0), (100, 6), (0, 6)])
  path, index, _ = get_path_after_distance(0, p, lonlat([(50, 2)])[0], 300.)
  assert index == 0 and path[-1] == p[-1]
  assert p[1] in path and p[2] in path  # Do not jump to the nearby returning leg.
  short, _, _ = get_path_after_distance(0, lonlat([(0, 0), (25, 0)]), p[0], 300.)
  assert len(short) == 2


@pytest.mark.parametrize('phase', [0., 2.5, 5., 7.5])
@pytest.mark.parametrize('side', [-1., 1.])
def test_compact_multi_vertex_turn_is_not_smoothed_into_fast_curve(phase, side):
  # Anonymous shape: most of a city turn is concentrated into 25 m, with
  # another bend at the exit. An 80 m chord hides its tight inner radius.
  points = [(0., 0.), (300., 0.)]
  heading = 0.
  for turn, length in [(-38.6, 8.5), (-11.1, 6.), (-10.2, 26.), (-24.7, 200.)]:
    heading += side * math.radians(turn)
    x, y = points[-1]
    points.append((x + length * math.cos(heading), y + length * math.sin(heading)))
  g = RouteGeometry(lonlat(points))
  _, offsets, speeds = g.speeds(200. + phase, 300., 70.)
  targets = np.maximum(18., speeds * 1.17)
  assert min(targets) <= 25.
  assert offsets[np.argmin(targets)] <= 120.
  assert g.speeds(342., 100., 70.)[2].min() > 299.


@pytest.mark.parametrize('angle', [6., 12., 20., 29.])
def test_short_window_does_not_amplify_small_map_kinks(angle):
  g = RouteGeometry(lonlat([(0, 0), (300, 0), (600, 300 * math.tan(math.radians(angle)))]))
  # A short-window fit would greatly increase curvature even for map noise.
  # These cases must retain the same broad-window result.
  _, _, speeds = g.speeds(200., 300., 0.)
  context = resample([(0, 0), (300, 0), (600, 300 * math.tan(math.radians(angle)))])
  from openpilot.selfdrive.carrot.route_speed import V_CURVE_LOOKUP_BP, V_CRUVE_LOOKUP_VALS
  expected = np.interp(max(route_curvatures(context)), V_CURVE_LOOKUP_BP, V_CRUVE_LOOKUP_VALS)
  assert min(speeds) == pytest.approx(expected, abs=.01)
