"""Distance-domain navigation curve speeds; no camera/bump or CAN policy."""
import math
from collections.abc import Sequence
from functools import lru_cache

import numpy as np


ROUTE_RESPONSE_SECONDS = 2.0
ROUTE_EXTRA_LEAD_SECONDS = 2.0
ROUTE_STEP_M = 10.0
V_CURVE_LOOKUP_BP = [0., 1./800., 1./670., 1./560., 1./440., 1./360., 1./265., 1./190., 1./135., 1./85., 1./55., 1./30., 1./25.]
V_CRUVE_LOOKUP_VALS = [300, 150, 120, 110, 100, 90, 80, 70, 60, 50, 40, 15, 5]


def route_horizon(v_ego: float, deceleration: float) -> float:
  """Bound work while covering braking distance, the lead and geometry support."""
  v = max(0., v_ego) if math.isfinite(v_ego) else 0.
  a = max(.1, deceleration) if math.isfinite(deceleration) else 1.5
  distance = v * (ROUTE_RESPONSE_SECONDS + ROUTE_EXTRA_LEAD_SECONDS) + v * v / (2 * a) + 160.
  return float(min(max(distance, 300.), 800.))


def backward_route_speed(speeds: Sequence[float], step_m: float, deceleration: float) -> list[float]:
  """v² = next_v² + 2*a*distance; past bends never remain in this table."""
  if not len(speeds):
    return []
  a = max(.1, deceleration) if math.isfinite(deceleration) else 1.5
  result = [float(v) for v in speeds]
  for i in range(len(result) - 2, -1, -1):
    reachable = math.sqrt((result[i + 1] / 3.6) ** 2 + 2 * a * step_m) * 3.6
    result[i] = min(result[i], reachable)
  return result


@lru_cache(maxsize=16)
def _curve_windows(count):
  # Only the sampling grid is shared. Recompute geometry at every position.
  indices = np.arange(count - 2)
  spans = np.minimum(4, (count - 1 - indices) // 2)
  return spans, indices + spans, indices + 2 * spans


def route_curvatures(points: np.ndarray) -> np.ndarray:
  """Forward 80 m curvature, with bounded relaxation of isolated small kinks.

  Full 160 m forward context must support relaxation, with the local bend
  concentrated in 30 m. Absolute heading variation avoids cancelling S bends;
  20 degrees of total turn disables relaxation. Never halve a curvature more
  than once. Sparse map vertices are not proof of road error.
  The forward window releases a bend once it is behind the current position.
  """
  if len(points) < 3:
    return np.empty(0)
  half_span, middle, end = _curve_windows(len(points))
  midpoints = points[middle]
  v1 = midpoints - points[:-2]
  v2 = points[end] - midpoints
  cross = v1[:, 0] * v2[:, 1] - v1[:, 1] * v2[:, 0]
  len1, len2 = np.linalg.norm(v1, axis=1), np.linalg.norm(v2, axis=1)
  denominator = len1 * len2 * np.linalg.norm(v1 + v2, axis=1)
  raw = np.divide(2 * np.abs(cross), denominator, out=np.zeros(len(cross)), where=denominator > 1e-6)
  # Unequal chords at sharp corners made the previous estimate conservative.
  # Keep that bound; only the explicitly qualified gentle-kink path may relax it.
  old_denominator = len1 * len1 * len2
  raw = np.maximum(raw, np.divide(np.abs(cross), old_denominator, out=np.zeros(len(cross)), where=old_denominator > 1e-6))
  chords = points[2:] - points[:-2]
  heading = np.arctan2(chords[:, 1], chords[:, 0])
  changes = np.abs(np.diff(heading))
  if np.any(changes > math.pi):
    changes = np.abs(np.diff(np.unwrap(heading)))
  variation = np.empty(len(heading))
  variation[0] = 0.
  np.cumsum(changes, out=variation[1:])
  local_turn = np.maximum(variation[end - 2] - variation,
                          np.abs(np.arctan2(cross, np.sum(v1 * v2, axis=1))))
  result = raw.copy()
  supported = max(0, len(points) - 16)
  turn = variation[14:14 + supported] - variation[:supported]
  weight = np.clip((math.radians(20) - turn) / math.radians(10), 0., 1.)
  # A sustained gentle arc must not be mistaken for one sparse angular vertex,
  # especially as the route sender trims already-travelled coordinates.
  local = variation[6:6 + supported] - variation[:supported]
  swings = variation[3:] - variation[:-3]
  concentrated = np.maximum.reduce([swings[j:j + supported] for j in range(4)])
  weight *= concentrated >= .85 * local
  relaxed = np.maximum(raw[:supported] * .5, np.minimum(raw[:supported], turn / 140.))
  result[:supported] += weight * (relaxed - raw[:supported])
  # A reversal can have collinear endpoints (zero cross product), yet is a
  # genuine U-turn. Do not let either estimator turn it into a straight.
  return np.where(local_turn >= math.radians(60), np.maximum(raw, local_turn / (2 * half_span * ROUTE_STEP_M)), result)


class RouteGeometry:
  """Cache the received lon/lat polyline, not a resampled whole-trip speed map."""

  def __init__(self, coordinates):
    self.coordinates = coordinates  # Replaced, never mutated by RouteSource.
    ll = np.asarray(coordinates, dtype=float)
    if ll.ndim != 2 or ll.shape[1] != 2 or len(ll) < 2 or not np.isfinite(ll).all():
      raise ValueError('invalid route coordinates')
    self.origin = ll[0]
    self.scale = np.array([40008000 / 360 * math.cos(math.radians(ll[0, 1])), 40008000 / 360])
    self.xy = (ll - self.origin) * self.scale
    segments = np.diff(self.xy, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    self.distance = np.r_[0., np.cumsum(lengths)]
    valid = np.flatnonzero(lengths > 1e-6)
    headings = np.unwrap(np.arctan2(segments[valid, 1], segments[valid, 0]))
    self.turn_at = self.distance[valid[1:]]
    self.turn_sum = np.r_[0., np.cumsum(np.abs(np.diff(headings)))]

  def position(self, index: int, point) -> float:
    xy = (np.asarray(point) - self.origin) * self.scale
    at = self.distance[index] + np.linalg.norm(xy - self.xy[index])
    return float(min(max(at, self.distance[index]), self.distance[index + 1]))

  def speeds(self, at: float, horizon: float, road_limit: float):
    count = int(min(horizon, self.distance[-1] - at) // ROUTE_STEP_M) + 1
    offsets = np.arange(count, dtype=float) * ROUTE_STEP_M
    sample_at = at + offsets
    points = np.column_stack([np.interp(sample_at, self.distance, self.xy[:, axis]) for axis in (0, 1)])
    # The three-point estimate describes its middle support point, not the
    # start of its 80 m window. Keep the position of a curve separate from
    # the braking distance calculated below. Extra context is bounded and is
    # used only for geometry, never as additional speed-planning distance.
    context_at = np.arange(at - 40., min(at + horizon + 160., self.distance[-1]) + 1e-6, ROUTE_STEP_M)
    context = np.column_stack([np.interp(context_at, self.distance, self.xy[:, axis]) for axis in (0, 1)])
    forward = route_curvatures(context)
    centers = context_at[_curve_windows(len(context))[1]]
    curvature = np.interp(sample_at[:max(0, count - 2)], centers, forward) if len(forward) else np.empty(0)
    # At the beginning of a trimmed route there is no past support. Use the
    # supported one-sided estimate rather than inventing travelled geometry.
    unsupported = sample_at[:len(curvature)] < 40.
    if np.any(unsupported):
      fallback = route_curvatures(points)
      curvature[unsupported] = fallback[unsupported]
    # A centred window still contains the bend just passed. Use original
    # vertices to release it once the next 80 m are straight; resampled chords
    # would retain up to one extra sample of the already travelled turn.
    positions = sample_at[:len(curvature)]
    # An 80 m window can flatten a compact multi-vertex city turn. Add a
    # centred 40 m estimate only for large chord-heading changes (30..45 deg
    # fade). Gentle map kinks and broad curves keep the existing estimator.
    # Require real support on both sides; do not extrapolate route endpoints.
    before = np.column_stack([np.interp(positions - 20., self.distance, self.xy[:, axis]) for axis in (0, 1)])
    after = np.column_stack([np.interp(positions + 20., self.distance, self.xy[:, axis]) for axis in (0, 1)])
    v1, v2 = points[:len(curvature)] - before, after - points[:len(curvature)]
    cross = v1[:, 0] * v2[:, 1] - v1[:, 1] * v2[:, 0]
    angle = np.abs(np.arctan2(cross, np.sum(v1 * v2, axis=1)))
    if np.any(angle > math.radians(30)):
      denominator = np.linalg.norm(v1, axis=1) * np.linalg.norm(v2, axis=1) * np.linalg.norm(v1 + v2, axis=1)
      tight = np.divide(2 * np.abs(cross), denominator, out=np.zeros(len(cross)), where=denominator > 1e-6)
      weight = np.clip((angle - math.radians(30)) / math.radians(15), 0., 1.)
      weight *= (positions >= 20.) & (positions + 20. <= self.distance[-1])
      curvature += weight * np.maximum(0., tight - curvature)
    begin = np.searchsorted(self.turn_at, positions - 1e-4)
    end = np.searchsorted(self.turn_at, positions + 80., side='right')
    curvature = np.where(self.turn_sum[end] - self.turn_sum[begin] > 1e-5, curvature, 0.)
    speeds = np.interp(curvature, V_CURVE_LOOKUP_BP, V_CRUVE_LOOKUP_VALS)
    speeds = np.where(curvature < .02, np.maximum(speeds, road_limit), speeds)
    return points - points[0], offsets, speeds


def route_turn_speed_preview(speeds: Sequence[float], step_m: float, v_ego: float,
                             deceleration: float = 1.5) -> float:
  """Current ceiling from spatial curve targets and speed-dependent response.

  Use RAW targets, not an already braked profile. For each constraint, reserve
  response time bounded by the remaining speed-reduction time (up to 4 s).
  The extra 2 s can consume at most half the distance still available
  before the original curve-speed plateau. Keep the original release point.
  Invert distance = (approach_speed² - target_speed²)/(2*a) + approach_speed*T.
  The allowance vanishes when ego speed reaches target, instead of dragging
  a low-speed plateau upstream by a fixed ego_speed*5 s. The target itself
  is a lower bound: a response reserve must never demand a slower curve speed.
  All intervening constraints participate, including the current curve.
  """
  if not len(speeds):
    return 300.0
  if not math.isfinite(step_m) or step_m <= 0:
    return float(speeds[0])
  a = max(.1, deceleration) if math.isfinite(deceleration) else 1.5
  v = max(0., v_ego) if math.isfinite(v_ego) else 0.
  targets = np.asarray(speeds, dtype=float) / 3.6
  response = np.clip((v - targets) / a, 0., ROUTE_RESPONSE_SECONDS + ROUTE_EXTRA_LEAD_SECONDS)
  distance = np.arange(len(targets)) * step_m
  ceilings = np.sqrt(targets ** 2 + (a * response) ** 2 + 2 * a * distance) - a * response
  # Invert both limits on the extra lead: speed * extra time, and half
  # the remaining approach distance. The smaller advance gives the higher
  # ceiling. At d <= target * base the advance is zero.
  base = np.minimum(response, ROUTE_RESPONSE_SECONDS)
  remaining = distance - .5 * np.maximum(distance - targets * base, 0.)
  near = np.sqrt(targets ** 2 + (a * base) ** 2 + 2 * a * remaining) - a * base
  ceilings = np.maximum(targets, np.maximum(ceilings, near))
  return float(np.min(ceilings) * 3.6)
