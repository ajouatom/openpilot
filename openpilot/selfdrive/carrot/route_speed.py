"""Distance-domain navigation curve speeds; no camera/bump or CAN policy."""
import math
from collections.abc import Sequence

import numpy as np


ROUTE_TURN_LEAD_SECONDS = 5.0
ROUTE_STEP_M = 10.0
V_CURVE_LOOKUP_BP = [0., 1./800., 1./670., 1./560., 1./440., 1./360., 1./265., 1./190., 1./135., 1./85., 1./55., 1./30., 1./25.]
V_CRUVE_LOOKUP_VALS = [300, 150, 120, 110, 100, 90, 80, 70, 60, 50, 40, 15, 5]


def route_horizon(v_ego: float, deceleration: float) -> float:
  """Bound work while covering braking distance, the lead and geometry support."""
  v = max(0., v_ego) if math.isfinite(v_ego) else 0.
  a = max(.1, deceleration) if math.isfinite(deceleration) else 1.5
  return float(np.clip(v * ROUTE_TURN_LEAD_SECONDS + v * v / (2 * a) + 80., 300., 800.))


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
  indices = np.arange(len(points) - 2)
  half_span = np.minimum(4, (len(points) - 1 - indices) // 2)
  v1 = points[indices + half_span] - points[indices]
  v2 = points[indices + 2 * half_span] - points[indices + half_span]
  cross = v1[:, 0] * v2[:, 1] - v1[:, 1] * v2[:, 0]
  len1, len2 = np.linalg.norm(v1, axis=1), np.linalg.norm(v2, axis=1)
  denominator = len1 * len2 * np.linalg.norm(v1 + v2, axis=1)
  raw = np.divide(2 * np.abs(cross), denominator, out=np.zeros(len(cross)), where=denominator > 1e-6)
  # Unequal chords at sharp corners made the previous estimate conservative.
  # Keep that bound; only the explicitly qualified gentle-kink path may relax it.
  old_denominator = len1 * len1 * len2
  raw = np.maximum(raw, np.divide(np.abs(cross), old_denominator, out=np.zeros(len(cross)), where=old_denominator > 1e-6))
  chords = points[2:] - points[:-2]
  heading = np.unwrap(np.arctan2(chords[:, 1], chords[:, 0]))
  variation = np.r_[0., np.cumsum(np.abs(np.diff(heading)))]
  local_turn = np.maximum(variation[indices + 2 * half_span - 2] - variation[indices],
                          np.abs(np.arctan2(cross, np.sum(v1 * v2, axis=1))))
  result = raw.copy()
  supported = indices + 16 < len(points)
  centers = indices[supported]
  turn = variation[centers + 14] - variation[centers]
  weight = np.clip((math.radians(20) - turn) / math.radians(10), 0., 1.)
  # A sustained gentle arc must not be mistaken for one sparse angular vertex,
  # especially as the route sender trims already-travelled coordinates.
  local = variation[centers + 6] - variation[centers]
  concentrated = np.maximum.reduce([variation[centers + j + 3] - variation[centers + j] for j in range(4)])
  weight *= concentrated >= .85 * local
  relaxed = np.maximum(raw[supported] * .5, np.minimum(raw[supported], turn / 140.))
  result[supported] += weight * (relaxed - raw[supported])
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
    self.distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(self.xy, axis=0), axis=1))]

  def position(self, index: int, point) -> float:
    xy = (np.asarray(point) - self.origin) * self.scale
    return float(np.clip(self.distance[index] + np.linalg.norm(xy - self.xy[index]),
                         self.distance[index], self.distance[index + 1]))

  def speeds(self, at: float, horizon: float, road_limit: float):
    count = int(min(horizon, self.distance[-1] - at) // ROUTE_STEP_M) + 1
    offsets = np.arange(count, dtype=float) * ROUTE_STEP_M
    sample_at = at + offsets
    points = np.column_stack([np.interp(sample_at, self.distance, self.xy[:, axis]) for axis in (0, 1)])
    curvature = route_curvatures(points)
    speeds = np.interp(curvature, V_CURVE_LOOKUP_BP, V_CRUVE_LOOKUP_VALS)
    speeds = np.where(curvature < .02, np.maximum(speeds, road_limit), speeds)
    return points - points[0], offsets, speeds


def route_turn_speed_preview(speeds: Sequence[float], step_m: float, v_ego: float) -> float:
  """Advance reductions by five seconds of current speed, never advance release.

  Index zero is the existing current-profile output. Apply this *after* the
  backward deceleration pass so a long curve cannot consume the extra margin.
  Only consider supplied points; short/missing routes cannot extend the horizon.
  """
  if not speeds:
    return 300.0
  current = float(speeds[0])
  if not math.isfinite(v_ego) or v_ego <= 0 or not math.isfinite(step_m) or step_m <= 0:
    return current
  ahead = min(v_ego * ROUTE_TURN_LEAD_SECONDS / step_m, len(speeds) - 1)
  index = int(ahead)
  limit = min(speeds[:index + 1])
  if index + 1 < len(speeds):
    endpoint = speeds[index] + (speeds[index + 1] - speeds[index]) * (ahead - index)
    limit = min(limit, endpoint)
  return float(limit)
