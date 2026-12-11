"""Additional anticipation for the navigation-polyline turn-speed profile."""
import math
from collections.abc import Sequence


ROUTE_TURN_LEAD_SECONDS = 5.0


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
