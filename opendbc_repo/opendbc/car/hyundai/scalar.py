"""Scalar-only operations for Hyundai float-valued control/HUD fields."""
from bisect import bisect_right
from collections.abc import Sequence


def clip_float(value: float, lower: float, upper: float) -> float:
  # Match float(np.clip(...)) for float inputs, including NaN, reversed bounds
  # and signed zero. Array and integer clip operations keep their NumPy path.
  if value != value:
    return float(value)
  if lower != lower:
    return float(lower)
  if upper != upper or lower > upper:
    return float(upper)
  return float(lower if value < lower else upper if value > upper else value)


def interp_float(value: float, xp: Sequence[float], fp: Sequence[float]) -> float:
  """Scalar np.interp for fixed, strictly increasing, finite controller tables."""
  x = float(value)
  if x != x:
    return x
  i = bisect_right(xp, x)
  if i == 0:
    return fp[0]
  if i == len(xp) or x == xp[i - 1]:
    return fp[i - 1]
  # Match NumPy's slope-first arithmetic, including exact table breakpoints.
  slope = (fp[i] - fp[i - 1]) / (xp[i] - xp[i - 1])
  return slope * (x - xp[i - 1]) + fp[i - 1]
