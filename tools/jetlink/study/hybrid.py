"""Shadow-only path experiment. No actuator interface. Times relative to camera EOF.
Inputs include two independently trained out-of-fold curvature estimates (1/m).
"""

import numpy as np


def smooth(x):
  t = np.clip(x, 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


def accumulate(a, t):
  return np.r_[0.0, np.cumsum(0.5 * (a[:-1] + a[1:]) * np.diff(t))]


def combine(plan, v0, k_short, delay, k_one=None, step=0.01, *, balance=False):
  """Integrate the change from the native Parallax rear-axle trajectory.
  Return x/y/curvature at 1,2,3 s, and diagnostics. No feedback or CAN messages.
  """
  p = np.array(plan, dtype=float)
  if p.ndim != 2 or p.shape[1] != 6 or len(p) < 7 or not np.isfinite(p).all():
    raise ValueError('invalid plan')
  if not np.isfinite([v0, k_short, delay, step]).all() or not (0 <= delay < 0.15 and 0 < v0 and 0.001 <= step <= 0.05):
    raise ValueError('invalid observation')
  if k_one is not None and not np.isfinite(k_one):
    raise ValueError('missing forecast')
  time, px, py, pv, _, degrees = p.T
  if not np.all(np.diff(time) > 0) or not np.allclose(time[:7], [0.25, 0.5, 1, 1.5, 2, 3, 4]):
    raise ValueError('unexpected plan horizons')
  # The short label was defined 200 ms after model publication. 1/2/3 s
  # path targets are defined from EOF. Do not erase this measured difference.
  short = delay + 0.2
  q = np.unique(np.r_[np.arange(0, 3.0, step), delay, short, 1.0, 2.0, 3.0])
  knots = np.r_[0.0, time[:7]]
  headings = np.unwrap(np.deg2rad(np.r_[0.0, degrees[:7]]))
  speeds = np.r_[v0, pv[:7]]
  v = np.maximum(0, np.interp(q, knots, speeds))
  angle = np.interp(q, knots, headings)
  # Use identical plan derivative convention as the previous benchmark at 1/2/3 s.
  base_k = np.gradient(headings, knots) / np.maximum(speeds, 1.0)
  bs = np.interp(short, knots, base_k)
  ds = k_short - bs
  d1 = 0.0 if k_one is None else k_one - base_k[3]
  bump_s = smooth((q - delay) / 0.2) - smooth((q - short) / (1.0 - short))
  bump_one = smooth((q - short) / (1.0 - short)) - smooth(q - 1.0)
  correction = ds * bump_s + d1 * bump_one
  # Return to native *curvature*, keeping previous heading and position effects.
  if balance:
    # Diagnostic only: spread a compensating turn between the curvature
    # anchors. Constrain final heading, not the final position or the labels.
    u = np.clip((q - short) / (1.0 - short), 0.0, 1.0)
    r = np.clip(q - 1.0, 0.0, 1.0)
    shape = (u * (1.0 - u)) ** 2 + (r * (1.0 - r)) ** 2
    norm = accumulate(v * shape, q)[-1]
    if norm <= 1e-8:
      raise ValueError('stationary')
    correction -= shape * (accumulate(v * correction, q)[-1] / norm)
  delta = accumulate(v * correction, q)
  dx = accumulate(v * (np.cos(angle + delta) - np.cos(angle)), q)
  dy = accumulate(v * (np.sin(angle + delta) - np.sin(angle)), q)
  ix = np.searchsorted(q, [1.0, 2.0, 3.0])
  ip = [2, 4, 5]
  out = np.column_stack((px[ip] + dx[ix], py[ip] + dy[ix], base_k[[3, 5, 6]] + correction[ix]))
  info = dict(
    short_native=bs,
    delta_short=ds,
    delta_one=d1,
    heading_deg=np.degrees(delta[-1]),
    peak_change=float(np.max(np.abs(v * v * correction))),
    min_speed=float(np.min(speeds[:7])),
  )
  return out, info
