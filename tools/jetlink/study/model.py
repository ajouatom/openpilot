"""Delayed trial observations. No vehicle interface."""

from pathlib import Path
from collections import deque
import numpy as np
from .hybrid import combine
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head, checked_weights
import hashlib

ROOT = Path(__file__).resolve().parent
SHA = '50a4b7ed4d2b788b510f4ccc4e685f8815b17917a0ddd033d192c386d500d16b'


def path(plan):
  t, x, y, v, _, a = plan.T.astype(float)
  k = np.gradient(np.unwrap(np.deg2rad(a)), t) / np.maximum(1.0, v)
  return np.stack((x, y, k), axis=1)[[2, 4, 5]]


class Estimator:
  def __init__(self):
    # Explicit shadow-only head and matching context. Never mutate the live weights cache.
    w = checked_weights((ROOT / 'parallax427.npz').read_bytes(), SHA)
    head = V4Head(parameters=w)
    if head.motion_mask is None or np.any(head.motion_mask):
      raise RuntimeError('motion schema changed')
    self.r = ParallaxRunner(context=V4Context(max_bridge=1, parameters=w), heads=head)

    fit = ROOT / 'fit.npz'
    if hashlib.sha256(fit.read_bytes()).hexdigest() != '974f4bf7c625c7fb90a6a65436abb756889494188392dfddac2385874d695349':
      raise ValueError('Unmatched study weights')
    with np.load(fit, allow_pickle=False) as m:
      self.sw, self.s0, self.lw, self.l0, self.proj = m['sw'], float(m['s0']), m['lw'], float(m['l0']), m['proj']
    self.history = deque(maxlen=11)
    self.reset()

  def reset(self):
    self.history.clear()
    self.r.reset()
    self.r.context.rhd = False

  def step(self, row, f):
    frame, eof, t, v, k, base, i5, bits, *n = row
    if self.history:
      i, ns, pub, *_ = self.history[-1]
      if frame != i + 1 or not 0 < eof - ns <= 85000000 or not 0 < t - pub <= 100000000:
        self.reset()
    if not (0 <= v < 80 and 0 <= t - eof < 150000000 and abs(k) < 0.5 and abs(base) < 0.5 and np.isfinite(n).all()):
      self.reset()
      return
    self.history.append((frame, eof, t, v, k))
    l, r = bool(bits & 1), bool(bits & 2)
    self.r.set_blindspot(bits & 4, bits & 8)
    valid = len(self.history) == 11 and 1 <= v <= 10 and abs(i5) < 0.5 and 400000000 <= t - self.history[0][2] <= 600000000
    pred = self.r.begin(frame, eof, v, k, l, r, history_only=not valid)
    # V4.2.7 masks all motion columns. The actual stock plan is provided independently below.
    self.r.context.finish(
      np.zeros(4), np.zeros((2, 5)), f[:16384].reshape(32, 512), f[16384:19456].reshape(128, 24), f[19456:]
    )
    if pred is None or not valid:
      return
    n = np.asarray(n).reshape(3, 3)
    p = path(pred.plan)
    dk = [k - self.history[-1 - j][4] for j in (2, 5, 10)]
    proj = self.proj @ f.astype('f8')
    short = k + self.s0 + self.sw @ np.array([v, k, *dk, base, i5, pred.curvature]) + proj[0]
    state = np.array([v, k, v - self.history[0][3], *dk, l, r, *n.ravel(), *p.ravel()])
    one = (n[0, 2] + p[0, 2]) * 0.5 + self.l0 + self.lw @ state + proj[1]
    traj, _ = combine(pred.plan, v, short, (t - eof) * 1e-9, one)
    # Independent shadow anchors only. Do not interpolate these into control commands.
    # Keep fused 1 s and replace all 2/3 s coordinates and curvature with NOO.
    traj[1:] = n[1:]
    result = np.array([v, k, base, i5, pred.curvature, short, *p.ravel(), *traj.ravel()], dtype='f4')
    if not np.isfinite(result).all():
      raise ValueError('nonfinite observation')
    return result
