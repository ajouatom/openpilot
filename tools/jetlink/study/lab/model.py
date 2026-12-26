"""Delayed trial observations. No vehicle interface."""

from pathlib import Path
from collections import deque
import numpy as np
from .score import WARM
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parallax.rev425.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.rev425.heads.v4 import V4Head, weights, WEIGHTS
import hashlib

ROOT = Path(__file__).resolve().parent
SHA = '4e49f4939dae55b89e26fe1405ece6fd6cab50d66d7602eb0c2592d4e1f7a5ce'


def path(plan):
  t, x, y, v, _, a = plan.T.astype(float)
  k = np.gradient(np.unwrap(np.deg2rad(a)), t) / np.maximum(1.0, v)
  return np.stack((x, y, k), axis=1)[[2, 4, 5]]


class Estimator:
  def __init__(self):
    # Explicit shadow-only head and matching context. Never mutate the live weights cache.
    if hashlib.sha256(WEIGHTS.read_bytes()).hexdigest() != SHA:
      raise ValueError("Unexpected 425 weights")
    head = V4Head()
    if head.motion_mask is None or np.any(head.motion_mask):
      raise RuntimeError('motion schema changed')
    self.r = ParallaxRunner(context=V4Context(max_bridge=1), heads=head)

    from .profile412 import Profile
    fit = ROOT / 'route425_offline.npz'
    if hashlib.sha256(fit.read_bytes()).hexdigest() != '8eb27e6b9fe40ddef520b50b8b434c2643da5282a0aff1a364b833ee58547235':
      raise ValueError('Unmatched personal route fit')
    self.profile = Profile(fit)
    self.personal = []
    for j in range(4):
      with np.load(ROOT / f'personal{j}.npz', allow_pickle=False) as model:
        mu,scale,coef,bias = (model['vis_'+k] for k in ('mu','scale','w','bias'))
      if mu.shape != (1587,) or scale.shape != mu.shape or coef.shape != mu.shape or np.any(scale <= 0) or not all(np.isfinite(p).all() for p in (mu,scale,coef,bias)):
        raise ValueError('invalid personal curvature model')
      self.personal.append((mu,scale,coef,bias))
    self.history = deque(maxlen=11)
    self.reset()

  def reset(self):
    self.history.clear()
    self.r.reset()
    self.r.context.rhd = False

  def step(self, row, f, *, assisted_shadow=False):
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
    # WARM still excludes this frame from scoring and training. Only a matching
    # assisted frame from the owner observer can opt into prediction here.
    valid = (not bits & 0x70 and (not bits & WARM or assisted_shadow)
             and len(self.history) == 11 and 1 <= v <= 10 and abs(i5) < 0.5
             and 400000000 <= t - self.history[0][2] <= 600000000)
    pred = self.r.begin(frame, eof, v, k, l, r, history_only=not valid)
    # V4.2.25 masks all motion columns. The actual stock plan is provided independently below.
    self.r.context.finish(
      np.zeros(4), np.zeros((2, 5)), f[:16384].reshape(32, 512), f[16384:19456].reshape(128, 24), f[19456:]
    )
    if pred is None or not valid:
      return
    n = np.asarray(n).reshape(3, 3)
    p = path(pred.plan)
    dk = [k - self.history[-1 - j][4] for j in (2, 4, 5, 10)]
    state = np.array([[v, k, *dk, base, i5, np.float32(pred.curvature), int(l), int(r)]])
    # One-way, shadow-only forecast. Neither trajectory is ever a control input.
    vout = self.profile.predict(state, n.reshape(1,9), p.astype('f4').astype(float).reshape(1,9), f.reshape(1,-1))[0]
    # Local forecast only. No actuating consumer. Summary columns match the PC fit.
    from .profile412 import vectors
    matrix = vectors(state, n.reshape(1,9), p.astype('f4').astype(float).reshape(1,9), f.reshape(1,-1))[0][0]
    shared = np.concatenate((matrix[:8],matrix[11:21],matrix[22:31],matrix[49:]))
    for index, (mu, scale, coef, bias) in zip((0,3,6,9),self.personal):
      vout[index] = k + dk[1] + ((shared - mu)/scale).clip(-12,12) @ coef + bias
    result = np.array([v, k, base, i5, pred.curvature, vout[0], *p.ravel(), *vout[1:]], dtype='f4')
    if not np.isfinite(result).all() or np.max(np.abs(result[[5,17,20,23]])) >= .5:
      return None
    return result
