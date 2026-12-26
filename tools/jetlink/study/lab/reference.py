"""Frozen reference fit, for comparison only. No control publisher."""

from collections import deque
from pathlib import Path
import math
import json

KNOTS = (0, 4, 6, 8, 10, 12, 15)
LAGS = (0, 1, 2, 5, 10)


def corrected(v, history, rates, velocity, lane, weights, limit):
  # Frozen 106-term fit, target measured curvature 200 ms after publication.
  def clip(x):
    return min(8.0, max(-8.0, x))

  s = max(4.0, v) ** 2
  yaw = [[clip(r / max(1.5, u) * s) for r, u in zip(rr, uu, strict=True)] for rr, uu in zip(rates, velocity, strict=True)]
  action = [clip(h * s) for h in history]
  near, a = yaw[0], action[0]
  simple = [a] + near + [y - a for y in near] + [r * max(v, 4.0) for r in rates[0]]
  delta = []
  for i in range(1, 5):
    delta += [a - action[i]] + [near[j] - yaw[i][j] for j in range(5)]
  env = [
    1 / (1 + (v / 4) ** 2),
    math.tanh((v - 5) / 4),
    math.tanh((velocity[0][0] - v) / 2),
    math.tanh(abs(near[2])),
    math.tanh(abs(near[2] - a)),
    min(lane),
  ]
  key = [a] + near[:5] + delta[2::6]
  features = simple + delta + [k * e for k in key for e in env]
  residual = sum(w * min(10.0, max(-10.0, x)) for w, x in zip(weights, features, strict=True))
  return history[0] + limit * math.tanh(residual / limit) / s


class Estimator:
  def __init__(self):
    config = json.loads(Path(__file__).with_name('reference.json').read_bytes())
    self.weights, self.limit = config['weights'], config['max_scaled_delta']
    assert len(self.weights) == 106 and self.limit == 0.9
    self.rows = deque(maxlen=11)

  def step(self, data):
    frame, eof, t, _, valid, v, base = data[:7]
    if self.rows:
      prev = self.rows[-1]
      if frame != prev[0] + 1 or not 0 < eof - prev[1] <= 85e6 or not 0 < t - prev[2] <= 100e6:
        self.rows.clear()
    if not (valid and 0 <= v < 38 and abs(base) < 0.3 and 0 <= t - eof <= 150e6 and all(map(math.isfinite, data[-16:]))):
      self.rows.clear()
      return None
    self.rows.append(data)
    if not 1 <= v <= 10 or len(self.rows) < 11 or not 400e6 <= t - self.rows[0][2] <= 600e6:
      return None
    hist = [self.rows[-1 - i] for i in LAGS]
    return corrected(
      v, [r[6] for r in hist], [r[-14:-7] for r in hist], [r[-7:] for r in hist], data[-16:-14], self.weights, self.limit
    )


def stock(m, np):
  t = np.asarray(list(m.position.t))
  if len(t) != 33 or t[0] != 0 or t[-1] < 4 or not np.all(np.diff(t) > 0):
    raise ValueError('plan')
  x, y, angle, vx, vy, yaw = [
    np.asarray(list(v))
    for v in (m.position.x, m.position.y, m.orientation.z, m.velocity.x, m.velocity.y, m.orientationRate.z)
  ]
  angle = np.unwrap(angle)
  x = x - x[0] - 1.75 * (np.cos(angle) - np.cos(angle[0]))
  y = y - y[0] - 1.75 * (np.sin(angle) - np.sin(angle[0]))
  knots = [0.5, 1.0, 1.5, 2.0, 3.0, 4.0]
  x, y, a, v = [np.interp(knots, t, z) for z in (x, y, angle, np.hypot(vx, vy - 1.75 * yaw))]
  return np.column_stack([x, y, np.gradient(a, knots) / np.maximum(1.0, v)])[[1, 3, 4]].ravel()
