"""Private delayed wheel comparison. Display-only, no control or network interface."""
from collections import deque
import json
import math
import os
from pathlib import Path
import tempfile
import time

DISPLAY = Path('/dev/shm/owner-wheel50.json')


class WheelComparison:
  def __init__(self, display=DISPLAY):
    from .view_mix import ViewMix
    self.views = ViewMix() if display == DISPLAY else ViewMix(display.parent/'mail', display.parent/'logs')
    self.display = display
    self.targets = deque(maxlen=12)
    self.pending = deque(maxlen=12)
    self.last = None

  def reset(self):
    self.views.reset()
    self.targets.clear()
    self.pending.clear()
    self.last = None

  def step(self, row, prediction, rec, stamp):
    frame, eof, published, speed = row[:4]
    if (rec is None or prediction is None or not 1 <= speed <= 10 or rec[0] & 128 or
        not 0 <= published - eof < 150_000_000 or not 0 <= time.monotonic() - stamp < .30):
      self.reset()
      return
    bits, observed = rec[:2]
    px, personal = map(float, prediction[4:6])
    if not (abs(observed) <= 720 and abs(px) < .5 and abs(personal) < .5):
      self.reset()
      return
    if self.last is not None:
      i, ts, pub = self.last
      if frame != i + 1 or not 0 < eof - ts <= 85_000_000 or not 0 < published - pub <= 100_000_000:
        self.reset()
    self.last = (frame, eof, published)
    # Owner log calibration. No live ratio/roll in display telemetry.
    k = .5 * (px + personal)
    target = -math.degrees(k * 3.0 * 16.065 * (1 + .000568 * speed * speed)) - .85
    # Display-only. Do not flatten hairpins or extrapolate beyond the validated sensor range.
    if not math.isfinite(target) or abs(target) > 720.:
      self.reset()
      return
    self.targets.append((published, target))
    adjustment = 0.
    magnitude = abs(target)
    if 6 < magnitude < 170 and published - self.targets[0][0] >= 200_000_000:
      direction = math.copysign(1., target)
      deltas = []
      for ms in (50, 100, 200):
        tick = published - ms * 1_000_000
        t0, a0 = self.targets[0]
        for t1, a1 in list(self.targets)[1:]:
          if t1 >= tick:
            old = a0 + (a1 - a0) * (tick - t0) / (t1 - t0)
            deltas.append(direction * (target - old))
            break
          t0, a0 = t1, a1
      if len(deltas) == 3 and max(deltas) < -.3:
        adjustment = direction * max(.6*deltas[1], .3*deltas[2], -2.) * min(1., (magnitude-6)/10., (170-magnitude)/10.)
    # Match this observation to the forecast for this moment, not a future angle.
    self.pending.append((published + 200_000_000, target + adjustment, frame, adjustment, (frame, eof, published, speed, personal, bits)))
    when, simulated, origin, correction, source = min(self.pending, key=lambda item: abs(item[0] - published))
    skew = (published - when) * 1e-6
    if abs(skew) > 35:
      return
    sample = dict(stamp=stamp, actual=round(observed, 2), predicted=round(simulated, 2), frame=frame, origin=origin,
                  correction=round(correction, 3), gas=bool(bits & 8), skew_ms=round(skew, 2))
    try:
      comparison = self.views.step(source, frame, observed, bits, skew)
      if comparison is not None:
        sample['views'] = comparison
    except Exception:
      self.views.reset()
    with tempfile.NamedTemporaryFile('w', dir=self.display.parent, delete=False) as tmp:
      json.dump(sample, tmp, allow_nan=False, separators=(',', ':'))
    try:
      os.replace(tmp.name, self.display)
    finally:
      Path(tmp.name).unlink(missing_ok=True)
    return sample
