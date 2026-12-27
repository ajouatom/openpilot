"""Same-frame manual forecasts, grouped using only motion known at prediction time."""
from collections import deque
import struct

WARM = 0x80  # A history frame can never be a scored prediction, target or intervening frame.
SAMPLE = struct.Struct('<IQQ4fB9f')
HEADER = struct.Struct('<IQ')
BANDS = ('entry', 'hold_turn', 'unwind', 'straight')
HORIZONS = (200, 1000, 2000, 3000)
FIELDS = ('n', 'base_abs', 'px_abs', 'hybrid_abs', 'hold_abs', 'trend_abs', 'beat_hold', 'beat_trend', 'beat_px')
SCALE = 1_000_000


def phase(old, current):
  # Curvature magnitude is independent of turn direction. Treat a crossing
  # into the other turn as a fresh entry once outside the center deadband.
  a, b = abs(old), abs(current)
  if old * current < 0 and b >= 0.01:
    return 0
  if max(a, b) < 0.01:
    return 3
  if b - a >= 0.004 or a < 0.01 <= b:
    return 0
  if a - b >= 0.004 or b < 0.01 <= a:
    return 2
  return 1


class Comparison:
  def __init__(self):
    self.stats = [[0] * len(FIELDS) for _ in range(len(BANDS) * len(HORIZONS))]
    self.pending = [deque(maxlen=72) for _ in HORIZONS]
    self.history = deque(maxlen=5)
    self.last = None

  def update(self, row, y):
    frame, eof, published, speed, k, _, _, flags, *path = row
    valid = not flags & 0x70 and 0 <= speed <= 15 and abs(k) < 0.5 and 0 <= published - eof < 150_000_000
    manual = valid and not flags & WARM and 1 <= speed <= 10
    usable = manual or (valid and bool(flags & WARM))
    if (
      not usable
      or not self.last
      or frame != self.last[0] + 1
      or not 0 < eof - self.last[1] <= 85_000_000
      or not 0 < published - self.last[2] <= 100_000_000
    ):
      self.history.clear()
    if not self.history or not manual:
      for q in self.pending:
        q.clear()
    self.last = row if usable else None
    if not usable:
      return
    self.history.append((published, k))
    if not manual:
      return
    past, old = self.history[0]
    elapsed = published - past
    ready = y is not None and len(self.history) == 5 and 150_000_000 <= elapsed <= 250_000_000
    for i, ms in enumerate(HORIZONS):
      q = self.pending[i]
      while q and published >= q[0][0] - 22_000_000:
        target, band, estimates = q.popleft()
        if abs(published - target) > 22_000_000:
          continue
        a, b, c, hold, trend = (round(abs(v - k) * SCALE) for v in estimates)
        values = (1, a, b, c, hold, trend, int(c < hold), int(c < trend), int(c < b))
        slot = self.stats[len(BANDS) * i + band]
        for j, v in enumerate(values):
          slot[j] += v
      if ready:
        target = (published if not i else eof) + ms * 1_000_000
        linear = k + (k - old) * (target - published) / elapsed
        estimates = (y[2], y[4], y[5]) if not i else (path[3 * i - 1], y[5 + 3 * i], y[14 + 3 * i])
        if all(abs(x) < 0.5 for x in estimates):
          forecasts = (*map(float, estimates), k, min(0.5, max(-0.5, linear)))
          q.append((target, phase(old, k), forecasts))


def validate(rows):
  if not isinstance(rows, list) or len(rows) != len(BANDS) * len(HORIZONS):
    raise ValueError('Unexpected study format')
  for row in rows:
    if not isinstance(row, list) or len(row) != len(FIELDS) or any(type(x) is not int for x in row):
      raise ValueError('Unexpected statistics')
    n = row[0]
    if not (0 <= n <= 100_000_000 and all(0 <= s <= SCALE * n for s in row[1:6]) and all(0 <= w <= n for w in row[6:])):
      raise ValueError('Invalid statistics')
  return rows


def document(rows):
  return dict(
    schema='jetson-noo-hybrid427-entry-3',
    scale=SCALE,
    fields=list(FIELDS),
    horizons_ms=list(HORIZONS),
    groups=list(BANDS),
    totals=validate(rows),
  )


def merge_summaries(items):
  sums = Comparison().stats
  for item in items:
    if not isinstance(item, dict) or item != document(item.get('totals')):
      raise ValueError('Unrecognized local study')
    for dst, row in zip(sums, item['totals'], strict=True):
      for j, x in enumerate(row):
        dst[j] += x
  return document(sums) if any(r[0] for r in sums) else None
