"""Validate NOO READY observations independently of the active action."""
import math
import time

from openpilot.selfdrive.car.parallax_auto import READY
from openpilot.selfdrive.modeld.parallax import policy


def publish_forecast(model, values, sm, main, extra, calibrated, mode, started):
  now = time.monotonic()
  if (mode != 3 or not 0 <= now-started < policy.FRAME_BUDGET or
      not policy.valid_input(mode, sm, main, extra, calibrated, now) or
      sm['carState'].parallaxAutoState != READY or
      len(values) != 9 or not all(map(math.isfinite, values))):
    return
  accel, v3, v5, hi, lo, a, b, c, d = map(float, values)
  if (not -3.5 <= accel <= 2. or not 0 <= v3 <= 80 or not 0 <= v5 <= 80 or
      not all(x.is_integer() and 0 <= x <= 65535 for x in (hi, lo, a, b, c, d))):
    return
  frame = int(hi) << 16 | int(lo)
  eof = int(a) << 48 | int(b) << 32 | int(c) << 16 | int(d)
  if frame + 1 != main.frame_id or not 0 < main.timestamp_eof - eof < 100_000_000:
    return
  target = model.readyForecast
  target.sourceFrame, target.sourceEof = frame, eof
  target.accel, target.speed3, target.speed5 = accel, v3, v5
  target.parkedTest = False
  target.present = True
