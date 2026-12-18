"""Per-frame Parallax selection. Missing predictions always leave the stock action intact."""
import math
import time

from openpilot.selfdrive.modeld.parallax import PARALLAX_SHA

FRAME_BUDGET = .050


def prepare(log):
  try:
    from openpilot.common.jetson_model import read_spec
    return read_spec()['sha256'] == PARALLAX_SHA
  except Exception:
    log.exception("Parallax unavailable, retaining standard control")
    return False


def eligible(mode, sm, main, extra, calibrated, now):
  cs = sm['carState']
  if (mode not in (1, 2) or cs.carrotCruise <= 0 or not calibrated or
      cs.gasPressed or cs.brakePressed or cs.softHoldActive or
      not sm.valid['liveCalibration'] or not sm.alive['liveCalibration'] or
      not all(sm.valid[k] and sm.alive[k] and 0 <= now - sm.recv_time[k] < .15 for k in ('carState', 'controlsState')) or
      not 0 <= now - main.timestamp_eof * 1e-9 < .15 or abs(main.timestamp_sof - extra.timestamp_sof) > 10_000_000 or
      not math.isfinite(cs.vEgo) or cs.vEgo < 0 or not math.isfinite(sm['controlsState'].curvature)):
    return False
  return True


def request(mode, sm, main, extra, calibrated, now):
  if not eligible(mode, sm, main, extra, calibrated, now):
    return None
  from jetlink.parallax_wire import motion
  cs = sm['carState']
  return motion(mode, cs.vEgo, sm['controlsState'].curvature, cs.leftBlinker, cs.rightBlinker, main.frame_id, main.timestamp_eof)


def publish(outputs, action, mode, sm, main, extra, calibrated, started):
  result = outputs.pop('_parallax', None)
  now = time.monotonic()
  if (result is None or not 0 <= now - started < FRAME_BUDGET or
      not eligible(mode, sm, main, extra, calibrated, now)):
    return
  actual, accel, curvature, stop = result
  if (actual != mode or not -3.5 <= accel <= 2. or not math.isfinite(curvature) or stop not in (0, 1)
      or (mode == 1 and curvature != 0.)):
    return
  action.parallaxAcceleration = float(accel)
  action.parallaxShouldStop = bool(stop)
  if mode == 2:
    action.parallaxCurvature = float(curvature)
  action.parallaxMode = mode
