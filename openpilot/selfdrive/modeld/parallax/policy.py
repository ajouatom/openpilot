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


def motion_speed(cs):
  # Filter residue is not motion. Never accept reverse or nonzero wheel speed.
  if (-.002 <= cs.vEgo < 0 and getattr(cs, 'standstill', False) and
      getattr(cs, 'vEgoRaw', None) == 0 and str(getattr(cs, 'gearShifter', '')) == 'drive'):
    return 0.
  return cs.vEgo


def valid_input(mode, sm, main, extra, calibrated, now):
  cs = sm['carState']
  if (mode not in (1, 2, 3) or not calibrated or str(getattr(cs, 'gearShifter', '')) != 'drive' or
      not sm.valid['liveCalibration'] or not sm.alive['liveCalibration'] or
      not all(sm.valid[k] and sm.alive[k] and 0 <= now - sm.recv_time[k] < .15 for k in ('carState', 'controlsState')) or
      not 0 <= now - main.timestamp_eof * 1e-9 < .15 or abs(main.timestamp_sof - extra.timestamp_sof) > 10_000_000 or
      not math.isfinite(cs.vEgo) or motion_speed(cs) < 0 or not math.isfinite(sm['controlsState'].curvature)):
    return False
  return True


def engaged(cs, mode):
  selected = getattr(cs, 'parallaxAutoState', 0) == 1 if mode == 3 else cs.carrotCruise > 0
  return selected and not (cs.gasPressed or cs.brakePressed or cs.softHoldActive)


def eligible(mode, sm, main, extra, calibrated, now):
  return engaged(sm['carState'], mode) and valid_input(mode, sm, main, extra, calibrated, now)


def request(mode, sm, main, extra, calibrated, now, *, v4=False):
  if not valid_input(mode, sm, main, extra, calibrated, now):
    return None
  from jetlink.parallax_wire import V4_TAG, motion
  cs = sm['carState']
  if not engaged(cs, mode):
    # Valid history only. A zeroed packet still resets the current stream.
    mode = 0
  elif mode == 3:
    # The Jetson already supports both axes on wire mode 2.
    mode = 2
  return motion(mode + (V4_TAG if v4 else 0), motion_speed(cs), sm['controlsState'].curvature, cs.leftBlinker, cs.rightBlinker, main.frame_id, main.timestamp_eof)


def publish(outputs, action, mode, sm, main, extra, calibrated, started, *, v4=False):
  result = outputs.pop('_parallax', None)
  now = time.monotonic()
  if (result is None or not 0 <= now - started < FRAME_BUDGET or
      not eligible(mode, sm, main, extra, calibrated, now)):
    return
  actual, accel, curvature, stop = result
  expected = 2 if mode == 3 else mode
  if v4:
    from jetlink.parallax_wire import V4_TAG
    expected += V4_TAG
  if (actual != expected or not -3.5 <= accel <= 2. or not math.isfinite(curvature) or stop not in (0, 1)
      or (mode == 1 and curvature != 0.)):
    return
  action.parallaxAcceleration = float(accel)
  action.parallaxShouldStop = bool(stop)
  if mode in (2, 3):
    action.parallaxCurvature = float(curvature)
  action.parallaxMode = mode
