"""Per-frame Parallax selection. Missing predictions always leave the stock action intact."""
import math
import time

from openpilot.selfdrive.car.parallax_auto import DECEL_ONLY, LONG_ONLY, READY, REQUESTS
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


def wire_mode(cs, mode):
  if mode == 3:
    return 1 if cs.parallaxAutoState in LONG_ONLY else 2
  return mode


def engaged(cs, mode):
  selected = getattr(cs, 'parallaxAutoState', 0) in REQUESTS if mode == 3 else cs.carrotCruise > 0
  return selected and not (cs.gasPressed or cs.brakePressed or cs.softHoldActive)


def eligible(mode, sm, main, extra, calibrated, now):
  return engaged(sm['carState'], mode) and valid_input(mode, sm, main, extra, calibrated, now)


def request(mode, sm, main, extra, calibrated, now):
  if not valid_input(mode, sm, main, extra, calibrated, now):
    return None
  from jetlink.parallax_wire import motion
  cs = sm['carState']
  if not engaged(cs, mode):
    mode = READY if mode == 3 and getattr(cs, 'parallaxAutoState', 0) == READY else 0
  elif mode == 3:
    mode = wire_mode(cs, mode)
  return motion(mode, motion_speed(cs), sm['controlsState'].curvature, cs.leftBlinker, cs.rightBlinker, main.frame_id, main.timestamp_eof,
                left_blindspot=cs.leftBlindspot, right_blindspot=cs.rightBlindspot)


def publish(outputs, action, mode, sm, main, extra, calibrated, started):
  result = outputs.pop('_parallax', None)
  now = time.monotonic()
  if (result is None or not 0 <= now - started < FRAME_BUDGET or
      not eligible(mode, sm, main, extra, calibrated, now)):
    return
  actual, accel, curvature, stop = result
  cs = sm['carState']
  if (actual != wire_mode(cs, mode) or not -3.5 <= accel <= 2. or not math.isfinite(curvature) or stop not in (0, 1)
      or (actual == 1 and curvature != 0.)):
    return
  action.parallaxAcceleration = float(accel)
  if mode == 3:
    action.parallaxSection = cs.parallaxAutoState
  action.parallaxShouldStop = bool(stop) and not (mode == 3 and cs.parallaxAutoState in DECEL_ONLY)
  if actual == 2:
    action.parallaxCurvature = float(curvature)
  action.parallaxMode = mode
