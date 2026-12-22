"""Read-only comma-side observations for a paired Jetson. Never publishes to cereal."""

import base64
import ctypes
from collections import deque
import json
import os
from pathlib import Path
import secrets
import signal
import sys
import time

if __name__ == '__main__':
  sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from tools.jetlink.study.score import SAMPLE, validate
from tools.jetlink.study.reference import Estimator, KNOTS, stock
from openpilot.selfdrive.modeld.steering_research import SERVICES, collecting, save


def observe(sm, now, est, np):
  if not sm.updated['modelV2'] or not all(
    sm.alive[k] and sm.valid[k] and 0 <= now - sm.logMonoTime[k] < 150_000_000 for k in SERVICES
  ):
    return None
  m, cs, state, u = (sm[k] for k in SERVICES)
  t = sm.logMonoTime['modelV2']
  if (
    any(abs(t - sm.logMonoTime[k]) > 40_000_000 for k in SERVICES)
    or not m.nooReadout.present
    or not cs.canValid
    or str(cs.gearShifter) != 'drive'
    or cs.standstill
    or not 1 <= cs.vEgo <= 10
    or u.latActive
    or state.parallaxSteeringActive
    or not abs(state.curvature) < 0.5
    or not abs(m.action.desiredCurvature) < 0.5
    or not 0 <= t - m.timestampEof < 150_000_000
  ):
    return None
  inp = [m.frameId, m.timestampEof, t, 0, True, cs.vEgo, m.action.desiredCurvature, m.laneLineProbs[1], m.laneLineProbs[2]]
  inp.extend(v[i] for v in (m.orientationRate.z, m.velocity.x) for i in KNOTS)
  i5 = est.step(inp)
  flags = sum(int(b) << j for j, b in enumerate((cs.leftBlinker, cs.rightBlinker, cs.leftBlindspot, cs.rightBlindspot)))
  return SAMPLE.pack(
    m.frameId,
    m.timestampEof,
    t,
    cs.vEgo,
    state.curvature,
    m.action.desiredCurvature,
    i5 if i5 is not None else float('nan'),
    flags,
    *stock(m, np),
  )


def main(path):
  ctypes.CDLL(None).prctl(1, signal.SIGTERM, 0, 0, 0)
  if os.getppid() == 1:
    return
  os.nice(14)
  os.umask(0o077)
  from openpilot.common.params import Params
  from openpilot.common.jetlink_status import LINK_STATUS, _fresh

  params = Params()
  if not collecting(params):
    return
  import numpy as np
  from openpilot.cereal import messaging

  sm = messaging.SubMaster(list(SERVICES), poll='modelV2')
  est = Estimator()
  ring = deque(maxlen=10)
  token = secrets.token_hex(8)
  target = previous = None
  due = 0.0
  tmp = path.with_suffix('.pending')
  try:
    while collecting(params):
      sm.update(120)
      if not collecting(params):
        break
      now = time.monotonic()
      try:
        value = observe(sm, time.monotonic_ns(), est, np)
        if value is None:
          ring.clear()
          est.rows.clear()
          path.unlink(missing_ok=True)
        else:
          ring.append(value)
          tmp.write_bytes(
            json.dumps([token, now, base64.b64encode(b''.join(ring)).decode()], separators=(',', ':')).encode()
          )
          os.replace(tmp, path)
        if now >= due:
          due = now + 2
          link = _fresh(LINK_STATUS)
          if link and 0 <= now - link['telemetry_updated'] < 3:
            key, rows = link['telemetry']['study426']
            if key == token and validate(rows) != previous:
              target = save(rows, params, target)
              if target:
                previous = rows
      except (OSError, KeyError, IndexError, ValueError, TypeError, ArithmeticError):
        continue
  finally:
    path.unlink(missing_ok=True)
    tmp.unlink(missing_ok=True)


if __name__ == '__main__':
  main(Path(sys.argv[1]))
