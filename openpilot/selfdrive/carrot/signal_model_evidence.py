"""Per-frame evidence shared by diagnostics and the isolated closed-course experiment."""
import math
from typing import NamedTuple

import numpy as np

from openpilot.selfdrive.carrot.signal_stop_prepare import prepare_lead_blocked

CONFIRM_S = 0.5
MAX_GAP_S = 0.16
MISMATCH_GRACE_S = 0.25
MAX_MISMATCH_KPH = 8.


class ModelEvidence(NamedTuple):
  reason: str
  enter: bool
  bend: bool
  v0: float | None
  v3: float | None
  v5: float | None
  y: float | None
  yaw: float | None

  def brief_mismatch(self, now, last_match, ego):
    return (self.reason == 'speed_mismatch' and last_match is not None
            and 0 <= now - last_match <= MISMATCH_GRACE_S + 1e-9 and abs(self.v0 - ego) <= MAX_MISMATCH_KPH
            and min(self.v0, ego) - self.v3 >= 2 and min(self.v0, ego) - self.v5 >= 4)


def model_evidence(sm, carrot, target, should_stop, now, dt, received):
  color = carrot.signal_observation_color
  runtime = carrot._prepare_runtime
  cs, model = sm['carState'], sm['modelV2']
  state = carrot.xState.name
  reason = ''
  if not 0 < dt <= MAX_GAP_S:
    reason = 'model_gap'
  elif (runtime is None or runtime.mode != 2 or not carrot.trafficLightDetectMode
        or carrot.signal_detection_suspended or carrot.myDrivingMode.name == 'High'):
    reason = 'disabled'
  elif not cs.canValid or not math.isfinite(target) or not 0 <= received-now <= MAX_GAP_S or not all(
      sm.valid[k] and sm.alive[k] and 0 <= received-sm.recv_time[k] <= MAX_GAP_S
      for k in ('carState', 'carControl', 'radarState', 'modelV2')):
    reason = 'invalid_input'
  elif cs.brakePressed or cs.gasPressed:
    reason = 'brake' if cs.brakePressed else 'gas'
  elif not sm['carControl'].longActive or carrot.mode != 'acc' or cs.softHoldActive:
    reason = 'control_inactive'
  elif cs.leftBlinker or cs.rightBlinker or str(model.meta.laneChangeState) != 'off':
    reason = 'lane_change'
  elif should_stop or carrot.trafficState.name == 'red' or state not in ('e2eCruise', 'e2eStopPrepare'):
    reason = 'planner_handover'
  elif prepare_lead_blocked(sm['radarState']):
    reason = 'lead'
  elif not 25 <= cs.vEgo * 3.6 < 82:
    reason = 'speed'
  elif color != 1:
    reason = 'green' if color == 2 else 'mixed' if color == 3 else 'lost_red'

  v0 = v3 = v5 = y = None
  yaw = runtime.yaw_deg_s if runtime is not None else None
  if not reason:
    ts, vs = list(model.velocity.t), list(model.velocity.x)
    ys = model.position.y
    if (len(ts) != 33 or len(vs) != len(ts) or len(ys) != len(ts) or ts[0] != 0 or ts[-1] < 5
        or not all(map(math.isfinite, ts + vs)) or not math.isfinite(ys[-1]) or any(ts[i-1] >= ts[i] for i in range(1, len(ts)))):
      reason = 'invalid_trajectory'
    else:
      v0, v3, v5 = (float(v)*3.6 for v in np.interp([0., 3., 5.], ts, vs))
      y = ys[-1]
      if abs(v0 - cs.vEgo*3.6) > 5:
        reason = 'speed_mismatch'
      elif v0-v3 < 2 or v0-v5 < 4:
        reason = 'model_recovered'

  enter = not reason and state == 'e2eCruise' and not carrot.prepare_control_active and v0-v3 >= 4 and v0-v5 >= 8
  bend = (y is not None and abs(y) >= 5) or (yaw is not None and abs(yaw) > 1.5)
  return ModelEvidence(reason, enter, bend, v0, v3, v5, y, yaw)
