"""Read-only model-speed comparison, run after publishing the longitudinal plan."""
import math
import time

import numpy as np

from openpilot.selfdrive.carrot.signal_stop_prepare import PrepareAccel, prepare_lead_blocked


CONFIRM_S = 0.5
MAX_GAP_S = 0.16
REPORT_S = 0.5
MISMATCH_GRACE_S = 0.25
MAX_MISMATCH_KPH = 8.


class _Trial:
  def __init__(self, name):
    self.name = name
    self.limit = PrepareAccel()  # Never share the planner's acceleration limiter.
    self.since = self.start = None
    self.last_report = -math.inf
    self.delta_a = self.integral = 0.

  def step(self, now, dt, previous, target, enter, reason):
    if self.start is not None:
      # Integrate the previous interval only. This is a target difference,
      # not an estimate of vehicle response or of the actual stopping distance.
      self.integral += self.delta_a * dt
    if reason:
      self.since = None
      if self.start is None:
        return None
      result = self.report(now, 'end', reason, target)
      self.limit = PrepareAccel()
      self.start = None
      self.integral = self.delta_a = 0.
      return result

    if self.start is None:
      if not enter:
        self.since = None
        return None
      if self.since is None:
        self.since = now
      if now - self.since < CONFIRM_S - 1e-9:
        return None
      self.start = now
    shadow = self.limit.apply(target, previous, dt, True)
    self.delta_a = target - shadow
    if now == self.start:
      return self.report(now, 'start', 'red_model_drop', shadow)
    if now - self.last_report >= REPORT_S:
      return self.report(now, 'sample', 'holding', shadow)
    return None

  def report(self, now, phase, reason, shadow):
    self.last_report = now
    return {'rule': self.name, 'phase': phase, 'reason': reason, 'elapsed_s': round(now-self.start, 3),
            'shadow_a': shadow, 'target_delta_kph': round(3.6*self.integral, 4)}


class SignalModelShadow:
  """Observe both replay policies on the model clock. The only output is a log event."""
  def __init__(self, emit):
    self.emit = emit
    self.failed = False
    self._reset()

  def _reset(self):
    self.trials = (_Trial('all_red'), _Trial('bend'))
    self.grace = _Trial('bend_grace')
    self.last_match = None
    self.grace_frames = 0
    self.last_ns = 0
    self.previous = 0.

  def record(self, sm, carrot, target, should_stop):
    try:
      self._record(sm, carrot, float(target), should_stop)
    except Exception:
      # A malformed optional input or a failed diagnostic must not interrupt planning.
      self._reset()
      if not self.failed:
        self.failed = True
        try:
          self.emit('signalModelShadow', phase='error', reason='observation_failed')
        except Exception:
          pass

  def _record(self, sm, carrot, target, should_stop):
    ns = sm.logMonoTime['modelV2']
    if ns == self.last_ns:
      return  # liveTracks can trigger more than one plan per model frame.
    now = ns * 1e-9
    dt = (ns - self.last_ns) * 1e-9
    previous = self.previous
    self.last_ns = ns
    self.previous = target if math.isfinite(target) else 0.
    color = carrot.signal_observation_color
    if color != 1 and self.grace.since is None and all(trial.since is None for trial in self.trials):
      return

    runtime = carrot._prepare_runtime
    cs, model = sm['carState'], sm['modelV2']
    state = carrot.xState.name
    reason = ''
    received = time.monotonic()
    if not 0 < dt <= MAX_GAP_S:
      reason = 'model_gap'
      dt = 0.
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
    # Independent comparison only. A mismatch cannot start or confirm a
    # trial. Both the model and the measured speed must still imply slowing.
    grace_reason = reason
    if not reason:
      self.last_match = now
    elif (reason == 'speed_mismatch' and self.grace.start is not None and self.last_match is not None
          and now - self.last_match <= MISMATCH_GRACE_S + 1e-9 and abs(v0 - cs.vEgo*3.6) <= MAX_MISMATCH_KPH
          and min(v0, cs.vEgo*3.6) - v3 >= 2 and min(v0, cs.vEgo*3.6) - v5 >= 4):
      grace_reason = ''
      self.grace_frames += 1

    for trial in (*self.trials, self.grace):
      comparison = trial is self.grace
      event = trial.step(now, dt, previous, self.previous, enter and (trial.name == 'all_red' or bend),
                         grace_reason if comparison else reason)
      if event is not None:
        if comparison:
          event['mismatch_frames'] = self.grace_frames
        self.emit('signalModelShadowGrace' if comparison else 'signalModelShadow', **event,
                  model_mono_ns=ns, frame_id=model.frameId, color=color,
                  v0_kph=v0, v3_kph=v3, v5_kph=v5, y_end_m=y, yaw_deg_s=yaw, x_state=state,
                  ego_kph=cs.vEgo*3.6 if math.isfinite(cs.vEgo) else None, target_a=target if math.isfinite(target) else None,
                  prepare_reason=getattr(carrot.prepare_decision, 'reason', None))
    if grace_reason:
      self.grace_frames = 0
      self.last_match = None
