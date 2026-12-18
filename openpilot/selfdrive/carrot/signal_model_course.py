"""Optional, per-drive red-light speed assistance for closed-course trials."""
import math

from openpilot.selfdrive.carrot.signal_model_evidence import CONFIRM_S, MAX_GAP_S, model_evidence
from openpilot.selfdrive.carrot.signal_start_guard import SignalStartGuard
from openpilot.selfdrive.carrot.signal_stop_prepare import PrepareAccel
from openpilot.selfdrive.carrot.traffic_stop import is_traffic_stop_entry_allowed


MAX_RUN = 3.
MAX_REDUCTION = .5
REARM_S = 10.


def current_red(obs, now):
  # Require a confirmed, currently visible track from the preparation camera
  # transport too. The display color alone is insufficient for this trial.
  if (not obs or not 0 <= now - obs['timestamp'] <= .30 or not obs['session']
      or not isinstance(obs['frame_id'], int) or obs['frame_id'] < 0):
    return False
  red = False
  for track in obs['tracks']:
    if track['age'] != 0 or not SignalStartGuard.front(track['box']):
      continue
    raw = track['evidence']['raw']
    if raw == 'green' or track['state'] == 'green':
      return False
    if raw == track['state'] == 'red' and track['observations'] >= 3:
      red = True
  return red


class BendRun:
  def __init__(self):
    self.since = self.start = self.last_match = self.last_camera = None
    self.last_model = 0
    self.limit = PrepareAccel()
    self.reason = 'waiting'

  def reject(self, reason):
    self.since = self.last_match = self.last_camera = None
    self.reason = reason
    return None

  def step(self, sm, carrot, target, previous, now):
    cs = sm['carState']
    ns = sm.logMonoTime['modelV2']
    dt = (ns-self.last_model)*1e-9
    self.last_model = ns
    if self.start is not None and now - self.start >= MAX_RUN - 1e-9:
      return self.reject('time_limit')
    if (str(cs.gearShifter) != 'drive' or cs.standstill or not sm['selfdriveState'].enabled
        or sm['selfdriveState'].experimentalMode or sm['controlsState'].forceDecel
        or not all(sm.valid[k] and sm.alive[k] and 0 <= now-sm.recv_time[k] <= MAX_GAP_S
                   for k in ('selfdriveState', 'controlsState'))
        or not is_traffic_stop_entry_allowed(cs.steeringAngleDeg)
        or carrot.traffic_starting_count or carrot.user_stop_distance >= 0 or carrot.soft_hold_active
        or carrot.trafficLightDetectMode not in (1, 2) or carrot.prepare_control_active or carrot.xState.name != 'e2eCruise'):
      return self.reject('handover')
    # Reject duplicate model frames as well as gaps. No radar-only extension.
    t = ns*1e-9
    evidence = model_evidence(sm, carrot, target, False, t, dt, now)
    if evidence.reason:
      if self.start is None or not evidence.brief_mismatch(t, self.last_match, cs.vEgo*3.6):
        return self.reject(evidence.reason)
    else:
      self.last_match = t
    obs = carrot._prepare_runtime.course_observation
    if not current_red(obs, now):
      return self.reject('camera')
    camera = (obs['session'], obs['frame_id'], obs['timestamp'])
    if self.last_camera is not None and camera != self.last_camera:
      session, frame, stamp = self.last_camera
      if camera[0] != session or camera[1] <= frame or not 0 < camera[2]-stamp <= .25:
        return self.reject('camera_gap')
    self.last_camera = camera
    if self.start is None:
      if not evidence.enter or not evidence.bend or target <= -.5:
        return self.reject('entry')
      if self.since is None:
        self.since = t
      if t - self.since < CONFIRM_S - 1e-9:
        return None
      self.start = now
    self.reason = 'active'
    cap = self.limit.apply(target, previous, dt, True)
    return max(target-MAX_REDUCTION, cap)


class CourseSession:
  """Recheck the switch on every enabled cycle. Require a new approach after each intervention."""
  @classmethod
  def for_vehicle(cls, cp, params, emit):
    if not cp.openpilotLongitudinalControl or cp.passive or cp.notCar:
      return None
    return cls(params, emit)

  def __init__(self, params, emit):
    self.params, self.emit = params, emit
    self.run = None
    self.next_poll = self.next_report = 0.
    self.rearm_after = None

  def end(self, now, reason):
    run, self.run = self.run, None
    if run is not None and run.start is not None:
      self.rearm_after = now + REARM_S
      self.emit('signalModelCourse', phase='end', reason=reason, elapsed_s=now-run.start)

  def limit(self, sm, carrot, target, previous, now, blocked):
    if now < self.next_poll:
      return target
    try:
      if not self.params.get_bool('ModelVSignalDecel'):
        self.next_poll = now + .5
        self.end(now, 'off')
        return target
      if self.rearm_after is not None:
        if now < self.rearm_after or carrot.signal_observation_color != 2:
          return target
        self.rearm_after = None
      if blocked or not math.isfinite(previous):
        self.end(now, 'planner')
        return target
      if self.run is None:
        self.run = BendRun()
      run = self.run
      started = run.start is not None
      result = run.step(sm, carrot, target, previous, now)
      if result is None:
        if started:
          self.end(now, run.reason)
        return target
      if not started or now >= self.next_report:
        self.next_report = now + .5
        self.emit('signalModelCourse', phase='sample' if started else 'start', frame_id=sm['modelV2'].frameId,
                  elapsed_s=now-run.start, target_a=float(target), limited_a=float(result))
      return result
    except Exception:
      # An unreadable switch, malformed optional data or a diagnostic error must
      # leave the original planner output untouched.
      self.next_poll = now + .5
      try:
        self.end(now, 'error')
      except Exception:
        pass
      return target
