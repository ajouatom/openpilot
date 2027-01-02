"""Select a section for mode 3. Never issue cruise, steering or turn-signal commands."""
import math
from bisect import bisect_left

SECTION, OFF, CROSSING, CURVE, STOPPED_LEAD, READY = range(1, 7)
DECEL_ONLY = (CURVE, STOPPED_LEAD)
SECTION_LONG, CROSSING_LONG = 7, 8
LONG_ONLY = (SECTION_LONG, CROSSING_LONG, *DECEL_ONLY)
REQUESTS = (SECTION, CROSSING, *LONG_ONLY)


def trial_enabled():
  # A separate, local driving trial. Camera consent must never select a control policy.
  from pathlib import Path
  try:
    return Path('/data/carrot-mode3-trial-v1').read_bytes() == b'mode3-v1'
  except OSError:
    return False



def fresh(sm, key, now, limit):
  return (sm.seen.get(key, False) and sm.valid[key] and sm.alive[key] and
          0 <= now - sm.logMonoTime[key] * 1e-9 < limit)


def near_maneuver(nav, speed, previous_distance):
  # Only current route guidance. Exclude prepare/canceled ATC, straight and speed-only messages.
  if not (nav.externalRouteActive or nav.vehicleNaviAtcActive):
    return False
  if nav.xTurnInfo not in (1, 2, 3, 4):
    return False
  # With automatic turn control disabled the publisher still supplies TBT but sets atcType to "none".
  if nav.atcType not in ('none', 'turn left', 'turn right', 'fork left', 'fork right', 'atc left', 'atc right'):
    return False
  approach = min(120., max(35., speed * 6.))
  # Braking on approach should not push the same point back outside the entry window.
  limit = approach if previous_distance is None else max(approach, previous_distance + 10.)
  return 0 < nav.xDistToTurn <= limit


class ManeuverExit:
  """Finish an already selected maneuver, without initiating one after the TBT point."""
  def __init__(self, kind, now):
    self.kind = kind
    self.started = self.last = now
    self.distance = 0.
    self.turning = False
    self.straight_since = None

  def continuing(self, cs, sm, now):
    self.distance += cs.vEgo * (now - self.last)
    self.last = now
    elapsed = now - self.started
    if elapsed >= 8. or self.distance >= 65. or cs.standstill or cs.vEgo < .3:
      return False

    if self.kind in (3, 4):
      if not fresh(sm, 'modelV2', now, .15):
        return False
      meta = sm['modelV2'].meta
      direction = 'left' if self.kind == 3 else 'right'
      return (str(meta.laneChangeDirection) == direction and
              str(meta.laneChangeState) in ('laneChangeStarting', 'laneChangeFinishing'))

    if not fresh(sm, 'livePose', now, .15):
      return False
    pose = sm['livePose']
    if not (pose.inputsOK and pose.sensorsOK and pose.posenetOK and pose.angularVelocityDevice.valid):
      return False
    sign = 1 if self.kind == 1 else -1
    # Device yaw is positive to the right, steering wheel angle to the left.
    yaw = -sign * math.degrees(pose.angularVelocityDevice.z)
    angle = sign * cs.steeringAngleDeg
    if not (math.isfinite(yaw) and math.isfinite(angle)) or yaw < -5 or angle < -20:
      return False
    if yaw >= 5 and angle >= 15:
      self.turning = True
    if not self.turning:
      # Navigation can switch to the next instruction just before the car starts turning.
      return elapsed < 1.5 and self.distance < 12.
    if abs(yaw) > 3 or abs(angle) > 12:
      self.straight_since = None
    elif self.straight_since is None:
      self.straight_since = now
    return self.straight_since is None or now - self.straight_since < .5


def predicts_braking(velocity, speed):
  times, values = list(velocity.t), list(velocity.x)
  if (len(times) != len(values) or len(times) < 3 or times[0] != 0 or times[-1] < 5 or
      not all(math.isfinite(t) and math.isfinite(v) for t, v in zip(times, values, strict=True)) or
      any(a >= b for a, b in zip(times, times[1:])) or abs(values[0] - speed) >= 5 / 3.6):
    return False

  def loss(t):
    i = bisect_left(times, t)
    f = (t - times[i-1]) / (times[i] - times[i-1])
    return values[0] - (values[i-1] + f * (values[i] - values[i-1]))

  return loss(3) >= 4 / 3.6 and loss(5) >= 8 / 3.6


class Approach:
  """Demand a sustained speed prediction AND an independent target, never a speed drop alone."""
  def __init__(self):
    self.frame = self.key = self.since = self.forecast_since = None

  def update(self, cs, sm, now, curves):
    plan = sm['longitudinalPlan']
    frame = sm.logMonoTime['modelV2']
    if frame != self.frame:
      if self.frame is None or not 0 < frame - self.frame < 150_000_000:
        self.key = self.forecast_since = None
      self.frame = frame
      if not predicts_braking(sm['modelV2'].velocity, cs.vEgo):
        self.forecast_since = None
      elif self.forecast_since is None:
        self.forecast_since = frame
    if (self.forecast_since is None or not 25 <= cs.vEgo * 3.6 < 82 or plan.shouldStop or
        plan.signalAssistAction != 0 or plan.trafficState == 1 or plan.signalObservationColor in (1, 3)):
      self.key = None
      return 0
    lead = sm['radarState'].leadOne
    key = None
    if lead.status:
      if (lead.radar and lead.radarTrackId >= 0 and 4 < lead.dRel <= 80 and abs(lead.vLead) < 2 and
          -cs.vEgo - 3 < lead.vRel < -2 and abs(cs.vEgo + lead.vRel - lead.vLead) < 3):
        key = (STOPPED_LEAD, lead.radarTrackId)
    elif curves and not plan.hasLead and fresh(sm, 'carrotMan', now, .3):
      limit = sm['carrotMan'].vTurnSpeed
      if 0 < abs(limit) <= cs.vEgo * 3.6 + 5:
        key = (CURVE, limit > 0)
    if key != self.key:
      self.key, self.since = key, frame
    # Radar often confirms a vehicle after the speed prediction has already fallen.
    if key is not None and frame - self.since >= 250_000_000 and frame - self.forecast_since >= 500_000_000:
      return key[0]
    return 0


class Crossing:
  """Observe a guarded departure. Never authorize or initiate one."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.red = self.green = self.started = self.last = self.straight = None
    self.distance = 0.

  def update(self, cs, sm, now):
    p = sm['longitudinalPlan']
    if p.signalDetectionSuspended or p.hasLead or sm['radarState'].leadOne.status:
      self.reset()
      return 0
    if p.trafficState == 1 or p.signalAssistAction == 1 or p.signalObservationColor in (1, 3):
      self.green = self.started = None
      if (cs.standstill and abs(cs.vEgo) < .1 and p.trafficState == 1 and p.xState == 5 and
          p.signalObservationColor == 1 and p.signalAssistAction == 1):
        self.red = now
      elif not cs.standstill or p.signalObservationColor == 3:
        self.red = None
      return 0

    if self.green is None:
      if (self.red is None or now - self.red > 3 or p.signalAssistAction != 3 or
          p.trafficState != 2 or p.signalObservationColor != 2 or cs.vEgo >= 5 / 3.6):
        return 0
      self.red, self.green = None, now

    if self.started is None:
      if now - self.green > 4 or p.signalAssistAction == 2 or (cs.standstill and p.signalAssistAction != 3):
        self.reset()
        return 0
      if cs.standstill or cs.vEgo < 5 / 3.6 or p.shouldStop:
        return 0
      self.started = self.last = now
      self.distance, self.straight = 0., None

    pose = sm['livePose']
    yaw = abs(math.degrees(pose.angularVelocityDevice.z))
    angle = abs(cs.steeringAngleDeg)
    self.distance += cs.vEgo * (now - self.last)
    self.last = now
    if (cs.standstill or cs.vEgo < .3 or p.shouldStop or not sm['carControl'].latActive or
        not fresh(sm, 'livePose', now, .15) or not pose.inputsOK or not pose.sensorsOK or
        not pose.posenetOK or not pose.angularVelocityDevice.valid or not (yaw <= 8 and angle <= 25) or
        now - self.started >= 9 or self.distance >= 65):
      self.reset()
      return 0
    if self.distance < 35 or yaw > 3 or angle > 12:
      self.straight = None
    elif self.straight is None:
      self.straight = now
    elif now - self.straight >= .5:
      self.reset()
      return 0
    return CROSSING if now - self.started >= .2 else 0


class ParallaxAuto:
  def __init__(self):
    self.paused = True
    self.crossing = Crossing()
    self.reset()

  def reset(self):
    self.last_update = None
    self.crossing.reset()
    self.approach = Approach()
    self.clear_section()

  def clear_section(self):
    self.since = None
    self.nearest = None
    self.exit = None
    self.source = None
    self.active = False

  def toggle_pause(self):
    self.paused = not self.paused
    self.reset()

  def state(self, cs, sm, now, curves):
    return self.update(cs, sm, now, curves) or READY

  def update(self, cs, sm, now, curves=False):
    if self.paused:
      return OFF
    if self.last_update is not None and not 0 <= now - self.last_update < .15:
      self.reset()
    self.last_update = now
    cc = sm['carControl']
    if (not cs.canValid or str(cs.gearShifter) != 'drive' or not math.isfinite(cs.vEgo) or
        (cs.vEgo < 0 and not (cs.standstill and cs.vEgo >= -.002 and cs.vEgoRaw == 0)) or
        cs.gasPressed or cs.brakePressed or cs.softHoldActive or cs.brakeHoldActive or cs.parkingBrake or cs.steeringPressed or
        cs.cruiseCancelState or cs.activateCruise < 0 or not cc.enabled or not cc.longActive or
        not fresh(sm, 'carControl', now, .15) or not fresh(sm, 'longitudinalPlan', now, .15) or
        any(str(b.type) == 'cancel' for b in cs.buttonEvents)):
      self.reset()
      return 0

    plan = sm['longitudinalPlan']
    # A clear road can produce a green prediction. Require an actual red-light stop plan.
    source = None
    if fresh(sm, 'carrotMan', now, .3):
      nav = sm['carrotMan']
      previous = self.nearest if self.active and self.source == nav.xTurnInfo else None
      # A few positive metres after crossing zero may be GPS jitter, not another turn.
      same_exit = self.exit is not None and self.source == nav.xTurnInfo and nav.xDistToTurn <= 15
      if not same_exit and near_maneuver(nav, cs.vEgo, previous):
        self.exit = None
        source = nav.xTurnInfo
        self.nearest = min(previous, nav.xDistToTurn) if previous is not None else nav.xDistToTurn
      elif (self.active and self.nearest is not None and self.nearest <= 15 and
            (nav.externalRouteActive or nav.vehicleNaviAtcActive) and 'canceled' not in nav.atcType and
            (self.exit is not None or nav.xDistToTurn <= 0 or nav.xTurnInfo != self.source or nav.xDistToTurn > self.nearest + 10)):
        if self.exit is None:
          self.exit = ManeuverExit(self.source, now)
        if self.exit.continuing(cs, sm, now):
          source = self.source
    if source is None and plan.trafficState == 1 and plan.xState in (3, 5):
      source = 'signal'
      self.nearest = None
      self.exit = None
    extra = 0
    if (source not in (None, 'signal') or plan.fcw or cs.leftBlinker or cs.rightBlinker or
        not fresh(sm, 'modelV2', now, .15) or not fresh(sm, 'radarState', now, .15) or
        str(sm['modelV2'].meta.laneChangeState) != 'off'):
      self.crossing.reset()
      self.approach = Approach()
    else:
      extra = self.crossing.update(cs, sm, now)
      if self.crossing.green is None:
        extra = self.approach.update(cs, sm, now, curves)
      else:
        self.approach = Approach()
    if source is None:
      self.clear_section()
      return extra

    if source != self.source:
      self.source = source
      self.since = now
    # Debounce entry, but never extend a stale or canceled request.
    self.active = self.active or now - self.since >= .2
    # A signal-only stop has no lateral guidance. Preserve the distinct echo
    # so that a late turn response cannot supply steering during this request.
    if not self.active:
      return 0
    return SECTION_LONG if source == 'signal' else SECTION
