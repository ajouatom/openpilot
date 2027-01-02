"""Select a section for mode 3. Never issue cruise, steering or turn-signal commands."""
import math
from bisect import bisect_left

SECTION, OFF, CROSSING, CURVE, STOPPED_LEAD, READY = range(1, 7)
DECEL_ONLY = (CURVE, STOPPED_LEAD)
# Distinct echoes prevent a late steering response from crossing a change of authority.
SECTION_LONG, CROSSING_LONG = 7, 8
LONG_ONLY = (SECTION_LONG, CROSSING_LONG, *DECEL_ONLY)
REQUESTS = (SECTION, CROSSING, *LONG_ONLY)
LFA_DOUBLE_TAP = .35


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


def turn_motion(kind, cs, sm, now):
  """Measured curvature in 1/m, independent of commanded steering and the route."""
  if cs.standstill or not .3 <= cs.vEgo < 100 or not fresh(sm, 'livePose', now, .15):
    return None
  pose = sm['livePose']
  if not (pose.inputsOK and pose.sensorsOK and pose.posenetOK and pose.angularVelocityDevice.valid):
    return None
  # Wheel angle is positive left, device yaw positive right. Normalize into the selected turn.
  sign = 1 if kind == 1 else -1
  rate, angle = -sign * pose.angularVelocityDevice.z, sign * cs.steeringAngleDeg
  if not (math.isfinite(rate) and math.isfinite(angle)):
    return None
  return rate / cs.vEgo, angle, math.degrees(rate)


def in_turn(motion):
  curvature, angle, yaw = motion
  return curvature >= .005 and angle >= 15 and yaw >= 5


class ManeuverExit:
  """Finish an already selected maneuver, without initiating one after the TBT point."""
  def __init__(self, kind, now, *, approaching=False):
    self.kind = kind
    self.started = self.last = now
    self.approaching = approaching
    self.distance = 0.
    self.turning = False
    self.straight_since = None

  def continuing(self, cs, sm, now, *, final_approach=False):
    self.distance += cs.vEgo * (now - self.last)
    self.last = now
    elapsed = now - self.started
    if elapsed >= 8. or self.distance >= 65. or cs.standstill or cs.vEgo < .3:
      return False

    # An early physical confirmation must not consume the post-guidance allowance.
    # Bound each phase to 8 s, and both together to 65 m. GPS jitter cannot restart it.
    if self.approaching and final_approach:
      self.approaching = False
      self.started = now

    if self.kind in (3, 4):
      if not fresh(sm, 'modelV2', now, .15):
        return False
      meta = sm['modelV2'].meta
      direction = 'left' if self.kind == 3 else 'right'
      return (str(meta.laneChangeDirection) == direction and
              str(meta.laneChangeState) in ('laneChangeStarting', 'laneChangeFinishing'))

    motion = turn_motion(self.kind, cs, sm, now)
    if motion is None:
      return False
    curvature, angle, yaw = motion
    if yaw < -5 or angle < -20:
      return False
    if in_turn(motion):
      self.turning = True
    if not self.turning:
      # Navigation can switch to the next instruction just before the car starts turning.
      return elapsed < 1.5 and self.distance < 12.
    if abs(curvature) > .003 or abs(yaw) > 3 or abs(angle) > 12:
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


def following_motion(lead, speed):
  # No new authority to accelerate. Drop the section if the lead stops, closes quickly or leaves the path.
  return (lead.status and lead.radar and lead.radarTrackId >= 0 and not lead.fcw and lead.cutOutConfidence == 0
          and 1. <= lead.vLead < 35. and -2. < lead.vRel < 12. and math.isfinite(lead.aLeadK) and lead.aLeadK > -2.
          and max(4., speed) < lead.dRel <= 45. and abs(speed + lead.vRel - lead.vLead) < 2.)


class Crossing:
  """Observe a guarded departure. Never authorize or initiate one."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.red = self.green = self.started = self.last = self.straight = None
    self.distance = 0.
    self.track = self.moving = self.last_green = None
    self.fade_since = None
    self.lanes_faded = False

  def follow(self, cs, p, lead, now):
    # A lead must already have been tracked while waiting at red. Never adopt a cut-in.
    if (not p.hasLead or not lead.status or not lead.radar or lead.radarTrackId < 0 or lead.fcw
        or not 2. < lead.dRel <= 45. or lead.cutOutConfidence != 0 or p.signalAssistAction == 2
        or (self.track is not None and lead.radarTrackId != self.track)):
      self.reset()
      return False
    if self.track is None:
      if self.green is not None or self.red is not None:
        self.reset()
        return False
      if not (cs.standstill and abs(cs.vEgo) < .1 and abs(lead.vLead) < .5 and lead.dRel <= 15.
              and p.signalObservationColor == 1 and p.trafficState == 1):
        return False
      self.track = lead.radarTrackId
    if p.trafficState == 1 or p.signalAssistAction == 1 or p.signalObservationColor in (1, 3):
      if self.green is not None or not cs.standstill:
        self.reset()
      elif p.signalObservationColor == 1 and p.trafficState == 1 and abs(lead.vLead) < .5:
        self.red = now
      return False
    if self.started is not None:
      if not following_motion(lead, cs.vEgo):
        self.reset()
        return False
      return True
    # Paired evidence comes from the existing start guard. Raw green, motion and cruise
    # state alone cannot turn this on. No effect on the planner's stop or release path.
    confirmed = p.signalFollowGreen and p.signalObservationColor == 2 and p.trafficState == 2
    if self.green is None:
      if self.red is None or now - self.red > 3. or not cs.standstill:
        self.reset()
        return False
      if not confirmed:
        return False
      self.green = now
    if confirmed:
      self.last_green = now
    if (now - self.green > 6. or now - self.last_green > 1. or
        (cs.standstill and p.signalObservationColor != 2)):
      self.reset()
      return False
    if not following_motion(lead, cs.vEgo):
      if not cs.standstill or self.moving is not None:
        self.reset()
      return False
    if self.moving is None:
      self.moving = now
    return now - self.moving >= .3

  def update(self, cs, sm, now):
    p = sm['longitudinalPlan']
    lead = sm['radarState'].leadOne
    if p.signalDetectionSuspended:
      self.reset()
      return 0
    following = self.track is not None or p.hasLead or lead.status
    if following:
      if not self.follow(cs, p, lead, now):
        return 0
    elif p.trafficState == 1 or p.signalAssistAction == 1 or p.signalObservationColor in (1, 3):
      if self.green is not None:
        self.reset()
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
      if not following and (now - self.green > 4 or p.signalAssistAction == 2 or (cs.standstill and p.signalAssistAction != 3)):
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
    if (cs.standstill or cs.vEgo < .3 or p.shouldStop or p.signalAssistAction == 2 or not sm['carControl'].latActive or
        not fresh(sm, 'livePose', now, .15) or not pose.inputsOK or not pose.sensorsOK or
        not pose.posenetOK or not pose.angularVelocityDevice.valid or not (yaw <= 8 and angle <= 25) or
        now - self.started >= 9 or self.distance >= 65):
      self.reset()
      return 0
    # Lane recovery is an exit cue, not an intersection detector. Only extend a
    # witnessed gap and keep the original absolute time and distance limits.
    probs = sm['modelV2'].laneLineProbs
    waiting = False
    if len(probs) == 4 and 0. <= probs[1] <= 1. and 0. <= probs[2] <= 1.:
      confidence = min(probs[1], probs[2])
      if 5. <= self.distance < 35. and confidence < .4:
        if self.fade_since is None:
          self.fade_since = now
        elif now - self.fade_since >= .25:
          self.lanes_faded = True
      else:
        self.fade_since = None
      waiting = self.lanes_faded and confidence < .7
    else:
      self.fade_since = None
      self.lanes_faded = False
    if self.distance < 35 or yaw > 3 or angle > 12 or waiting:
      self.straight = None
    elif self.straight is None:
      self.straight = now
    elif now - self.straight >= .5:
      self.reset()
      return 0
    return CROSSING if now - self.started >= .2 else 0


class ParallaxAuto:
  def __init__(self, steering_mode=0):
    self.steering_mode = steering_mode if steering_mode in (1, 2) else 0
    self.paused = True
    self.tap_time = None
    self.second_down = False
    self.suppress_auto = False
    self.clear_since = None
    self.crossing = Crossing()
    self.reset()

  def reset(self):
    self.finished_turn = None
    self.pending_manual = self.manual = False
    self.requested = False
    self.clear_since = None
    self.last_update = None
    self.crossing.reset()
    self.approach = Approach()
    self.clear_section()

  def clear_section(self):
    self.turn_since = None
    self.since = None
    self.nearest = None
    self.exit = None
    self.source = None
    self.active = False

  def toggle_pause(self):
    self.paused = not self.paused
    self.cancel_tap()
    self.suppress_auto = False
    self.reset()

  def cancel_tap(self):
    self.tap_time = None
    self.second_down = self.pending_manual = False

  def lfa_down(self, now):
    # Second down may be inside the window even if release is later.
    if self.tap_time is not None and 0 <= now - self.tap_time <= LFA_DOUBLE_TAP:
      self.second_down = True
      self.pending_manual = False

  def tap(self, now):
    # The first release selects standby immediately. Only a new request for
    # continuous assistance waits for the double-tap window to close.
    if self.tap_time is not None and (self.second_down or 0 <= now - self.tap_time <= LFA_DOUBLE_TAP):
      self.toggle_pause()
      return
    if self.paused:
      self.toggle_pause()
    elif self.requested or self.manual:
      self.manual = self.pending_manual = False
      self.requested = False
      self.suppress_auto = True
      self.clear_since = None
    else:
      self.pending_manual = True
    self.tap_time = now
    self.second_down = False

  def crossing_track(self, state):
    return self.crossing.track if state in (CROSSING, CROSSING_LONG) and self.crossing.track is not None else -1

  def state(self, cs, sm, now, curves):
    section = self.update(cs, sm, now, curves) or READY
    if self.steering_mode == 2 or (self.steering_mode == 1 and self.manual):
      return section
    if section == SECTION:
      return SECTION_LONG
    return CROSSING_LONG if section == CROSSING else section

  def update(self, cs, sm, now, curves=False):
    if self.paused:
      return OFF
    if self.tap_time is not None and not 0 <= now - self.tap_time <= 2.:
      self.cancel_tap()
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

    automatic = self._automatic(cs, sm, now, curves)
    if self.suppress_auto:
      # Keep watching the same guidance, including its entry debounce and turn exit.
      if automatic or self.source is not None:
        self.clear_since = None
      elif self.clear_since is None:
        self.clear_since = now
      elif now - self.clear_since >= 1.:
        self.suppress_auto = False
      automatic = 0

    if sm['longitudinalPlan'].fcw or not fresh(sm, 'modelV2', now, .15):
      self.pending_manual = self.manual = False
    if self.tap_time is not None:
      if self.second_down or now - self.tap_time <= LFA_DOUBLE_TAP:
        self.requested = False
        return 0
      self.manual = self.pending_manual
      self.cancel_tap()
    selected = SECTION if self.manual else automatic
    self.requested = selected in REQUESTS
    return selected

  def _guidance(self, cs, sm, now):
    if not fresh(sm, 'carrotMan', now, .3):
      return None
    nav = sm['carrotMan']
    if not (nav.externalRouteActive or nav.vehicleNaviAtcActive) or 'canceled' in nav.atcType:
      self.finished_turn = None
      return None

    # A completed instruction can remain near the same intersection for several GPS fixes.
    if self.finished_turn is not None:
      kind, distance = self.finished_turn
      if nav.xTurnInfo == kind and nav.xDistToTurn <= distance + 10:
        return None
      self.finished_turn = None

    turn = self.active and self.source in (1, 2) and self.nearest is not None
    departed = turn and (nav.xTurnInfo != self.source or nav.xDistToTurn <= 0 or nav.xDistToTurn > self.nearest + 10)
    if turn and self.exit is None and self.nearest <= 35:
      motion = turn_motion(self.source, cs, sm, now)
      if motion is None or not in_turn(motion):
        self.turn_since = None
      elif self.turn_since is None:
        self.turn_since = now
      elif now - self.turn_since >= .15:
        self.exit = ManeuverExit(self.source, now, approaching=self.nearest > 15 and not departed)
        self.exit.turning = True

    # A new TBT must not take over a confirmed turn, even if it is already nearby.
    # Preserve the existing short bridge only for a point crossed before turn-in.
    if turn:
      if (self.exit is None and self.nearest <= 15 and departed and
          not near_maneuver(nav, cs.vEgo, None)):
        self.exit = ManeuverExit(self.source, now)
      if self.exit is not None:
        if not departed:
          self.nearest = min(self.nearest, nav.xDistToTurn)
        if (not sm['longitudinalPlan'].fcw and fresh(sm, 'modelV2', now, .15) and
            self.exit.continuing(cs, sm, now, final_approach=departed or self.nearest <= 15)):
          return self.source
        self.finished_turn = (self.source, self.nearest)
        return None

    previous = self.nearest if self.active and self.source == nav.xTurnInfo else None
    same_exit = self.exit is not None and self.source == nav.xTurnInfo and nav.xDistToTurn <= 15
    if not same_exit and near_maneuver(nav, cs.vEgo, previous):
      self.exit = None
      if self.source != nav.xTurnInfo:
        self.turn_since = None
      self.nearest = min(previous, nav.xDistToTurn) if previous is not None else nav.xDistToTurn
      return nav.xTurnInfo
    if (self.active and self.source in (3, 4) and self.nearest is not None and self.nearest <= 15 and
        (self.exit is not None or nav.xDistToTurn <= 0 or nav.xTurnInfo != self.source or nav.xDistToTurn > self.nearest + 10)):
      if self.exit is None:
        self.exit = ManeuverExit(self.source, now)
      if self.exit.continuing(cs, sm, now):
        return self.source
    return None

  def _automatic(self, cs, sm, now, curves):
    plan = sm['longitudinalPlan']
    source = self._guidance(cs, sm, now)
    # A clear road can produce a green prediction. Require an actual red-light stop plan.
    if source is None and plan.trafficState == 1 and plan.xState in (3, 5):
      self.turn_since = None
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
