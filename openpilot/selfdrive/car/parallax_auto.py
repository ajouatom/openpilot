"""Select a section for mode 3. Never issue cruise, steering or turn-signal commands."""
import math

# carState.parallaxAutoState. Only SECTION is a control request. Keep 6 for compatibility with recorded drives.
SECTION, OFF, READY = 1, 2, 6


def fresh(sm, key, now, limit):
  return (sm.seen[key] and sm.valid[key] and sm.alive[key] and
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


class ParallaxAuto:
  def __init__(self):
    self.paused = True
    self.reset()

  def reset(self):
    self.since = None
    self.last_update = None
    self.nearest = None
    self.exit = None
    self.source = None
    self.active = False

  def toggle_pause(self):
    self.paused = not self.paused
    self.reset()

  def state(self, cs, sm, now):
    # An armed selector can be idle, even with cruise completely disengaged.
    return self.update(cs, sm, now) or READY

  def update(self, cs, sm, now):
    if self.paused:
      return OFF
    if self.last_update is not None and not 0 <= now - self.last_update < .15:
      self.reset()
    self.last_update = now
    cc = sm['carControl']
    if (not cs.canValid or str(cs.gearShifter) != 'drive' or not math.isfinite(cs.vEgo) or cs.vEgo < 0 or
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
    if source is None:
      self.reset()
      return 0

    if source != self.source:
      self.source = source
      self.since = now
    # Debounce entry, but never extend a stale or canceled request.
    self.active = self.active or now - self.since >= .2
    return SECTION if self.active else 0
