"""Select a section for mode 3. Never issue cruise, steering or turn-signal commands."""
import math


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


class ParallaxAuto:
  def __init__(self):
    self.paused = False
    self.reset()

  def reset(self):
    self.since = None
    self.last_update = None
    self.nearest = None
    self.source = None
    self.active = False

  def toggle_pause(self):
    self.paused = not self.paused
    self.reset()

  def update(self, cs, sm, now):
    if self.paused:
      return 2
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
      if near_maneuver(nav, cs.vEgo, previous):
        source = nav.xTurnInfo
        self.nearest = min(previous, nav.xDistToTurn) if previous is not None else nav.xDistToTurn
    if source is None and plan.trafficState == 1 and plan.xState in (3, 5):
      source = 'signal'
      self.nearest = None
    if source is None:
      self.reset()
      return 0

    if source != self.source:
      self.source = source
      self.since = now
    # Debounce entry, but never extend a stale or canceled request.
    self.active = self.active or now - self.since >= .2
    return int(self.active)
