"""Log-only consecutive turn estimates. No publisher or vehicle command interface."""

import math


class Chain:
  def __init__(self):
    self.prev = None
    self.anchor = self.second = self.stable = None
    self.handoff = False
    self.current = 0

  def step(self, t, stamp, kind, atc, dist, x, v, angle, yaw, entered, valid):
    p = self.prev
    if (
      not valid
      or not all(map(math.isfinite, (t, stamp, dist, x, v, angle, yaw)))
      or not 0 <= t - stamp <= 0.30
      or not 0.3 < v < 30
      or kind not in (1, 2)
      or atc != ("turn left" if kind == 1 else "turn right")
    ):
      self.__init__()
      return
    if p and (kind != p[2] or not 0 < t - p[0] < 0.15 or stamp < p[1] or x < p[4] or x - p[4] > 4):
      self.__init__()
      return
    self.prev = t, stamp, kind, dist, x
    if not p:
      return
    sign = 1 if kind == 1 else -1
    if self.second is None:
      if self.anchor is None:
        if (
          entered and -4 <= p[3] <= 1 and 20 <= dist <= 110 and dist - p[3] >= 20 and sign * angle >= 30 and -sign * yaw >= math.radians(5)
        ):
          self.anchor = t, stamp, x, dist
        return
      start, s0, x0, d0 = self.anchor
      if abs(x + dist - x0 - d0) > 5 or dist < 12 or t - start > 1.5 or not entered:
        self.anchor = None
        return
      if stamp - s0 >= 0.35 and x - x0 >= 1 and dist < d0:
        self.second = x0 + d0
        self.current = 1
        return "reserve"
    elif not self.handoff:
      if t - self.anchor[0] > 8 or dist <= 0 or abs(x + dist - self.second) > 8 or angle * sign < -20:
        self.__init__()
        return "discard"
      if abs(angle) > 12 or abs(yaw) > math.radians(3) or abs(yaw / v) > 0.003:
        self.stable = None
      elif self.stable is None:
        self.stable = t
      elif t - self.stable >= 0.5 and dist <= min(120, max(35, 6 * v)):
        self.handoff = True
        self.current = 2
        return "handoff"
    elif dist <= 0 or abs(x + dist - self.second) > 8:
      self.__init__()
      return "discard"


class TurnStudy:
  def __init__(self, emit):
    self.emit = emit
    self.reset()

  def reset(self):
    self.chain = Chain()
    self.t = 0.0
    self.direction = 0
    self.distance = self.rotation = self.peak = 0.0
    self.handoff = self.until = 0.0
    self.was_eligible = False
    self.indicator = False

  def observe(self, now, cs, stamp, kind, atc, dist, yaw, valid, controls):
    # Integrate only observed motion. Never inject a desire, lamp, or cruise state.
    dt = now - self.t
    if not valid or kind not in (1, 2) or atc != ("turn left" if kind == 1 else "turn right") or not 0 <= now - stamp <= 0.30:
      if self.direction:
        if self.chain.current:
          self.emit("turnChainStudy", phase="lost")
        self.reset()
      return
    if self.direction != kind or not 0 < dt < 0.15:
      self.reset()
      self.direction = kind
      dt = 0.0
    self.t = now
    angle, speed = cs.steeringAngleDeg, cs.vEgo
    if not all(map(math.isfinite, (angle, speed, yaw, dist))) or not 0.3 < speed < 30.0:
      self.reset()
      return
    sign = 1 if kind == 1 else -1
    self.rotation -= sign * yaw * dt
    self.peak = max(self.peak, angle * sign)
    self.distance += speed * dt
    entered = self.peak > 30 and self.rotation >= math.radians(20)
    event = self.chain.step(now, stamp, kind, atc, dist, self.distance, speed, angle, yaw, entered, True)
    held = cs.steeringPressed or cs.gasPressed or cs.brakePressed or not controls
    if held:
      self.until = now + 1.0
    if event == "handoff":
      self.handoff = now
    if self.chain.current and not self.indicator and abs(angle) <= 20:
      self.indicator = True
      self.emit(
        "turnChainStudy", phase="lamp_handoff", direction=kind, remaining=dist, lit=bool(cs.leftBlinker if kind == 1 else cs.rightBlinker)
      )
    eligible = self.chain.handoff and self.indicator and now - self.handoff >= 0.2 and now >= self.until and cs.parallaxAutoState in (1, 6)
    if event or eligible != self.was_eligible:
      phase = event or ("eligible" if eligible else "blocked")
      self.emit(
        "turnChainStudy",
        phase=phase,
        direction=kind,
        remaining=dist,
        actual=int(cs.parallaxAutoState),
        would_select=bool(eligible),
        held=bool(held),
        angle=round(angle, 1),
      )
    self.was_eligible = eligible
    if not self.chain.current:
      self.indicator = False

  def sample(self, cs, sm, now, cs_time):
    if not self.direction and (str(cs.gearShifter) != "drive" or sm["carrotMan"].atcType not in ("turn left", "turn right")):
      return
    nav, pose, cc = sm["carrotMan"], sm["livePose"], sm["carControl"]

    def fresh(k, limit=0.15):
      return sm.valid[k] and sm.alive[k] and 0 <= now - sm.logMonoTime[k] * 1e-9 < limit

    valid = (
      cs.canValid
      and str(cs.gearShifter) == "drive"
      and 0 <= now - cs_time < 0.15
      and fresh("carrotMan", 0.3)
      and nav.externalRouteActive
      and fresh("livePose")
      and pose.inputsOK
      and pose.posenetOK
      and pose.sensorsOK
      and pose.angularVelocityDevice.valid
      and fresh("modelV2")
      and fresh("carControl")
      and fresh("longitudinalPlan")
    )
    controls = (
      cc.enabled
      and cc.longActive
      and cc.latActive
      and not sm["longitudinalPlan"].fcw
      and not cs.cruiseCancelState
      and not cs.softHoldActive
      and not cs.brakeHoldActive
      and not cs.parkingBrake
      and cs.activateCruise >= 0
      and str(sm["modelV2"].meta.laneChangeState) == "off"
    )
    self.observe(
      now,
      cs,
      sm.logMonoTime["carrotMan"] * 1e-9,
      nav.xTurnInfo,
      nav.atcType,
      nav.xDistToTurn,
      pose.angularVelocityDevice.z,
      valid,
      controls,
    )
