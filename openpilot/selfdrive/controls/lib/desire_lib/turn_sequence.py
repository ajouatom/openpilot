"""Separate an announced successor from repeated guidance at the same junction."""
import math


class TurnSequence:
  def __init__(self):
    self.reset()

  def reset(self):
    self.route = self.last = self.pending = self.promoted = self.straight = None
    self.travel = 0.
    self.accepted = False
    self.released = None

  def update(self, now, navigation, speed, wheel, yaw, override, map_valid):
    if navigation is None or yaw is None or not all(map(math.isfinite, (speed, wheel, yaw, now))) or not 0.5 < speed < 15:
      self.reset()
      return None
    route, maneuvers = navigation
    if not route or not len(maneuvers):
      self.reset()
      return None
    step = maneuvers[0]
    side, distance = step.modifier, step.distance
    if step.type != 'turn' or side not in ('left', 'right') or not -10 <= distance <= 130:
      self.reset()
      return None
    if route != self.route or self.last is None or not 0 < now - self.last <= .2:
      self.reset()
      self.route = route
    else:
      self.travel += speed * (now - self.last)
    self.last = now
    if override:
      self.released = None
    elif self.released is None:
      self.released = now

    # The sender reports the next *leg length* separately. Never infer a new
    # intersection from a distance jump or from the indicator alone.
    signed_wheel = wheel if side == 'left' else -wheel
    if self.accepted:
      expected, leg = self.pending[3:]
      if (not map_valid or override or side != expected or now - self.pending[0] > 12 or distance > self.promoted[1] + 3 or
          abs(self.travel - self.pending[1] + distance - leg) > 12 or signed_wheel > 80):
        self.reset()
        return None
      return side
    if distance <= 8 and signed_wheel > 80 and len(maneuvers) >= 2:
      nxt = maneuvers[1]
      if nxt.type == 'turn' and nxt.modifier in ('left', 'right') and 30 <= nxt.distance <= 120:
        self.pending = (now, self.travel + distance, side, nxt.modifier, nxt.distance)
        self.promoted = self.straight = None
        return None
    if self.pending is None:
      return None
    start, origin, previous, expected, leg = self.pending
    advance = self.travel - origin
    if now - start > 12 or advance > leg + 3:
      self.reset()
      return None
    if self.promoted is None:
      if distance <= 10 and side == previous and now - start < 3:
        return None
      if side != expected or distance < 20 or abs(distance + advance - leg) > 12:
        self.reset()
        return None
      self.promoted = (now, distance)
    t0, initial_distance = self.promoted
    if side != expected or distance > initial_distance + 4 or abs(distance + advance - leg) > 12:
      self.reset()
      return None
    # Retain the announced pair, never stale pixels. Count only uninterrupted
    # frames with a current, matching map after the first turn.
    if not map_valid or abs(wheel) > 40 or abs(yaw) > .12:
      self.straight = None
      return None
    if self.straight is None:
      self.straight = now
    if (self.released is not None and now - self.released >= .8 and
        now - self.straight >= .3 and now - t0 >= .6 and advance >= 10 and
        initial_distance - distance >= 5 and 10 <= distance <= 45):
      self.accepted = True
      return side
    return None
