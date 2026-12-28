"""Receive-only Tesla extension-bus gestures, armed by a positive release."""


WHEEL_KEYS = ("TeslaWheelLeftTap", "TeslaWheelRightTap", "TeslaWheelLeftHold", "TeslaWheelRightHold")
STALK_KEYS = ("TeslaStalkHalfTap", "TeslaStalkFullTap")
HOLD_NS = 600_000_000


class Hold:
  def __init__(self):
    self.armed = False
    self.side = self.start = self.last = 0

  def feed(self, stamp, side, *, stalk=False, tap_allowed=True):
    if side is None or not 0 < stamp - self.last <= 250_000_000:
      self.armed = False
      self.side = 0
    self.last = stamp
    if side == 0:
      tap = self.armed and self.side and self.tap_allowed and stamp - self.start < HOLD_NS
      previous = self.side
      self.armed = True
      self.side = 0
      if tap:
        return previous, False
    elif self.armed and side:
      if not self.side:
        self.side, self.start = side, stamp
        self.tap_allowed = tap_allowed
      elif stalk and (side == 2 or self.side == 2):
        # A full press passes through the first detent on both edges.
        self.side = 2
      elif side != self.side:
        self.armed = False
      elif stamp - self.start >= HOLD_NS:
        self.armed = False
        return side, True
    return None


class TeslaControls:
  def __init__(self, wheel, stalk, assignments=(0, 0, 0, 0, 0, 0)):
    left, right, left_hold, right_hold, half, full = assignments
    wheel = wheel if wheel in (1, 2) else 0
    self.wheel_actions = {
      (-1, False): left, (1, False): right,
      (-1, True): wheel if not left_hold else left_hold - 1,
      (1, True): wheel if not right_hold else right_hold - 1,
    }
    self.stalk_action = {1: "AlwaysLateral", 2: "ExperimentalMode", 3: "carrotCruise"}.get(stalk)
    self.stalk_taps = {1: half, 2: full}
    self.wheel, self.stalk = Hold(), Hold()
    self.counter = None
    self.engaged_since = self.last = 0

  def reset(self):
    self.wheel.armed = self.stalk.armed = False
    self.engaged_since = self.last = 0
    self.counter = None

  def observe(self, packets, now, *, engaged=False):
    if not engaged or not 0 < now - self.last <= 250_000_000:
      self.engaged_since = 0
    if engaged and not self.engaged_since:
      self.engaged_since = now
    self.last = now
    events = []
    for stamp, frames in packets:
      for address, data, bus in frames:
        if bus != 1 or not 0 <= now - stamp <= 250_000_000:
          continue
        if address == 0x3C2 and any(self.wheel_actions.values()):
          if len(data) == 8 and data[0] & 3 == 0:
            continue
          side = None
          if (len(data) == 8 and data[0] & 0x7b == 0x29 and
              not (data[2] & 63 or data[3] & 63 or data[4] & 15)):
            side = {0x55: 0, 0x56: -1, 0x59: 1}.get(data[1])
          fired = self.wheel.feed(stamp, side)
          if fired:
            action = self.wheel_actions[fired]
            if action == 1:
              events.append("laneLeft" if fired[0] < 0 else "laneRight")
            elif action in (2, 3):
              events.append("gapAdjustCruise" if action == 2 else "carrotCruise")
        elif address == 0x229 and (self.stalk_action or any(self.stalk_taps.values())):
          position = None
          if len(data) == 3:
            counter = data[1] & 15
            if not data[2] & 3 and (self.counter is None or (counter - self.counter) % 16 == 1):
              position = {0: 0, 3: 1, 4: 2}.get((data[1] >> 4) & 7)
            self.counter = counter
          eligible = bool(self.engaged_since and stamp - self.engaged_since >= 500_000_000)
          fired = self.stalk.feed(stamp, position, stalk=True, tap_allowed=eligible)
          if fired:
            side, held = fired
            if held and self.stalk_action:
              events.append(self.stalk_action)
            elif not held and eligible and self.stalk_taps[side] in (1, 2):
              events.append("gapAdjustCruise" if self.stalk_taps[side] == 1 else "carrotCruise")
    return events[0] if len(events) == 1 else None
