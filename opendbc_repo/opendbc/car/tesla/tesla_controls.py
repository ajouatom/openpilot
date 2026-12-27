"""Receive-only Tesla extension-bus gestures, armed by a positive release."""


class Hold:
  def __init__(self):
    self.armed = False
    self.side = self.start = self.last = 0

  def feed(self, stamp, side):
    if side is None or not 0 < stamp - self.last <= 250_000_000:
      self.armed = False
      self.side = 0
    self.last = stamp
    if side == 0:
      self.armed = True
      self.side = 0
    elif self.armed and side:
      if not self.side:
        self.side, self.start = side, stamp
      elif side != self.side:
        self.armed = False
      elif stamp - self.start >= 600_000_000:
        self.armed = False
        return side
    return 0


class TeslaControls:
  def __init__(self, wheel, stalk):
    self.wheel_action, self.stalk_action = wheel, stalk
    self.wheel, self.stalk = Hold(), Hold()
    self.counter = None

  def observe(self, packets, now):
    events = []
    for stamp, frames in packets:
      for address, data, bus in frames:
        if bus != 1 or not 0 <= now - stamp <= 250_000_000:
          continue
        if address == 0x3C2 and self.wheel_action:
          if len(data) == 8 and data[0] & 3 == 0:
            continue
          side = None
          if (len(data) == 8 and data[0] & 0x7b == 0x29 and
              not (data[2] & 63 or data[3] & 63 or data[4] & 15)):
            side = {0x55: 0, 0x56: -1, 0x59: 1}.get(data[1])
          fired = self.wheel.feed(stamp, side)
          if fired and self.wheel_action in (1, 2):
            events.append(("laneLeft" if fired < 0 else "laneRight") if self.wheel_action == 1 else "gapAdjustCruise")
        elif address == 0x229 and self.stalk_action:
          position = None
          if len(data) == 3:
            counter = data[1] & 15
            if not data[2] & 3 and (self.counter is None or (counter - self.counter) % 16 == 1):
              position = {0: 0, 3: 1}.get((data[1] >> 4) & 7)
            self.counter = counter
          if self.stalk.feed(stamp, position) and self.stalk_action in (1, 2, 3):
            events.append(("AlwaysLateral", "ExperimentalMode", "carrotCruise")[self.stalk_action - 1])
    return events[0] if len(events) == 1 else None
