"""Tesla set-speed requests. DI_state, not a transmitted packet, confirms a change."""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.values import TeslaFlags, TeslaSafetyFlags

MS = 1_000_000
BUTTONS = {"accelCruise": 1, "decelCruise": -1, "accelCruiseLong": 5, "decelCruiseLong": -5}


def selected(cp):
  return (cp.brand == "tesla" and cp.carFingerprint in ("TESLA_MODEL_3", "TESLA_MODEL_Y")
          and cp.pcmCruise and cp.openpilotLongitudinalControl and not (cp.passive or cp.dashcamOnly or cp.notCar)
          and cp.flags & TeslaFlags.HAS_VEHICLE_BUS and cp.flags & TeslaFlags.SPEED_SYNC
          and len(cp.safetyConfigs) == 1 and cp.safetyConfigs[0].safetyParam & TeslaSafetyFlags.LONG_CONTROL
          and bool(cp.safetyConfigs[0].safetyParam & TeslaSafetyFlags.SPEED_SYNC))


def neutral_wheel(data):
  return (len(data) == 8 and data[0] & 3 == 1 and data[0] & 0x78 == 0x28 and data[1] == 0x55
          and not (data[2] & 63 or data[3] & 63 or data[4] & 15))


def ui_frame(template, step, counter):
  a, b = template[0] & 0xf8 | step, template[1] & 0xf0 | (counter & 15)
  return CanData(0x213, bytes((a, b, (a + b + 0x15) & 255)), 1)


class SpeedSynchronizer:
  def __init__(self):
    self.wheel = self.ui = self.counter = self.native = self.units = None
    self.wheel_ns = self.ui_ns = self.di_ns = self.last_ns = 0
    self.request = self.pending = self.release = None
    self.tokens = 30
    self.refill_ns = 0
    self.ui_counter = 0
    self.block_until = 0
    self.status = ""
    self.status_ns = 0

  def report(self, reason, stamp):
    self.status, self.status_ns = reason, stamp

  def cancel(self, stamp, reason="control unavailable"):
    if self.pending or self.request:
      self.report(reason, stamp)
    self.pending = self.request = None
    self.block_until = max(self.block_until, stamp + 600 * MS)

  def observe(self, packets):
    for stamp, frames in packets:
      for addr, data, bus in frames:
        if bus == 193 and addr in (0x213, 0x3C2):
          self.cancel(stamp, "CAN rejected")
        elif bus == 1 and addr == 0x3C2:
          if len(data) == 8 and data[0] & 3 == 0:
            continue
          if stamp <= self.wheel_ns or not neutral_wheel(data):
            self.wheel = None
            self.cancel(stamp, "wheel busy/invalid")
          else:
            self.wheel = bytes(data)
          self.wheel_ns = stamp
        elif bus == 1 and addr == 0x213:
          if stamp <= self.ui_ns or len(data) != 3 or data[2] != (data[0] + data[1] + 0x15) & 255 or data[0] & 7:
            self.ui = self.release = None
            self.cancel(stamp, "UI busy/invalid")
          else:
            self.ui = bytes(data)
            self.ui_counter = data[1] & 15
          self.ui_ns = stamp
        elif bus == 0 and addr == 0x286:
          self._feedback(data, stamp)

  def _feedback(self, data, stamp):
    if stamp <= self.di_ns or len(data) != 8 or data[0] != (0x88 + sum(data[1:])) & 255:
      self.native = None
      self.cancel(stamp, "invalid feedback")
      return
    previous, self.counter = self.counter, data[1] & 15
    self.di_ns = stamp
    units, speed = data[3] & 1, (data[2] << 1 | data[1] >> 7) / 2
    if (previous is not None and (self.counter - previous) % 16 != 1 or
        (data[1] >> 4) & 7 not in (2, 4) or (data[3] >> 1) & 15 in (3, 4, 9) or
        not 1 < speed < 254 or self.units not in (None, units)):
      self.native = None
      self.cancel(stamp, "invalid cruise state")
    else:
      if self.native != speed:
        if self.pending or self.request:
          self.report(f"DI changed: {speed:g} {'km/h' if units else 'mph'}", stamp)
        self.pending = self.request = None
      self.native = speed
    self.units = units

  def submit(self, button, now, metric, minimum, maximum):
    if (button not in BUTTONS or self.native is None or self.units != int(metric) or self.pending or self.request
        or now < self.block_until or not 0 <= now - self.di_ns <= 250 * MS):
      if not (self.pending or self.request):
        if self.native is None or not 0 <= now - self.di_ns <= 250 * MS:
          self.report("no fresh DI", now)
        elif self.units != int(metric):
          self.report("units mismatch", now)
        else:
          self.report("input blocked", now)
      return
    ticks = BUTTONS[button]
    target = self.native + ticks
    if abs(ticks) == 5:
      target = (self.native // 5 + 1) * 5 if ticks > 0 else ((self.native - 0.5) // 5) * 5
    scale = 1 if metric else 1.609344
    if all(minimum <= speed * scale <= maximum for speed in (target, self.native + ticks)):
      self.request = (now, ticks)
      self.report("queued", now)
    else:
      self.report("speed out of range", now)

  def update(self, CC, CS, now):
    out = CS.out
    safe = (CC.enabled and CC.longActive and not CC.cruiseControl.cancel and out.canValid and not out.canTimeout
            and out.gearShifter == structs.CarState.GearShifter.drive and out.cruiseState.enabled
            and not (out.brakePressed or out.gasPressed or out.standstill or out.accFaulted or out.stockAeb
                     or out.stockFcw or out.espDisabled or out.espActive or out.vehicleSensorsInvalid
                     or out.doorOpen or out.seatbeltUnlatched or out.steerFaultPermanent or out.steerFaultTemporary
                     or out.invalidLkasSetting or CS.summon)
            and self.native is not None and 0 <= now - self.di_ns <= 250 * MS
            and self.wheel is not None and 0 <= now - self.wheel_ns <= 150 * MS
            and (not self.last_ns or 0 <= now - self.last_ns <= 100 * MS))
    self.last_ns = now
    if not safe:
      self.cancel(now, "stale DI" if now - self.di_ns > 250 * MS else
                  "wheel unavailable" if self.wheel is None or now - self.wheel_ns > 150 * MS else
                  "driver override" if out.gasPressed or out.brakePressed else "control unavailable")
    if self.release:
      sent, frame = self.release
      self.release = None
      return [frame] if 0 <= now - sent <= 100 * MS else []
    if not safe or now < self.block_until:
      return []
    if self.tokens == 30:
      self.refill_ns = now
    elif now >= self.refill_ns + 1050 * MS:
      self.tokens += 1
      self.refill_ns = now
    fallback = False
    if self.pending:
      sent, ticks, primary = self.pending
      if now - sent < 1000 * MS:
        return []
      self.pending = None
      if not primary or now - sent > 1100 * MS or self.di_ns <= sent + 800 * MS:
        self.report("no DI change", now)
        return []
      fallback = True
    elif self.request:
      stamp, ticks = self.request
      if not 0 <= now - stamp <= 100 * MS:
        self.request = None
        self.report("request expired", now)
        return []
    else:
      return []
    if not self.tokens:
      self.request = None
      self.report("rate limited", now)
      return []
    primary = not fallback and self.ui is not None and self.ui[0] & 8 and 0 <= now - self.ui_ns <= 1150 * MS
    if primary:
      phase = (now - self.ui_ns) % (500 * MS)
      if phase < 20 * MS or phase >= 475 * MS:
        return []
      step = {1: 1, 5: 2, -1: 3, -5: 4}[ticks]
      frame = ui_frame(self.ui, step, self.ui_counter + 1)
      self.ui_counter = (self.ui_counter + 2) & 15
      self.release = (now, ui_frame(self.ui, 0, self.ui_counter))
    else:
      data = bytearray(self.wheel)
      data[3] = (data[3] & 0xc0) | (ticks & 63)
      frame = CanData(0x3C2, bytes(data), 1)
    self.request = None
    self.pending = (now, ticks, bool(primary))
    self.report("UI: waiting for DI" if primary else "wheel fallback: waiting for DI" if fallback else "wheel: waiting for DI", now)
    self.block_until = now + 20 * MS
    self.tokens -= 1
    return [frame]
