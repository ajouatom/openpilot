"""Bounded native remote indication; this observer never initiates steering."""

MIN_FLASHES = 3
FLASH_TIMEOUT = 4.0
LANE_TIMEOUT = 15.0


def lane_state(model):
  meta = getattr(model, 'meta', None)
  return str(getattr(meta, 'laneChangeState', 'unknown')), str(getattr(meta, 'laneChangeDirection', 'none'))


class BluetoothTap:
  def __init__(self, now, direction, device, model):
    self.created, self.direction, self.device = now, direction, device
    self.first_sent = None
    self.flashes, self.on_since = 0, None
    self.may_follow = lane_state(model)[0] in ('off', 'preLaneChange')
    self.lane_started = self.lane_finished = False

  def sent(self, now):
    # Recovered acknowledgement must not restart either deadline or flash counting.
    if self.first_sent is None:
      self.first_sent = now

  def permission(self, now):
    if self.lane_finished or now < self.created:
      return False
    if self.lane_started:
      return self.first_sent is not None and 0 <= now-self.first_sent < LANE_TIMEOUT
    return (0 <= now-self.first_sent < 1.) if self.first_sent is not None else now-self.created < 1.6

  def update(self, now, cs, model, lateral_active):
    if self.first_sent is None:
      return 0 <= now-self.created < 1.6
    elapsed = now-self.first_sent
    if not 0 <= elapsed < LANE_TIMEOUT:
      return False
    # blinkerLamp is raw CAN lamp phase, unlike the smoothed left/rightBlinker.
    lamp = getattr(cs, 'blinkerLamp', 0)
    if lamp == self.direction:
      if self.on_since is None:
        self.on_since = now
    elif lamp == 0:
      if self.on_since is not None and now-self.on_since >= .1:
        self.flashes += 1
      self.on_since = None
    else:
      return False

    phase, direction = lane_state(model)
    changing = phase in ('laneChangeStarting', 'laneChangeFinishing')
    matching = direction == ('left' if self.direction == 1 else 'right')
    lamps = int(bool(getattr(cs, 'leftBlinker', False))) + 2 * int(bool(getattr(cs, 'rightBlinker', False)))
    if (not self.lane_started and self.may_follow and self.permission(now) and lateral_active and
        phase == 'laneChangeStarting' and matching and lamps == self.direction):
      self.lane_started = True
    if self.lane_started and not self.lane_finished:
      opposite_torque = getattr(cs, 'steeringPressed', False) and (
        getattr(cs, 'steeringTorque', 0.) * (1 if self.direction == 1 else -1) < 0)
      if (not lateral_active or getattr(cs, 'cruiseCancelState', False) or opposite_torque or
          phase == 'unknown' or changing and not matching):
        return False
      if changing:
        return True
      self.lane_finished = True  # Never join the next change or renew steering permission.
    # Stop on the third falling edge unless the admitted change is still running.
    # Missing/stuck phase feedback has a finite timeout, never an endless hold.
    return self.flashes < MIN_FLASHES and elapsed < FLASH_TIMEOUT
