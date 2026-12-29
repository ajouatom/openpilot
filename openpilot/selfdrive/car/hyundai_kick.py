"""Coordinate native Kick output with external adapters and model lamp isolation."""
from collections import deque
from openpilot.common.tbt_signal import TBT_RIGHT
from openpilot.common.runtime_diagnostics import PhaseTiming
from openpilot.selfdrive.car.bluetooth_tap import BluetoothTap

from opendbc.car.hyundai.values import HyundaiSafetyFlags, HyundaiExtFlags
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.stalks import CLASSIC_STALK, ALT_STALK, decode_stalk
from opendbc.car.hyundai.spas import StockMonitor, SPAS
from openpilot.selfdrive.carrot.bluetooth.model import atomic_json, read_json, RUNTIME
from tools.jetlink.blink_owner import Owner  # noqa: TID251 -- shared physical output lease
from tools.jetlink.blink_protocol import Process, fresh  # noqa: TID251 -- common indicator policy worker


class KickLease:
  """Only the I/O worker touches the cross-process lock. A frame can revoke immediately."""
  def __init__(self, io, owner):
    self.clock = io.clock
    self.owner = owner
    self.request = self.grant = (None, 0.)
    self.last = None
    io.every(self.service)

  @property
  def session(self):
    return self.request[0]

  @property
  def renewed(self):
    return self.grant[1]

  @property
  def held(self):
    session, renewed = self.grant
    return session is not None and session is self.session and 0 <= self.clock() - renewed < .2

  def acquire(self, enabled):
    session, requested = self.request
    now = self.clock()
    if not enabled:
      self.request = (None, 0.)
    else:
      if session is None or now - requested >= .2 or (self.grant[0] is session and not self.held):
        session = object()
      self.request = session, now

  def service(self):
    request = self.request
    session, requested = request
    previous, renewed = self.grant
    if previous is not None and (previous is not session or self.clock() - renewed >= .2):
      self.grant = (None, 0.)
      self.owner.acquire(False)
    if session is None or self.clock() - requested >= .2 or request is self.last:
      return
    self.last = request
    self.owner.acquire(True)
    if self.owner.held and session is self.session and 0 <= self.clock() - requested < .2:
      self.grant = session, self.owner.renewed
    else:
      self.grant = (None, 0.)
      self.owner.acquire(False)


def write_mask(value, valid=None):
  stamp, direction = value
  path = RUNTIME / 'boundary-indicator.json'
  previous = read_json(path, {})
  previous = previous if isinstance(previous, dict) else {}
  mask = previous.get('mask', 0)
  if type(mask) is not int or mask not in (1, 2, 3) or not 0 <= stamp - previous.get('time', -100.) < 20:
    mask = 0
  journal = {'time': stamp, 'direction': direction, 'mask': mask | direction}
  if valid is None or valid():
    atomic_json(path, journal)


class KickJournal:
  """Only persist lamp isolation across restarts. A submission is not an acknowledgement."""
  def __init__(self, io, lease):
    self.lease = lease
    self.pending = self.confirmed = None
    io.every(self.service)

  def submit(self, value):
    self.pending = (self.lease.session, value)

  def ready(self, direction, now):
    ack = self.confirmed
    return (ack is not None and ack[0] is self.lease.session and ack[1] == direction and
            0 <= now - ack[2] < .2 and self.lease.held)

  def service(self):
    pending = self.pending
    if pending is None:
      return
    session, value = pending
    stamp, direction = value
    if self.confirmed == (session, direction, stamp):
      return
    def valid():
      return (self.pending is pending and session is self.lease.session and self.lease.held and
              0 <= self.lease.clock() - stamp < .1)

    if not valid():
      return
    try:
      write_mask(value, valid)
    except (OSError, TypeError, ValueError):
      self.confirmed = None
      raise
    if valid():
      self.confirmed = session, direction, stamp


class KickOutput:
  def __init__(self, cp, params, *, event=None):
    self.configured = (cp.brand == 'hyundai' and not cp.passive and
                       any(cfg.safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK for cfg in cp.safetyConfigs))
    self.params = params
    self.update_timing = PhaseTiming()
    self.event = event
    self.owner = Owner('CANFD Kick', nonblocking_acquire=True)
    self.journal = None
    self.bus = CanBus(cp).ECAN if self.configured else None
    self.stalk_address = ALT_STALK if getattr(cp, 'extFlags', 0) & HyundaiExtFlags.CANFD_ALT_BLINKER_STALKS else CLASSIC_STALK
    self.contract = StockMonitor(self.bus)
    self.contract_admitted = False
    self.next_update = self.last_journal = 0.
    self.direction = 0
    self.driver_stamp = self.driver_pressed_at = -1.
    self.driver_direction = None
    self.driver_tap = 0
    self.driver_counts = [0, 0]
    self.source_counts = None
    self.worker = None
    self.source_session = None
    self.source = (None, None)
    self.managed = False
    self.worker_retry = self.feedback_at = 0.
    self.record = {}
    self.seen = deque(maxlen=256)
    self.request_id = None
    self.tbt_lane_id = None
    self.tbt_admitted = False
    self.bluetooth_lane_id = self.bluetooth_lane_device = None
    self.bluetooth_tap = None
    self.request_side = 0
    self.accepted_id = None
    self.last_sent = -1.
    self.first_sent = None
    self.request_started = self.tap_until = 0.
    self.tapping = False
    self.ready = False

  def bind_io(self, io):
    self.owner = KickLease(io, self.owner)
    self.journal = KickJournal(io, self.owner)
    self.managed = True
    io.background.every(lambda: self._manage_source(io.clock()), .05)

  def _manage_source(self, now):
    # Only the settings worker starts, polls and reaps processes. A new
    # enable session cannot inherit a source that was still starting at OFF.
    wanted = self.source_session
    session, worker = self.source
    if worker is not None:
      if session is not wanted or worker.process.poll() is not None:
        self.source = (None, None)
        self.worker_retry = now + 1.
        worker.close()
      return
    if wanted is not None and now >= self.worker_retry:
      try:
        worker = Process('blink_source.py', 'kick')
      except OSError:
        self.worker_retry = now + 5.
        return
      if wanted is self.source_session:
        self.source = (wanted, worker)
      else:
        worker.close()

  def lane_permission(self, now):
    # Permission belongs to this accepted transmission. Neither the lamp mask
    # nor a queued/stalled write can extend it into another request.
    if not (self.owner.held and self.ready and self.request_id is not None and self.accepted_id == self.request_id
            and fresh(self.last_sent, now, .2) and fresh(self.record.get('stamp'), now, .2) and self.record.get('ok') is True):
      return 0
    if self.bluetooth_lane_live(now):
      return self.request_side - 2
    hold = self.record.get('hold')
    if (self.tbt_admitted and isinstance(hold, dict) and self.tbt_lane_id == self.request_id == self.record.get('tbt_lane_request') == hold.get('id')
        and hold.get('source') == 'lane' and hold.get('direction') == 'right'):
      return TBT_RIGHT
    return 0

  def observe_driver(self, frames, cs, now):
    if not self.configured:
      return
    # USB/BLE can synthesize lever input. Trust the selected independent message only
    # after Kick has acquired the shared lease and drained their commands.
    exclusive = (self.owner.held and 0 <= now - self.owner.renewed < .2 and
                 self.params.get_bool('CanfdBlinkerKick') and self.params.get_bool('IsOnroad') and cs.canValid)
    source_counts = (getattr(cs, 'leftBlinkerStalkCount', 0), getattr(cs, 'rightBlinkerStalkCount', 0))
    # Preserve ordinary lever events while Kick is off or awaiting ownership.
    # Apply deltas so changing the source cannot manufacture a lever press.
    if self.source_counts is None:
      self.driver_counts = list(source_counts)
    elif not exclusive:
      for index in range(2):
        self.driver_counts[index] = (self.driver_counts[index] + source_counts[index] - self.source_counts[index]) % 256
    self.source_counts = source_counts
    if not exclusive or not 0 <= now - self.driver_stamp < .35:
      self.driver_direction = None
    if exclusive:
      for stamp, packets in frames:
        for address, data, bus in packets:
          if address in SPAS and bus == self.bus:
            if 0 <= now - stamp / 1e9 < .1:
              self.contract.observe(address, bus, data, stamp / 1e9)
              if self.contract.stock[address].consecutive == 0 or (
                  self.request_id is not None and self.contract.stock[address].consecutive < 2):
                self.contract_admitted = False
            else:
              self.contract.stock[address].consecutive = 0
              self.contract_admitted = False
          if address != self.stalk_address or bus != self.bus:
            continue
          lever = decode_stalk(address, data)
          if lever is None or not 0 <= now - stamp / 1e9 < .35:
            self.driver_direction, self.driver_stamp = None, -1.
            continue
          direction, self.driver_tap = lever
          # Establish neutral after startup, loss or an invalid frame before
          # accepting a new press. Count even a press/release in one CAN batch.
          if self.driver_direction is not None:
            if direction in (1, 2) and not self.driver_direction & direction:
              index = direction - 1
              self.driver_counts[index] = (self.driver_counts[index] + 1) % 256
              self.driver_pressed_at = now
            self.driver_direction = direction
          elif direction == 0:
            self.driver_direction = 0
          self.driver_stamp = stamp / 1e9
    cs.turnSignalDriverValid = exclusive and self.driver_direction is not None and 0 <= now - self.driver_stamp < .35
    cs.turnSignalDriverDirection = self.driver_direction if cs.turnSignalDriverValid else 0
    permission = self.lane_permission(now) if cs.turnSignalDriverValid and not self.driver_direction else 0
    if self.journal is not None:
      ack = self.journal.confirmed
      if ack is not None and self.journal.ready(ack[1], now):
        cs.kickIndicatorMask, cs.kickIndicatorMaskMonoTime = ack[1], int(ack[2] * 1e9)
    cs.kickLaneRequest = permission
    cs.kickLaneRequestMonoTime = int(self.last_sent * 1e9) if permission else 0
    if self.stalk_address == ALT_STALK and cs.turnSignalDriverValid:
      cs.blinkerLever = 1 if self.driver_tap else 2 if self.driver_direction else 0
    cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount = self.driver_counts

  def update(self, valid, now):
    self.update_timing.reset()
    enabled = self.configured and valid and self.params.get_bool('IsOnroad') and self.params.get_bool('CanfdBlinkerKick')
    self.update_timing.mark('kick_params')
    if not enabled or now >= self.next_update:
      self.owner.acquire(enabled)
      self.next_update = now + .05
    self.update_timing.mark('kick_owner')
    if not enabled or not self.owner.held:
      self.direction = 0
      self.contract = StockMonitor(self.bus)
      self.contract_admitted = False
    # Require ten advancing CRC-valid stock frames before a new request.
    # During an admitted session the ECU may deliberately go quiet; the
    # independent driver message must remain fresh throughout that session.
    stock_ready = self.contract.stock_ready(now)
    if self.request_id is None:
      self.contract_admitted = stock_ready
    driver_active = self.driver_direction not in (None, 0) or 0 <= now - self.driver_pressed_at < .2
    driver_valid = self.driver_direction is not None and 0 <= now - self.driver_stamp < .35
    self.update_timing.mark('kick_contract')
    return enabled and self.owner.held and self.contract_admitted and driver_valid and not driver_active

  def request(self, cs, now, initialized, ready, *, clock=None, model=None, lateral_active=False):
    """Translate the existing source's fresh hold/tap into a leased SPAS direction."""
    enabled = self.configured and self.params.get_bool('IsOnroad') and self.params.get_bool('CanfdBlinkerKick')
    if not enabled:
      self.source_session = None
    elif initialized and self.source_session is None:
      self.source_session = object()
    if not self.managed:
      self._manage_source(now)
    session, worker = self.source
    worker = worker if session is self.source_session else None
    if self.worker is not worker:
      self.worker, self.record = worker, {}
    record = self.worker.latest() if self.worker is not None else None
    # The producer may publish while latest() drains the socket. Judge its
    # timestamp after the read, using the caller's live or replay clock.
    if clock is not None:
      now = clock()
    if isinstance(record, dict):
      self.record = record
    record = self.record
    self.ready = bool(enabled and ready and initialized and cs.canValid and str(cs.gearShifter) == 'drive' and
                      not cs.blinkerLever and not (cs.leftBlinker and cs.rightBlinker))
    healthy = self.ready and fresh(record.get('stamp'), now, .2) and record.get('ok') is True
    hold = record.get('hold')
    candidate = hold if isinstance(hold, dict) else None
    if candidate is None:
      events = record.get('events', [])
      if isinstance(events, list):
        candidate = next((event for event in reversed(events[-4:]) if isinstance(event, dict) and
                          fresh(event.get('time'), now, .4)), None)
    candidate = candidate or {}
    ident = candidate.get('id')
    side = {'left': 3, 'right': 4}.get(candidate.get('direction'), 0)
    valid_request = isinstance(ident, str) and 0 < len(ident) <= 100 and side != 0
    if self.request_id is not None:
      continuing = (self.tapping and now < self.tap_until or
                    not self.tapping and valid_request and ident == self.request_id and side == self.request_side)
      if self.bluetooth_tap is not None:
        devices = record.get('devices', [])
        continuing = (healthy and hold is None and isinstance(devices, list) and self.bluetooth_tap.device in devices and
                      self.bluetooth_tap.update(now, cs, model, lateral_active))
      opposite = cs.rightBlinker if self.request_side == 3 else cs.leftBlinker
      ended = not healthy or not continuing or opposite or now - self.request_started >= 300.
      if self.bluetooth_lane_id is not None and (ended or not self.bluetooth_lane_live(now)):
        self.bluetooth_lane_id = self.bluetooth_lane_device = None
      if self.tbt_lane_id is not None and (ended or record.get('tbt_lane_request') != self.tbt_lane_id):
        self.tbt_admitted = False
        self.tbt_lane_id = None
      if ended:
        if self.event is not None:
          self.event('canfdIndicatorRequestEnd', request=self.request_id, side=self.request_side,
                     now=now, started=self.request_started, first_sent=self.first_sent,
                     healthy=healthy, continuing=bool(continuing), opposite=bool(opposite), ready=self.ready,
                     source_stamp=record.get('stamp'), source_ok=record.get('ok'),
                     source_origin=record.get('indicator_origin'), tbt_phase=record.get('tbt_phase'),
                     bluetooth_flashes=self.bluetooth_tap.flashes if self.bluetooth_tap else None,
                     bluetooth_lane_started=self.bluetooth_tap.lane_started if self.bluetooth_tap else False,
                     bluetooth_lane_finished=self.bluetooth_tap.lane_finished if self.bluetooth_tap else False)
        self.request_id, self.request_side, self.accepted_id = None, 0, None
        self.bluetooth_tap = None
    if valid_request and ident not in self.seen:
      # Consume rejected/expired requests too. Recovery requires a new policy edge.
      self.seen.append(ident)
      if healthy and self.request_id is None and fresh(candidate.get('time'), now, .4) and not (cs.leftBlinker or cs.rightBlinker):
        self.request_id, self.request_side = ident, side
        self.request_started, self.tap_until = now, now + 1.6
        self.tbt_admitted = False
        self.tbt_lane_id = (ident if side == 4 and isinstance(hold, dict) and hold.get('source') == 'lane' and
                            record.get('tbt_lane_request') == ident else None)
        self.first_sent = None
        self.tapping = not isinstance(hold, dict)
        # Only Events.read's validated explicit Bluetooth taps carry a device.
        # Autonomous observations and low-speed held turns must remain lamp-only.
        device = candidate.get('device')
        devices = record.get('devices', [])
        if self.tapping and isinstance(device, str) and isinstance(devices, list) and device in devices:
          self.bluetooth_lane_id, self.bluetooth_lane_device = ident, device
          self.bluetooth_tap = BluetoothTap(now, side - 2, device, model)
    return self.request_side if healthy else 0

  def bluetooth_lane_live(self, now):
    devices = self.record.get('devices', [])
    return (self.ready and self.tapping and self.bluetooth_tap is not None and self.bluetooth_tap.permission(now) and
            self.bluetooth_lane_id is not None and
            self.request_id == self.bluetooth_lane_id and isinstance(devices, list) and self.bluetooth_lane_device in devices and
            self.record.get('hold') is None and self.record.get('ok') is True and fresh(self.record.get('stamp'), now, .2))

  def feedback(self, cs, now, frames):
    """Acknowledge submitted SPAS frames; the common source separately observes the lamps."""
    sent = self.request_id is not None and any(
      address == 0x16A and len(data) == 32 and (data[16] >> 5) & 7 == self.request_side
      for address, data, _ in frames)
    if sent:
      if self.first_sent is None:
        self.first_sent = now
        if self.tapping:
          self.tap_until = now + 1.
      if self.bluetooth_tap is not None:
        self.bluetooth_tap.sent(now)
      self.accepted_id = self.request_id
      self.last_sent = now
    elif not fresh(self.last_sent, now, .2):
      self.accepted_id = None
    if self.worker is not None and now >= self.feedback_at:
      driver = cs.blinkerLever or self.driver_direction not in (None, 0) or now - self.driver_pressed_at < .2
      state = 'driver_override' if driver else 'ready' if self.ready else 'waiting'
      self.worker.send({'stamp': now, 'state': state, 'available': self.ready,
                        'accepted_id': self.accepted_id if self.ready else None,
                        'first_sent': self.first_sent if self.ready and self.accepted_id else None})
      self.feedback_at = now + .05

  def isolate(self, frames, model, now):
    if not self.configured:
      return frames
    directions = {data[16] >> 5 for addr, data, _ in frames if addr == 0x16A and len(data) == 32}
    direction = 1 if 3 in directions else 2 if 4 in directions else 0
    if not direction:
      return frames
    if self.owner.held:
      try:
        if direction == 2 and self.tbt_lane_id is not None and model is not None and not model.meta.indicatorIsolationMask:
          self.tbt_admitted = True
        if direction != self.direction or now - self.last_journal >= .1:
          value = (now, direction)
          if self.journal is None:
            write_mask(value)
          else:
            self.journal.submit(value)
          self.direction, self.last_journal = direction, now
        if (model is not None and model.meta.indicatorIsolationMask & direction and
            (self.journal is None or self.journal.ready(direction, now))):
          return frames
      except (OSError, TypeError, ValueError):
        pass
    # Wait for modeld to acknowledge ownership before physical lamp feedback can arrive.
    return [frame for frame in frames if frame[0] not in (0x165, 0x16A)]
