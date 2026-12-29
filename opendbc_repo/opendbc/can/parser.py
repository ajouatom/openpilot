import time
import math
import numbers
from collections import defaultdict, deque
from dataclasses import dataclass, field

from opendbc.car.carlog import carlog
from opendbc.can.dbc import DBC, Signal, SignalType
from opendbc.can import native


MAX_BAD_COUNTER = 5
CAN_INVALID_CNT = 5


def get_raw_value(dat: bytes | bytearray, sig: Signal) -> int:
  ret = 0
  i = sig.msb // 8
  bits = sig.size
  while 0 <= i < len(dat) and bits > 0:
    lsb = sig.lsb if (sig.lsb // 8) == i else i * 8
    msb = sig.msb if (sig.msb // 8) == i else (i + 1) * 8 - 1
    size = msb - lsb + 1
    d = (dat[i] >> (lsb - (i * 8))) & ((1 << size) - 1)
    ret |= d << (bits - size)
    bits -= size
    i = i - 1 if sig.is_little_endian else i + 1
  return ret


@dataclass
class MessageState:
  address: int
  name: str
  size: int
  signals: list[Signal]
  ignore_alive: bool = False
  ignore_checksum: bool = False
  ignore_counter: bool = False
  enforce_size: bool = False  # Opt-in for protocol variants sharing an address.
  frequency: float = 0.0
  timeout_threshold: float = 1e5  # default to 1Hz threshold
  vals: list[float] = field(default_factory=list)
  all_vals: list[list[float]] = field(default_factory=list)
  timestamps: deque[int] = field(default_factory=lambda: deque(maxlen=500))
  counter: int = 0
  counter_fail: int = 0
  first_seen_nanos: int = 0
  last_warning_log_nanos: int = 0
  decoder: object | None = field(default=None, init=False, repr=False, compare=False)

  # Registered messages share the parser's address/name views.
  outputs: tuple[list[str], dict, dict, dict] | None = field(default=None, init=False, repr=False, compare=False)

  def rate_limited_log(self, last_update_nanos: int, msg: str) -> None:
    if (last_update_nanos - self.last_warning_log_nanos) >= 1_000_000_000:
      carlog.warning(f"CANParser: {hex(self.address)} {self.name} {msg}")
      self.last_warning_log_nanos = last_update_nanos

  def _decode(self, dat: bytes):
    if self.decoder is not None:
      return self.decoder.decode(bytes(dat))

    values, checks = [], []
    decoded = native.raw_values(dat, self.signals) if native.raw_values is not None else None
    for i, sig in enumerate(self.signals):
      if decoded is not None:
        tmp = decoded[i]
      else:
        tmp = get_raw_value(dat, sig)
        if sig.is_signed:
          tmp -= ((tmp >> (sig.size - 1)) & 1) * (1 << sig.size)
      if sig.calc_checksum is not None or sig.type == SignalType.COUNTER:
        checks.append((sig, tmp))
      values.append(tmp * sig.factor + sig.offset)
    return values, checks

  def parse(self, nanos: int, dat: bytes) -> bool:
    if self.enforce_size and len(dat) != self.size:
      return False
    checksum_failed = False
    counter_failed = False

    if self.first_seen_nanos == 0:
      self.first_seen_nanos = nanos

    tmp_vals, checks = self._decode(dat)
    for sig, tmp in checks:
      if not self.ignore_checksum and sig.calc_checksum is not None:
        expected_checksum = sig.calc_checksum(self.address, sig, bytearray(dat))
        if tmp != expected_checksum:
          checksum_failed = True
          self.rate_limited_log(nanos, f"checksum failed: received {hex(tmp)}, calculated {hex(expected_checksum)}")

      if not self.ignore_counter and sig.type == SignalType.COUNTER:
        if not self.update_counter(tmp, sig.size):
          counter_failed = True

    # must have good counter and checksum to update data
    if checksum_failed or counter_failed:
      return False

    if not self.vals:
      self.all_vals = [[] for _ in self.signals]
      # Bind history only after the first accepted frame. update() clears
      # the lists in place, so subsequent samples need no dictionary rebinding.
      if self.outputs is not None:
        names, _, history, _ = self.outputs
        history.update(zip(names, self.all_vals, strict=True))

    self.vals[:] = tmp_vals
    if self.outputs is None:
      for samples, value in zip(self.all_vals, tmp_vals, strict=True):
        samples.append(value)
    else:
      names, latest, _, timestamps = self.outputs
      if native.publish is not None:
        native.publish(names, tmp_vals, self.all_vals, latest, timestamps, nanos)
      else:
        for name, value, samples in zip(names, tmp_vals, self.all_vals, strict=True):
          samples.append(value)
          latest[name] = value
          timestamps[name] = nanos

    self.timestamps.append(nanos)

    if self.frequency < 1e-5 and len(self.timestamps) >= 3:
      dt = (self.timestamps[-1] - self.timestamps[0]) * 1e-9
      if (dt > 1.0 or (self.timestamps.maxlen is not None and len(self.timestamps) >= self.timestamps.maxlen)) and dt != 0:
        self.frequency = min(len(self.timestamps) / dt, 100.0)
        self.timeout_threshold = (1_000_000_000 / self.frequency) * 10
    return True

  def update_counter(self, cur_count: int, cnt_size: int) -> bool:
    if ((self.counter + 1) & ((1 << cnt_size) - 1)) != cur_count:
      self.counter_fail = min(self.counter_fail + 1, MAX_BAD_COUNTER)
    elif self.counter_fail > 0:
      self.counter_fail -= 1
    self.counter = cur_count
    return self.counter_fail < MAX_BAD_COUNTER

  def valid(self, current_nanos: int, bus_timeout: bool) -> bool:
    if self.ignore_alive:
      return True
    if not self.timestamps:
      if self.first_seen_nanos != 0 and (current_nanos - self.first_seen_nanos) < 2e9:  # 2초 유예
        return True
      #print(f"Not Seen {self.name} on bus {self.address} has no timestamps yet, first seen at {self.first_seen_nanos} ns")
      return False
    if (current_nanos - self.timestamps[-1]) > self.timeout_threshold:
      #print(f"Timeout {self.name} on bus {self.address} timed out: {current_nanos - self.timestamps[-1]} ns since last update")
      return False
    return True


class VLDict(dict):
  def __init__(self, parser):
    super().__init__()
    self.parser = parser

  def __getitem__(self, key):
    if key not in self:
      self.parser._add_message(key)
    return super().__getitem__(key)


class CANParser:
  def __init__(self, dbc_name: str, messages: list[tuple[str | int, int]], bus: int, ignore_counter: bool = False,
               *, dbc_overlay: str | None = None):
    self.dbc_name: str = dbc_name
    self.bus: int = bus
    self.dbc: DBC = DBC(dbc_name, overlay=dbc_overlay) if dbc_overlay is not None else DBC(dbc_name)
    self.ignore_counter: bool = ignore_counter

    self.vl: dict[int | str, dict[str, float]] = VLDict(self)
    self.vl_all: dict[int | str, dict[str, list[float]]] = {}
    self.ts_nanos: dict[int | str, dict[str, int]] = {}
    # Latest raw payload for each message that passed counter/checksum validation.
    self.dat: dict[int, bytes] = {}
    self.addresses: set[int] = set()
    self.message_states: dict[int, MessageState] = {}
    self.seen_addresses: set[int] = set()
    self.controls_ready = False
    self._updated_lists: list[list[float]] = []

    for name_or_addr, freq in messages:
      if isinstance(name_or_addr, numbers.Number):
        msg = self.dbc.addr_to_msg.get(int(name_or_addr))
      else:
        msg = self.dbc.name_to_msg.get(name_or_addr)
      if msg is None:
        raise RuntimeError(f"could not find message {name_or_addr!r} in DBC {dbc_name}")
      if msg.address in self.addresses:
        raise RuntimeError("Duplicate Message Check: %d" % msg.address)

      self._add_message(name_or_addr, freq)

    self.can_invalid_cnt: int = CAN_INVALID_CNT
    self.last_nonempty_nanos: int = 0
    self._last_update_nanos: int = 0

  def _add_message(self, name_or_addr: str | int, freq: int | None = None, ignore_counter: bool = False) -> None:
    if isinstance(name_or_addr, numbers.Number):
      msg = self.dbc.addr_to_msg.get(int(name_or_addr))
    else:
      msg = self.dbc.name_to_msg.get(name_or_addr)
    assert msg is not None
    assert msg.address not in self.addresses

    self.addresses.add(msg.address)
    signal_names = list(msg.sigs.keys())
    signals_dict = {s: 0.0 for s in signal_names}
    dict.__setitem__(self.vl, msg.address, signals_dict)
    dict.__setitem__(self.vl, msg.name, signals_dict)
    self.vl_all[msg.address] = defaultdict(list)
    self.vl_all[msg.name] = self.vl_all[msg.address]
    self.ts_nanos[msg.address] = {s: 0 for s in signal_names}
    self.ts_nanos[msg.name] = self.ts_nanos[msg.address]

    state = MessageState(
      address=msg.address,
      name=msg.name,
      size=msg.size,
      signals=list(msg.sigs.values()),
      ignore_alive=freq is not None and math.isnan(freq),
      ignore_counter=ignore_counter or self.ignore_counter,
    )
    state.outputs = (signal_names, signals_dict, self.vl_all[msg.address], self.ts_nanos[msg.address])
    state.first_seen_nanos = time.monotonic_ns()  # 등록시 즉시 타임스탬프 설정
    if freq is not None and freq > 0:
      state.frequency = freq
    else:
      # if frequency not specified, assume 1Hz until we learn it
      freq = 1
    state.timeout_threshold = (1_000_000_000 / freq) * 10

    # Wide signals keep the existing arbitrary-precision conversion and rounding.
    if native.Decoder is not None and all(1 <= sig.size <= 53 for sig in state.signals):
      state.decoder = native.Decoder(state.signals)
    self.message_states[msg.address] = state

  @property
  def bus_timeout(self) -> bool:
    # A nonempty bus in this update has zero elapsed time for every possible timeout.
    if self._last_update_nanos == self.last_nonempty_nanos:
      return False

    ignore_alive = all(s.ignore_alive for s in self.message_states.values())
    bus_timeout_threshold = 500 * 1_000_000
    for st in self.message_states.values():
      if st.timeout_threshold > 0:
        bus_timeout_threshold = min(bus_timeout_threshold, st.timeout_threshold)
    return ((self._last_update_nanos - self.last_nonempty_nanos) > bus_timeout_threshold) and not ignore_alive

  @property
  def can_valid(self) -> bool:
    valid = True
    counters_valid = True
    bus_timeout = self.bus_timeout
    for state in self.message_states.values():
      if state.counter_fail >= MAX_BAD_COUNTER:
        counters_valid = False
        state.rate_limited_log(self._last_update_nanos, f"counter invalid, {state.counter_fail=} {MAX_BAD_COUNTER=}")
      if not state.valid(self._last_update_nanos, bus_timeout):
        valid = False
        state.rate_limited_log(self._last_update_nanos, "not valid (timeout or missing)")

    # TODO: probably only want to increment this once per update() call
    self.can_invalid_cnt = 0 if valid else min(self.can_invalid_cnt + 1, CAN_INVALID_CNT)
    return self.can_invalid_cnt < CAN_INVALID_CNT and counters_valid

  def update(self, strings, sendcan: bool = False):
    if strings and not isinstance(strings[0], list | tuple):
      strings = [strings]

    # Only lists populated by the previous update need clearing. Retain their
    # identity: vl_all aliases and consumers holding a list see the same clear.
    for values in self._updated_lists:
      values.clear()
    self._updated_lists.clear()

    updated_addrs: set[int] = set()
    for entry in strings:
      t = entry[0]
      frames = entry[1]
      bus_empty = True
      for address, dat, src in frames:
        if src != self.bus:
          continue
        if self.controls_ready:
          self.seen_addresses.add(address)
        bus_empty = False
        state = self.message_states.get(address)
        if state is None or len(dat) > 64:
          continue
        if state.parse(t, dat):
          if address not in updated_addrs:
            self._updated_lists.extend(state.all_vals)
            updated_addrs.add(address)
          self.dat[address] = bytes(dat)

      if not bus_empty:
        self.last_nonempty_nanos = t

      self._last_update_nanos = t

    return updated_addrs


class CANDefine:
  def __init__(self, dbc_name: str):
    dbc = DBC(dbc_name)

    dv = defaultdict(dict)
    for val in dbc.vals:
      sgname = val.name
      address = val.address
      msg = dbc.addr_to_msg.get(address)
      if msg is None:
        raise KeyError(address)
      msgname = msg.name
      parts = val.def_val.split()
      values = [int(v) for v in parts[::2]]
      defs = parts[1::2]
      dv[address][sgname] = dict(zip(values, defs, strict=True))
      dv[msgname][sgname] = dv[address][sgname]

    self.dv = dict(dv)
