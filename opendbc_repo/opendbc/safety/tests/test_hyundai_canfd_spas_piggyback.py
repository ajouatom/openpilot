# CanfdBlinkerKick on a car whose parking ECU keeps sending SPAS1/SPAS2 (Ioniq 5 PE: no 0x7B9 reply, 10-24..11-05):
# while the stock stream is on bus 0, panda holds our frame and sends it right behind the next stock frame
# (safety_rx_tx_hook) instead of queueing it at a random moment next to the stock one (same-id collision, bus-off).
from opendbc.car.structs import CarParams
from opendbc.car.hyundai.spas import SPAS, checksum, frame
from opendbc.safety.tests.libsafety import libsafety_py

PARAM = 1 | 4 | 8 | 16  # EV gas, long, camera SCC, HDA2 (Ioniq 5 PE)
SPAS1, SPAS2 = 0x165, 0x16A


class Device:
  def __init__(self, param=PARAM):
    self.s = libsafety_py.libsafety
    assert self.s.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param) == 0
    self.s.init_tests()
    self.t = 1_000_000
    self.s.set_timer(self.t)

  def advance(self, us):
    self.t += us
    self.s.set_timer(self.t)

  def tx(self, addr, counter, blink="left"):
    pkt = libsafety_py.make_CANPacket(addr, 0, frame(addr, counter, blink, 0).dat)
    self.s.safety_tx_buffered_for_fwd = False
    allowed = bool(self.s.safety_tx_hook(pkt))
    return allowed, bool(self.s.safety_tx_buffered_for_fwd)

  def stock(self, addr, counter):
    """a stock frame arrives on bus 0: what panda sends right behind it, or None"""
    pkt = libsafety_py.make_CANPacket(addr, 0, frame(addr, counter, None, 0).dat)
    assert self.s.safety_rx_hook(pkt)
    out = libsafety_py.ffi.new("CANPacket_t *")
    if not self.s.safety_rx_tx_hook(pkt, out):
      return None
    assert out[0].addr == addr and out[0].bus == 0
    return bytes(out[0].data)[:SPAS[addr]]


def test_direct_while_the_ecu_is_silent():
  d = Device()
  assert d.tx(SPAS2, 10) == (True, False)  # no stock stream seen: queued as before
  d.stock(SPAS2, 1)
  d.advance(150_000)  # stream gone for longer than HYUNDAI_SPAS_PB_STOCK_US
  assert d.tx(SPAS2, 11) == (True, False)
  assert d.stock(SPAS2, 2) is None


def test_carnival_receive_contract_does_not_allow_transmitting_lever_inputs():
  d = Device(188 | KICK)  # Recorded Carnival safety configuration plus the existing Kick permission.
  for address, data in ((0x417, bytes.fromhex('4f20000700040001')), (0x3C1, bytes(8))):
    for bus in (0, 1, 2):
      assert not d.s.safety_tx_hook(libsafety_py.make_CANPacket(address, bus, data))
  for side in ('left', 'right'):
    d.stock(SPAS2, 1)
    assert d.tx(SPAS2, 2, side) == (True, True)
    assert d.stock(SPAS2, 2) == bytes(frame(SPAS2, 3, side, 0).dat)


def test_held_and_sent_right_behind_the_next_stock_frame():
  d = Device()
  d.stock(SPAS2, 1)
  d.advance(7_000)
  assert d.tx(SPAS2, 10) == (True, True)  # accepted, but held instead of queued
  d.advance(13_000)
  assert d.stock(SPAS2, 2) == bytes(frame(SPAS2, 3, "left", 0).dat)  # our payload, stock counter + 1
  assert d.stock(SPAS2, 3) is None  # sent once
  # newest frame wins while held; SPAS1 has its own slot
  d.tx(SPAS2, 11)
  assert d.tx(SPAS2, 12) == (True, True)
  assert d.tx(SPAS1, 5) == (True, False)  # no stock SPAS1 seen yet
  d.stock(SPAS1, 1)
  assert d.tx(SPAS1, 6) == (True, True)
  assert d.stock(SPAS2, 4) == bytes(frame(SPAS2, 5, "left", 0).dat)
  assert d.stock(SPAS1, 2) == bytes(frame(SPAS1, 6, "left", 0).dat)  # SPAS1 keeps the host counter


def test_direct_flag_turns_the_piggyback_off():
  d = Device(PARAM | 1024)  # CANFD_SPAS_DIRECT: CanfdBlinkerKickMode 2/3
  d.stock(SPAS2, 1)
  assert d.tx(SPAS2, 10) == (True, False)  # queued at once, next to the stock stream
  assert d.stock(SPAS2, 2) is None


def test_a_stale_held_frame_is_dropped():
  d = Device()
  d.stock(SPAS2, 1)
  assert d.tx(SPAS2, 10) == (True, True)
  d.advance(60_000)  # longer than HYUNDAI_SPAS_PB_HOLD_US: the host stopped sending
  assert d.stock(SPAS2, 2) is None


def test_bad_stock_frame_cannot_release_a_pending_command():
  d = Device()
  d.stock(SPAS2, 1)
  assert d.tx(SPAS2, 10) == (True, True)
  bad = bytearray(frame(SPAS2, 2, None, 0).dat)
  bad[0] ^= 1
  for data in (bytes(8), bytes(bad)):
    pkt = libsafety_py.make_CANPacket(SPAS2, 0, data)
    out = libsafety_py.ffi.new("CANPacket_t *")
    assert not d.s.safety_rx_tx_hook(pkt, out)
  assert d.stock(SPAS2, 2) == bytes(frame(SPAS2, 3, "left", 0).dat)


def test_invalid_frames_are_neither_sent_nor_held():
  d = Device()
  d.stock(SPAS2, 1)
  bad = bytearray(frame(SPAS2, 10, "left", 0).dat)
  bad[20] = 0x55
  pkt = libsafety_py.make_CANPacket(SPAS2, 0, bytes(bad))
  d.s.safety_tx_buffered_for_fwd = False
  assert not d.s.safety_tx_hook(pkt) and not d.s.safety_tx_buffered_for_fwd
  assert d.stock(SPAS2, 2) is None


def test_spas2_continues_the_stock_counter():
  # Tucson 11-12: with the host counter the receiver took our SPAS2 only when the two sequences met (every 5.12 s)
  for param in (PARAM, 4 | 8 | 16 | 2048):  # Ioniq 5 PE; GV80 2022 (SPAS2 only, no stock SPAS1)
    d = Device(param)
    for stock_counter in (1, 254, 255):
      d.stock(SPAS2, stock_counter)
      d.advance(7_000)
      assert d.tx(SPAS2, 10) == (True, True)
      d.advance(13_000)
      nxt = (stock_counter + 1) % 256
      assert d.stock(SPAS2, nxt) == bytes(frame(SPAS2, (nxt + 1) % 256, "left", 0).dat)  # wraps 255 -> 0, CRC redone


def test_hazard_values_trail_the_stock_counter():
  # Tucson 11-24 (02_logs s79): BLINKER_CONTROL 1/2 (CanfdHazardTest) go out as stock - 1, so the next stock value-0 frame
  # is 2 ahead of ours instead of repeating our counter; every other value keeps stock + 1 (Kick/menu 3/4 unchanged)
  def held(value, counter):
    data = bytearray(frame(SPAS2, counter, None, 0).dat)
    data[16] = value << 5
    data[:2] = checksum(SPAS2, data).to_bytes(2, 'little')
    return data
  for value in range(8):
    for stock_counter in (0, 1, 255):
      d = Device()
      d.stock(SPAS2, (stock_counter - 1) % 256)
      d.advance(7_000)
      d.s.safety_tx_buffered_for_fwd = False
      assert d.s.safety_tx_hook(libsafety_py.make_CANPacket(SPAS2, 0, bytes(held(value, 10))))
      assert d.s.safety_tx_buffered_for_fwd
      d.advance(13_000)
      want = (stock_counter + (255 if value in (1, 2) else 1)) % 256  # 0 -> 255, 255 -> 254 for 1/2
      assert d.stock(SPAS2, stock_counter) == bytes(held(value, want)), (value, stock_counter)


def test_hazard_session_keeps_trailing_through_its_value_0_frames():
  # fast hazard (CanfdHazardTest 2 / remote) sends 1 for 0.2 s and 0 for 0.1 s: the 0s stay stock - 1 so the counter never
  # jumps inside the session; 200 ms after the last 1/2, or on a 3-7 frame, it is stock + 1 again (review 11-24)
  def held(value, counter):
    data = bytearray(frame(SPAS2, counter, None, 0).dat)
    data[16] = value << 5
    data[:2] = checksum(SPAS2, data).to_bytes(2, 'little')
    return data
  def step(d, value, stock_counter):
    d.advance(7_000)
    d.s.safety_tx_hook(libsafety_py.make_CANPacket(SPAS2, 0, bytes(held(value, 10))))
    d.advance(13_000)
    return d.stock(SPAS2, stock_counter)
  d = Device()
  d.stock(SPAS2, 9)
  assert step(d, 1, 10) == bytes(held(1, 9))
  assert step(d, 0, 11) == bytes(held(0, 10))  # off phase of the fast hazard: still trailing
  for c in range(12, 23):  # 220 ms of stock frames, nothing held
    d.advance(20_000)
    assert d.stock(SPAS2, c) is None
  assert step(d, 0, 23) == bytes(held(0, 24))  # 260 ms after the last 1: back to + 1
  assert step(d, 2, 24) == bytes(held(2, 23))
  assert step(d, 3, 25) == bytes(held(3, 26))  # a Kick frame ends the trail at once
  assert step(d, 0, 26) == bytes(held(0, 27))


def test_any_blinker_control_value_is_a_lamp_command_other_bits_stay_refused():
  # BLINKER_CONTROL 1 ("hazards"): the remote hazard on cars without a camera 0x1ea (11-17). 11-19: all 8 values, so
  # CanfdHazardTest 10-17 can try 2 ("hazards button backlight") and 5-7 on the Tucson; the low 5 bits stay zero
  d = Device()
  d.stock(SPAS2, 1)
  assert d.tx(SPAS2, 10, "hazards") == (True, True)
  assert d.stock(SPAS2, 2) == bytes(frame(SPAS2, 1, "hazards", 0).dat)  # hazards trail the stock counter (s79, 11-24)
  def raw(counter, byte16):
    data = bytearray(frame(SPAS2, counter, None, 0).dat)
    data[16] = byte16
    data[:2] = checksum(SPAS2, data).to_bytes(2, 'little')
    return libsafety_py.make_CANPacket(SPAS2, 0, bytes(data))
  for value in range(8):
    assert d.s.safety_tx_hook(raw(11 + value, value << 5))
  assert not d.s.safety_tx_hook(raw(20, (2 << 5) | 1))


def test_gv80_parking_ecu_lamp_fields_are_allowed():
  # 11-20 GV80 auto-parking logs: byte 18 = 0x40 rides with BLINKER_CONTROL 3/4, byte 3 = 0x26 while the parking
  # system is armed. Exactly those values pass; anything else in those bytes stays refused
  d = Device()
  def raw(counter, byte3, byte18):
    data = bytearray(frame(SPAS2, counter, "left", 0).dat)
    data[3], data[18] = byte3, byte18
    data[:2] = checksum(SPAS2, data).to_bytes(2, 'little')
    return libsafety_py.make_CANPacket(SPAS2, 0, bytes(data))
  assert d.s.safety_tx_hook(raw(1, 0x01, 0x40)) and d.s.safety_tx_hook(raw(2, 0x26, 0x40))
  assert not d.s.safety_tx_hook(raw(3, 0x01, 0x41)) and not d.s.safety_tx_hook(raw(4, 0x27, 0x40))


def test_hda1_allows_the_parking_ecu_and_spas_ids():
  # 11-17: HDA1 (camera SCC + long, no HDA2) takes 0x7B1 and SPAS1/SPAS2 like HDA2; before only the piggyback copy left
  d = Device(4 | 8)
  uds = libsafety_py.make_CANPacket(0x7B1, 0, bytes([0x02, 0x10, 0x03, 0, 0, 0, 0, 0]))
  assert d.s.safety_tx_hook(uds)  # extended session request
  bad = libsafety_py.make_CANPacket(0x7B1, 0, bytes([0x02, 0x11, 0x01, 0, 0, 0, 0, 0]))
  assert not d.s.safety_tx_hook(bad)  # ECU reset stays refused
  d.stock(SPAS2, 1)
  assert d.tx(SPAS2, 10, "hazards") == (True, True)  # piggyback as before, now also allowed by the list
  direct = Device(4 | 8 | 1024)
  assert direct.tx(SPAS2, 10, "left") == (True, False)  # KickMode 2/3: queued directly

