"""Retired SPAS and parked-stalk paths must stay closed, even with cached flags.

joongyu01: our Kick has no panda flag (CANFD_BLINKER_KICK = 0 here, 32768 is PALISADE_CGW_TEST), so upstream's
"no Kick flag -> no 0x7B1/0x165/0x16A, never 0x3C1" gate is not taken. These ids go through the content checks in
safety_hyundai_canfd.h on every flag; the tests below assert only what those checks keep closed or open."""
import sys
import pytest
from opendbc.car.structs import CarParams
from opendbc.car.hyundai.spas import SPAS, APRK, EXTENDED, PATCH_DISABLE, DISABLE, ENABLE, DEFAULT, PRESENT, frame, checksum
from opendbc.safety.tests.libsafety import libsafety_py

pytestmark = pytest.mark.skipif(sys.platform != 'linux', reason='native CAN packet ABI requires Linux')


class Device:
  def __init__(self, flags=0, bus=0):
    self.s = libsafety_py.libsafety
    assert self.s.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, flags) == 0
    self.s.init_tests()
    self.t = 1_000_000
    self.bus = bus
    self.s.set_timer(self.t)

  def advance(self, us):
    self.t += us
    self.s.set_timer(self.t)

  def tx(self, addr, data, bus=None):
    return bool(self.s.safety_tx_hook(libsafety_py.make_CANPacket(addr, self.bus if bus is None else bus, data)))

  def rx(self, addr, data, bus=None):
    return self.s.safety_rx_hook(libsafety_py.make_CANPacket(addr, self.bus if bus is None else bus, data))

  def stock(self):
    for i in range(10):
      self.advance(20000)
      for a in SPAS:
        self.rx(a, frame(a, i, None, self.bus).dat)


# Upstream's retired-flag test, kept to what holds without its Kick gate: the reply-requesting disable never goes,
# nothing goes on bus 2, SPAS1/SPAS2/0x3C1 only on bus 0, 0x7B1 on bus 1 only on the camera-SCC harness (flag 8).
@pytest.mark.parametrize('flags', [0, 4096, 4096|16, 4096|16|8, 4096|4, 4096|16|128, 4096|32768|8, 4096|32768|8|16])
@pytest.mark.parametrize('bus', [0, 1, 2])
def test_retired_flags_cannot_transmit_even_after_stock_and_positive_ecu_replies(flags, bus):
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, flags) == 0
  safety.init_tests()
  for i in range(12):
    safety.set_timer(1000000+i*20000)
    for addr in SPAS:
      safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, frame(addr, i, None, bus).dat))
  for reply in ('0250030000000000', '0268030000000000'):
    safety.safety_rx_hook(libsafety_py.make_CANPacket(0x7B9, bus, bytes.fromhex(reply)))
  safety.set_timer(1230000)  # Keep stock fresh: retirement, not staleness, must deny TX.
  commands = [(APRK, DISABLE)]
  if bus != 0:
    commands += [(a, frame(a, 12, 'left', bus).dat) for a in SPAS]
    commands += [(0x3C1, bytes(8))]
  if bus == 2 or (bus == 1 and not flags & 8):
    commands += [(APRK, EXTENDED), (APRK, PATCH_DISABLE)]
  for addr, data in commands:
    assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data))


# HDA2 without the camera-SCC harness: no parking ECU UDS and no SPAS frame on bus 1
@pytest.mark.parametrize("flags", [16, 16 | 4, 4096 | 16])
def test_disabled_never_admits_uds_or_spas(flags):
  d = Device(flags, 1)
  d.stock()
  for data in (EXTENDED, DISABLE, ENABLE, DEFAULT, PRESENT, PATCH_DISABLE):
    assert not d.tx(APRK, data)
  for a in SPAS:
    assert not d.tx(a, frame(a, 0, "left", 1).dat)


# 732117e8 (11-17): HDA1 sends the parking ECU pause and SPAS1/SPAS2 like HDA2 (Kick, menu test, remote blinker, hazard).
# 0x7B1 only extended/default session, communication disable without reply (PATCH_DISABLE) and tester present; the
# forms that ask for a reply (DISABLE) or switch communication back on (ENABLE) stay refused; SPAS frames keep their
# shape check. The retired 4096 changes nothing.
@pytest.mark.parametrize("flags", [0, 4, 8, 2048, 4096 | 8])
def test_hda1_kick_path_shape_checks(flags):
  d = Device(flags, 0)
  d.stock()
  for data in (EXTENDED, PATCH_DISABLE, PRESENT, DEFAULT):
    assert d.tx(APRK, data)
  for data in (DISABLE, ENABLE, bytes.fromhex("023e000000000000"), bytes.fromhex("0211030000000000"), EXTENDED[:-1] + b"\x01"):
    assert not d.tx(APRK, data)
  for a in SPAS:
    assert d.tx(a, frame(a, 0, "left", 0).dat)
    assert not d.tx(a, frame(a, 0, "left", 0).dat, 2)  # wrong bus


def park_inputs(d, count, *, gear=0, wheel=0, gas=0, driver=False, stock_direction=None, include_stock=True):
  for addr, size in ((0x35, 32), (0xA0, 24)):
    data = bytearray(size)
    data[2] = count % 256
    if addr == 0x35:
      data[24] = gear
      data[5] = gas
    else:
      data[8] = wheel
    data[:2] = checksum(addr, data).to_bytes(2, 'little')
    d.rx(addr, data)
  if include_stock:
    for addr in SPAS:
      d.rx(addr, frame(addr, count % 256, stock_direction, d.bus).dat)
  data = bytearray.fromhex('12b0000000000000')
  if driver:
    data[4] = 1
    crc = 0
    for byte in data[1:]:
      crc ^= byte
      for _ in range(8):
        crc = ((crc << 1) ^ (0x1d if crc & 128 else 0)) & 255
    data[0] = crc ^ 0x65
  d.rx(0x3C1, data)


# SpasSteerTest: SPAS1 may carry the parking ECU's steering request - byte 3 0x4b, byte 11 mode 3/4/5, bytes 12-13
# angle - only while the wheels stand still; APRK UDS on bus 1 only for camera SCC
def test_spas_steer_request_only_while_stopped():
  d = Device(16 | 8 | 4, 0)
  request = bytearray(24)
  request[3], request[11], request[12:14] = 0x4B, 0x14, (900).to_bytes(2, 'little', signed=True)
  assert d.tx(0x165, bytes(request))
  for byte, value in ((11, 0x18), (3, 0x4A), (14, 1)):
    bad = bytearray(request)
    bad[byte] = value
    assert not d.tx(0x165, bytes(bad))
  park_inputs(d, 0, wheel=200)  # 6 km/h
  assert not d.tx(0x165, bytes(request))
  assert d.tx(0x165, bytes(24))  # the blinker path's all-zero frame still goes
  assert d.tx(APRK, EXTENDED, 1) and d.tx(APRK, EXTENDED, 0)
  assert not Device(16 | 4, 1).tx(APRK, EXTENDED, 1)


# BlinkerStalkTest 5/6 (HighBeamTest until 11-19, 11-18): a 0x3C1 frame with no blinker bit - the lever pushed (byte2 0x04) or pulled (byte3 0x04) -
# takes the plain shape check in any state
@pytest.mark.parametrize('flags', [0, 4096, 4253])
def test_highbeam_lever_frames_take_the_shape_check(flags):
  d = Device(flags)
  for b2, b3, ok in ((0x34, 0x00, True), (0x30, 0x04, True), (0x30, 0x08, False), (0x38, 0x00, False)):
    assert d.tx(0x3C1, bytes([0x12, 0xb0, b2, b3, 0, 0, 0, 0])) == ok
