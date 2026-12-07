"""Receive-only stock admission retained by Panda/Kick after legacy TX removal."""
import pytest
from opendbc.car.hyundai.spas import StockMonitor, SPAS, frame, compatible, checksum


def test_supplied_vectors_match():
  assert frame(0x16A, 0, "left", 0).dat.hex() == "db65000000000000000000000000000060000000000000000000000000000000"
  assert frame(0x16A, 0, "right", 0).dat.hex() == "848c000000000000000000000000000080000000000000000000000000000000"


@pytest.mark.parametrize('bus', [0, 1, 4, 5])
@pytest.mark.parametrize('fault', [None, 'wrong_bus', 'wrong_dlc', 'bad_crc', 'repeat', 'stale', 'clock_back', 'insufficient'])
def test_stock_contract_requires_ten_fresh_advancing_crc_valid_frames(bus, fault):
  monitor = StockMonitor(bus)
  assert compatible({bus: SPAS}, bus)
  assert not compatible({bus: {0x165: 16, 0x16A: 32}}, bus)
  count = 9 if fault == 'insufficient' else 12
  for i in range(count):
    now = 10.+i*.02
    for addr in SPAS:
      message = frame(addr, (250 if fault == 'repeat' else 250+i) % 256, None, bus)
      data = message.dat
      assert int.from_bytes(data[:2], 'little') == checksum(addr, data)
      if i == count-1 and fault == 'bad_crc': data = bytes([data[0] ^ 1])+data[1:]
      if i == count-1 and fault == 'wrong_dlc': data = data[:-1]
      monitor.observe(addr, bus+1 if fault == 'wrong_bus' else bus, data, now)
  stamp = now+.11 if fault == 'stale' else now-.1 if fault == 'clock_back' else now
  assert monitor.stock_ready(stamp) == (fault is None)
  assert not hasattr(monitor, 'update')  # no legacy sender remains


def test_stalk_replay_matches_contributor_and_preserves_knob():
  from opendbc.car.hyundai.stalk_trial import replay, crc
  original = bytes.fromhex('f880300000000000')
  assert replay(original, 'left').dat.hex() == 'de90304000000000'
  for knob in (0, 0x10, 0x20, 0x24, 0x30, 0x34):
    for counter in range(16):
      data = bytearray(original)
      data[1], data[2] = counter << 4, knob
      data[0] = crc(data[1:])
      for direction in ('left', 'right'):
        out = replay(data, direction).dat
        assert out[2] == knob and out[1] >> 4 == (counter+1) % 16
        assert out[0] == crc(out[1:])
