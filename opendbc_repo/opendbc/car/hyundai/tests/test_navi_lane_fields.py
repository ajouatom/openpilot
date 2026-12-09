"""Receive-only lane metadata: POSITION is not the ego lane index.

SEGMENT can describe a future road. Neither raw count authorizes a lane change;
the route consumer must still reject reset/padding/unknown values.
"""
from pathlib import Path

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.dbc.generator.generator import create_dbc

DBC = 'hyundai_canfd_generated'


@pytest.mark.parametrize('address,payload,count', [
  (0x363, '8217d0000000000009000540709a0c00', 3),  # EV4, bus 0
  (0x363, '04dcd1000000000003000540506a4803', 2),  # PV5, bus 0
  (0x4B4, '03000d4050750420', 1),  # Ioniq 5/EV6 PE format: EV6 PE sample
  (0x4B4, '0c000140005a0890', 2),  # Ioniq 5
  (0x4B4, '0a000940306c0c00', 3),  # Ioniq 9
  (0x4B4, '00000140d06b0800', 2),  # Ioniq 5 N
])
def test_logged_position_lane_count(address, payload, count):
  data = bytes.fromhex(payload)
  parser = CANParser(DBC, [(address, 0)], 0)
  parser.update([(1_000_000_000, [(address, data, 0)])])
  offset = 8 if address == 0x363 else 0
  assert parser.vl[address]['MAP_LANE_COUNT'] == count == ((data[offset + 6] >> 2) & 15)
  assert parser.vl[address]['POS_OFFSET'] == int.from_bytes(data[offset:offset + 2], 'little') & 8191


@pytest.mark.parametrize('address,payload,fow,count', [
  (0x099, '27131effffffffffdb0539034450fcffffffffffffffffff', 4, 4),  # EV4
  (0x4B9, 'd00779053170fcff', 1, 3),  # EV6 PE: future segment differs from POSITION=1
  (0x4B9, 'ce07410324700000', 4, 2),  # Ioniq 5
])
def test_logged_segment_metadata_preserves_raw_bytes(address, payload, fow, count):
  data = bytes.fromhex(payload)
  parser = CANParser(DBC, [(address, 0)], 0)
  parser.update([(1_000_000_000, [(address, data, 0)])])
  signals = parser.vl[address]
  assert signals['SEGMENT_FOW'] == fow
  assert signals['SEGMENT_LANE_COUNT'] == count
  offset = 8 if address == 0x099 else 0
  raw = {f'BYTE_{i + 1}': byte for i, byte in enumerate(data[offset:offset + 8])}
  assert all(signals[name] == value for name, value in raw.items())
  # Existing consumers/packers use BYTE_*; descriptive aliases must not zero them.
  packed = CANPacker(DBC).make_can_msg(address, 0, raw)[1]
  assert packed[offset:offset + 8] == data[offset:offset + 8]


@pytest.mark.parametrize('raw', range(16))
def test_legacy_and_wrapped_layouts_match_and_keep_unknown_codes(raw):
  payload = bytes([0, 0, 0, 0, raw | (raw << 4), 0, raw << 2, 0])
  parser = CANParser(DBC, [(address, 0) for address in (0x4B4, 0x363, 0x4B9, 0x099)], 0)
  parser.update([(1_000_000_000, [
    (0x4B4, payload, 0), (0x363, bytes(8) + payload, 0),
    (0x4B9, payload, 0), (0x099, bytes(8) + payload + bytes(8), 0),
  ])])
  assert parser.vl[0x4B4]['MAP_LANE_COUNT'] == parser.vl[0x363]['MAP_LANE_COUNT'] == raw
  for name in ('SEGMENT_FOW', 'SEGMENT_LANE_COUNT'):
    assert parser.vl[0x4B9][name] == parser.vl[0x099][name] == raw


def test_generated_dbc_matches_source(tmp_path):
  dbc_dir = Path(__file__).resolve().parents[3] / 'dbc'
  create_dbc(str(dbc_dir / 'generator' / 'hyundai'), 'hyundai_canfd.dbc', str(tmp_path))
  filename = f'{DBC}.dbc'
  assert (tmp_path / filename).read_text(encoding='utf-8') == (dbc_dir / filename).read_text(encoding='utf-8')
