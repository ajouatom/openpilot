import pytest

from opendbc.can import CANDefine, CANParser


@pytest.mark.parametrize('gear,frame_100,frame_110', [
  ('P', '44298700feff0f00000000009704000004ffff000800ffff', 'f4fce2008001080000193c000000000000000f0000000000ff1f00000004ffff'),
  ('D', 'de24cd0090fe49ff5a0300007c3ff6ff54ffff000800ffff', 'd2152700000108f0001b2cfd0024000095fe4aff65030000890000005004ffff'),
  ('N', 'ca202000a9ff8c03490000003000020064ff06000000ffff', '103a2f00000108f0001ba00400240000a2fff2034c0000003c0000006004ffff'),
  ('R', '4d9cc200feff59ffe0ffffff3332000074ffff000000ffff', '044dd000000108f0001bb4fc00240000000026ffe3ffffffff1f00007004ffff'),
])
def test_bus1_logged_gear(gear, frame_100, frame_110):
  dbc = 'kia_ev4_rx_bus1'
  parser = CANParser(dbc, [(0x100, 0), (0x110, 0)], 1)
  parser.update([(1_000_000_000, [(0x100, bytes.fromhex(frame_100), 1), (0x110, bytes.fromhex(frame_110), 1)])])
  enums = CANDefine(dbc).dv
  for address in (0x100, 0x110):
    assert enums[address]['GEAR'][parser.vl[address]['GEAR']] == gear


@pytest.mark.parametrize('bus,address,encoded,expected', [
  (0, 0x360, [254, 255, 0], [127, 127, 0]),
  (1, 0x360, [254, 255, 0], [254, 255, 0]),
  (2, 0x0F5, [253, 255, 1], [126, 127, 0]),
])
def test_bus_specific_sequence_wrap(bus, address, encoded, expected):
  parser = CANParser(f'kia_ev4_rx_bus{bus}', [(address, 0)], bus)
  for tick, (raw, sequence) in enumerate(zip(encoded, expected), start=1):
    payload = bytes(2) + bytes([raw]) + bytes(29)
    parser.update([(tick * 10_000_000, [(address, payload, bus)])])
    assert parser.vl[address]['RX_SEQUENCE'] == sequence
