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


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('payload,dir3,dir4', [
  ('0dfdc2c7f952000000000000000000000020010000000000', 0, 0),
  ('850d0ef84babe1501f0d1b0d1b0d160d0020010000000000', 1, 1),
  ('b7eeddb6113a3aa006000c00000000000020010000000000', 2, 2),
  ('83a8cc901afc35600f000e000c0010000020010000000000', 2, 1),
  ('ba15ec36651de9900e000c000d000e000020010000000000', 1, 2),
  ('87ca6cfacbfd184006000600060006000020010000000000', 0, 1),
])
def test_wheel_directions(bus, payload, dir3, dir4):
  dbc = f'kia_ev4_rx_bus{bus}'
  parser = CANParser(dbc, [(0xA0, 0)], bus)
  data = bytes.fromhex(payload)
  parser.update([(1_000_000_000, [(0xA0, data, bus)])])
  enums = CANDefine(dbc).dv[0xA0]
  for channel, direction in ((3, dir3), (4, dir4)):
    field = f'WHEEL_DIRECTION_{channel}'
    assert parser.vl[0xA0][field] == direction
    assert enums[field] == {0: 'NO_INDICATION', 1: 'FORWARD', 2: 'REVERSE'}
    assert parser.vl[0xA0][f'WHEEL_TICK_COUNT_{channel}'] == data[channel + 2]


@pytest.mark.parametrize('address,payload,angle', [
  (0x100, 'fc4de1000f0a1207440200000e003a0054ffff000000ffff', -181.0),
  (0x110, '7e27cc00000108f0001bc012002400000f0a120773020000f23f00005004ffff', -181.0),
  (0x100, 'ddeccf0026fef3f869000000f23ff6ff54ffff000000ffff', 180.5),
  (0x110, 'e4dadb0080010800001940ed000000002bfef3f8690000000c0000005004ffff', 180.5),
])
def test_bus1_logged_steering_angle(address, payload, angle):
  parser = CANParser('kia_ev4_rx_bus1', [(address, 0)], 1)
  parser.update([(1_000_000_000, [(address, bytes.fromhex(payload), 1)])])
  assert parser.vl[address]['STEERING_ANGLE'] == pytest.approx(angle)


def test_bus1_steering_angle_outliers():
  enums = CANDefine('kia_ev4_rx_bus1').dv
  assert enums[0x100]['STEERING_ANGLE'] == {-32768: 'OUT_OF_RANGE'}
  assert enums[0x110]['STEERING_ANGLE'] == {32767: 'OUT_OF_RANGE'}


@pytest.mark.parametrize('address,length', [
  (0x65, 32), (0x6F, 8), (0x10A, 32), (0x120, 32),
  (0x175, 24), (0x1AA, 16), (0x3E1, 24), (0x3E3, 16),
])
def test_bus2_mirrored_signals(address, length):
  parsers = [CANParser(f'kia_ev4_rx_bus{bus}', [(address, 0)], bus) for bus in (0, 2)]
  for tick, raw in enumerate((bytes(length), bytes([0xFF]) * length, bytes(range(length))), start=1):
    for bus, parser in zip((0, 2), parsers, strict=True):
      parser.update([(tick * 10_000_000, [(address, raw, bus)])])
    for name, value in parsers[0].vl[address].items():
      if name not in ('CRC16', 'RX_SEQUENCE'):
        assert parsers[1].vl[address][name] == value


@pytest.mark.parametrize('bus,address,length,sequence', [
  (0, 0x180, 8, 255), (0, 0x363, 16, None), (1, 0x363, 32, 255),
  (1, 0x230, 16, 255), (2, 0x10B, 16, 127), (2, 0x3B5, 32, 255),
])
def test_rx_header_layout(bus, address, length, sequence):
  parser = CANParser(f'kia_ev4_rx_bus{bus}', [(address, 0)], bus)
  data = bytes.fromhex('3412ff') + bytes(length - 3)
  parser.update([(1_000_000_000, [(address, data, bus)])])
  assert parser.vl[address]['CRC16'] == 0x1234
  assert parser.vl[address].get('RX_SEQUENCE') == sequence


@pytest.mark.parametrize('payload,expected', [
  ('a0087cf03f0a00fe', (1, 4, 0, 0, 62, 0)),
  ('a002b414430800fe', (1, 1, 0, 0, 90, 2)),
  ('a004b4f23f0800fe', (1, 2, 0, 0, 90, 1)),
  ('a032b4a0420810fe', (1, 1, 3, 0, 90, 0)),
  ('a042c8f43f0828fe', (1, 1, 4, 0, 100, 2)),
  ('a0866c40450a18fe', (1, 3, 0, 1, 54, 0)),
  ('2000fff13f0820fe', (0, 0, 0, 2, 255, 0)),
])
def test_bus1_logged_cruise_display(payload, expected):
  parser = CANParser('kia_ev4_rx_bus1', [(0x2F0, 0)], 1)
  parser.update([(1_000_000_000, [(0x2F0, bytes.fromhex(payload), 1)])])
  fields = ('MainMode_ACC', 'ACCMode', 'InfoDisplay', 'DriverAlert', 'VSetDis', 'HUD_LEAD_INFO')
  assert parser.vl[0x2F0] == dict(zip(fields, expected, strict=True))
  assert CANDefine('kia_ev4_rx_bus1').dv[0x2F0]['VSetDis'][255] == 'NO_SPEED_VALUE'


@pytest.mark.parametrize('bus', [0, 2])
def test_logged_modulo_15_sequence(bus):
  parser = CANParser(f'kia_ev4_rx_bus{bus}', [(0x37F, 0)], bus)
  for tick, (header, value) in enumerate([('8ed0', 13), ('58e0', 14), ('4800', 0), ('f110', 1)], start=1):
    payload = bytes.fromhex(header + '522049420100')
    parser.update([(tick * 100_000_000, [(0x37F, payload, bus)])])
    assert parser.vl[0x37F] == {'RX_SEQUENCE': value}


@pytest.mark.parametrize('address,length', [
  (0x415, 32), (0x416, 16), (0x417, 32), (0x418, 32),
  (0x41B, 16), (0x41C, 16), (0x430, 16),
])
def test_bus2_crc_only(address, length):
  parser = CANParser('kia_ev4_rx_bus2', [(address, 0)], 2)
  assert parser.dbc.addr_to_msg[address].size == length
  parser.update([(1_000_000_000, [(address, bytes.fromhex('3412') + bytes(length - 2), 2)])])
  assert parser.vl[address] == {'CRC16': 0x1234}


@pytest.mark.parametrize('lane_fow,form_of_way,lanes', [(0x42, 2, 4), (0x15, 5, 1), (0x93, 3, 9)])
def test_bus0_segment_lane_fow(lane_fow, form_of_way, lanes):
  parser = CANParser('kia_ev4_rx_bus0', [(0x099, 0)], 0)
  data = bytearray(24)
  data[10] = 1  # Main path 8 in the wrapped segment starting at byte 8.
  data[11:14] = bytes((0xA9, lane_fow, 0xFF))
  parser.update([(1_000_000_000, [(0x099, bytes(data), 0)])])
  values = parser.vl[0x099]
  assert values['SEGMENT_FOW'] == form_of_way
  assert values['SEGMENT_LANE_COUNT'] == lanes
