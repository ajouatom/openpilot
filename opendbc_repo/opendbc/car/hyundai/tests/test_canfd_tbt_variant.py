from binascii import crc_hqx

from opendbc.can import CANPacker, CANParser
from opendbc.can.dbc import DBC


def test_existing_32_byte_camera_message_remains_compatible():
  dbc = DBC('hyundai_canfd_generated')
  msg = dbc.addr_to_msg[0x2A3]
  assert (msg.name, msg.size) == ('CAM_0x2a3', 32)
  assert 'COUNTER' in msg.sigs
  packer = CANPacker('hyundai_canfd_generated')
  frame = packer.make_can_msg('CAM_0x2a3', 0, {'COUNTER': 42})
  parser = CANParser('hyundai_canfd_generated', [('CAM_0x2a3', 0)], 0)
  parser.update([(1_000_000_000, [frame])])
  assert parser.vl['CAM_0x2a3']['COUNTER'] == 42


def test_24_byte_tbt_variant_decodes_without_replacing_common_message():
  dbc = DBC('hyundai_canfd_navi_tbt_24')
  assert dbc.addr_to_msg[0x2A3].size == 24
  # Independent byte construction checks field placement, not a pack/unpack round trip.
  data = bytearray(24)
  data[2] = 7
  data[8] = 2
  data[11] = 3
  data[12:14] = (350).to_bytes(2, 'little')
  data[20:22] = (900).to_bytes(2, 'little')
  crc = crc_hqx(data[2:] + b'\xa3\x02', 0) ^ 0x819D
  data[:2] = crc.to_bytes(2, 'little')
  parser = CANParser('hyundai_canfd_generated', [('CANFD_NAVI_TBT_2A3', 0)], 2,
                     dbc_overlay='hyundai_canfd_navi_tbt_24')
  parser.update([(1_000_000_000, [(0x2A3, bytes(data), 2)])])
  values = parser.vl[0x2A3]
  assert values['ALIVE_COUNTER'] == 7
  assert values['TBT_DISPLAY_TYPE'] == 2
  assert values['TBT_DIRECTION'] == 3
  assert values['TBT_DISTANCE_TURN_POINT'] == 350
  assert values['TBT_NEXT_DISTANCE'] == 900

  data[12] ^= 1
  assert not parser.update([(1_200_000_000, [(0x2A3, bytes(data), 2)])])
  assert values['TBT_DISTANCE_TURN_POINT'] == 350
