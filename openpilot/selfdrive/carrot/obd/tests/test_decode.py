# Decoders against real ELM327 replies from this car (Ioniq 5 PE). Expected values are the owner's own decoded log
# (project/obd/logs/ioniq5_log_20260924_170610.csv, first row, t=20.026 s; parked, charged) and the 12-08 comma read.
import math

import pytest

from openpilot.selfdrive.carrot.obd.decode import CELL_DIDS, TIRES, bms_0101, decode_all, tires
from openpilot.selfdrive.carrot.obd.elm327 import payload

# 2026-12-08, comma four -> infocar180, 7A0 22C00B
C00B_1208 = '024 0:62C00BFFFFFF 1:F8CA41010000C9 2:41010000C94201 3:0000C842010000 4:39A3B5A3B5A4B6 5:A4B6AAAAAAAAAA'

# 2026-09-24 17:06:30, same car, raw replies of one cycle (ioniq5_log_20260924_170610.jsonl record 0)
R0924 = {
  (0x7E4, '220101'): '03E 0:620101EFFBE7 1:EFB70000000000 2:000E1E901D1D1D 3:1D1D1D1D0049CB 4:B2CB0D00008600 '
                     '5:007ECA00007DA5 6:00005FB400005C 7:FA00518D450003 8:0C000000000BB8',
  (0x7E4, '220105'): '02E 0:6201051FFB74 1:0F141E0D021B1D 2:1C1D1D1D1D1D46 3:9C6C3400005021 4:0003D254922500 '
                     '5:BC000000000000 6:001D1D1D1DAAAA',
  (0x7E3, '22E001'): '0CB 0:62E001FFFFFF 1:FF06906B986534 2:00000000D63400 3:00000000001C00 4:700C470F0000FB '
                     '5:FFFAFFFEFFCDAB 6:0D0905A605080B 7:4704C2CD020065 8:F306009AFB680E 9:C1CDEB03CD01C1 '
                     'A:CDE8035E000000 B:00000000000000 C:00000000000000 D:00000000000000 E:00000000000000 '
                     'F:00000000000000 0:00000000000000 1:00000000000000 2:00000000000000 3:00000000000066 '
                     '4:0000000000003E 5:00000000000000 6:00000000000000 7:00000000000000 8:00000000000000 '
                     '9:00000000000000 A:00000000000000 B:00000000000000 C:00000000000000 D:00AAAAAAAAAAAA',
  (0x7A0, '22C00B'): '024 0:62C00BFFFFFF 1:F8AE52010000AD 2:52010000C14F01 3:0000BF4F010000 4:FF9EB09EB09EB0 5:9EB0AAAAAAAAAA',
  (0x7B3, '220100'): '027 0:6201007F9407 1:C8FF7C92570010 2:5A0010FFFFF0FF 3:0FFFFFFFFFFFFF 4:FF20545D6100FF 5:FF01FFFFFFAAAA',
  (0x7E4, '220135'): '047 0:620135FFFFFF 1:FF03E803E803E8 2:03DC03E803E203 3:E803D603E803DE 4:03E803D603E803 5:DE03E803E203E8 '
                     '6:03E603E803D403 7:E803E403E803D6 8:03E803E403E803 9:C803E803E403E8 A:03DEAAAAAAAAAA',
  (0x7E4, '220136'): '047 0:620136FFFFFF 1:FF03E803E403E8 2:03DA03E803E403 3:E803DC03E803DA 4:03E803D803E803 5:E203E803DE03E6 '
                     '6:03DE03E803D403 7:E803E003E803C8 8:03E803E603E803 9:D603E803E403E8 A:03E2AAAAAAAAAA',
}
for _did in CELL_DIDS:  # all 192 cells read 0xCB = 4.06 V in that record
  R0924[0x7E4, '22%04X' % _did] = ('027 0:62%04XFFFFFF 1:FFCBCBCBCBCBCB 2:CBCBCBCBCBCBCB 3:CBCBCBCBCBCBCB '
                                   '4:CBCBCBCBCBCBCB 5:CBCBCBCBCBAAAA' % _did)

# Same record, decoded by the owner's logger (Torque map formulas + own MCU decode)
CSV_0924 = {
  'socBms': 91.5, 'socDisplay': 94.0, 'soh': 97.8, 'packVoltage': 782.4, 'packCurrent': 1.4, 'packPower': 1.0954,
  'battTempMax': 29, 'battTempMin': 29, 'battHeaterTemp': 33, 'availChargePower': 180.76, 'availDischargePower': 277.0,
  'cellVoltageMax': 4.06, 'cellVoltageMaxNo': 178, 'cellVoltageMin': 4.06, 'cellVoltageMinNo': 13,
  'cumEnergyCharged': 2450.0, 'cumEnergyDischarged': 2380.2, 'cumChargeAh': 3245.8, 'cumDischargeAh': 3216.5,
  'operatingHours': 1484.6058, 'isolationKohm': 3000, 'auxBatteryVoltage': 13.4, 'motorRpmRear': 0, 'motorRpmFront': 0,
  'inverterCapVoltage': 780, 'remainingEnergy': 74.826, 'indoorTemp': 22.0, 'outdoorTemp': 33.0,
  'requestedChargeCurrent': 0.0, 'dcLinkVoltage': 780.38, 'motorTorque': 0.0, 'mcuTemp': 31.84,
  'deteriorationMin': 96.8, 'deteriorationMax': 100.0,  # det_min; det_m01 is the only 100.0
  'deteriorationMinCellNo': 84, 'deteriorationMaxCellNo': 0,  # "000_Maximum / Minimum Deterioration Cell No"
}
DET_M_0924 = [100.0, 98.8, 99.4, 98.2, 99.0, 98.2, 99.0, 99.4, 99.8, 98.0, 99.6, 98.2, 99.6, 96.8, 99.6, 99.0,  # det_m01..16
              99.6, 98.6, 99.6, 98.8, 98.6, 98.4, 99.4, 99.0, 99.0, 98.0, 99.2, 96.8, 99.8, 98.2, 99.6, 99.4]  # det_m17..32


def latest(replies):
  return {(ecu, int(req[2:], 16)): payload(text, req) for (ecu, req), text in replies.items()}


def test_tires_from_the_1208_comma_read():
  b = payload(C00B_1208, '22C00B')
  assert len(b) == 0x24 - 3  # length header trims the AA padding
  assert tires(b) == [(40.4, 15), (40.2, 15), (40.2, 16), (40.0, 16)]  # FL FR RL RR


def test_full_cycle_matches_owner_decoded_log():
  out = decode_all(latest(R0924))
  for name, want in CSV_0924.items():
    assert out[name] == pytest.approx(want, abs=1e-3), name
  assert out['tires'] == [(34.8, 32), (34.6, 32), (38.6, 29), (38.2, 29)]
  assert out['moduleTemps'] == [29] * 6 + [28] + [29] * 9  # B01..B16, B07 = 28
  assert len(out['cellVoltages']) == 192 and set(out['cellVoltages']) == {4.06}
  assert out['moduleDeterioration'] == pytest.approx(DET_M_0924)  # det_n = 32
  # 6 cells per module: the "max deterioration" cell 84 is in module 14, one of the two lowest
  assert out['moduleDeterioration'][(84 - 1) // 6] == min(DET_M_0924)


def test_unknown_stays_absent_or_nan():
  assert decode_all({}) == {}
  # Truncated reply: decoder refuses instead of reading past the end
  assert bms_0101(payload(R0924[0x7E4, '220101'], '220101')[:40]) == {}
  only_0105 = decode_all({k: v for k, v in latest(R0924).items() if k == (0x7E4, 0x0105)})
  assert 'socBms' not in only_0105 and only_0105['soh'] == pytest.approx(97.8)
  assert all(math.isnan(t) for t in only_0105['moduleTemps'][:5]) and only_0105['moduleTemps'][5:] == [29, 28] + [29] * 9
  one_block = decode_all({(0x7E4, 0x0103): payload(R0924[0x7E4, '220103'], '220103')})
  assert all(math.isnan(v) for v in one_block['cellVoltages'][:32]) and one_block['cellVoltages'][32:64] == [4.06] * 32
  assert TIRES not in one_block and 'tires' not in one_block
  half = decode_all({(0x7E4, 0x0136): payload(R0924[0x7E4, '220136'], '220136')})
  assert all(math.isnan(v) for v in half['moduleDeterioration'][:16]) and half['moduleDeterioration'][16:] == pytest.approx(DET_M_0924[16:])
  assert (half['deteriorationMin'], half['deteriorationMax']) == pytest.approx((96.8, 99.8))
  assert 'moduleDeterioration' not in decode_all({(0x7E4, 0x0135): payload(R0924[0x7E4, '220135'], '220135')[:60]})  # truncated


@pytest.mark.parametrize('text', ['NO DATA', 'CAN ERROR', '?', '', '7F2231', 'STOPPED'])
def test_error_replies_give_no_payload(text):
  assert payload(text, '22C00B') == b''


def test_single_frame_reply():
  assert payload('6201007F9407', '220100') == bytes([0x7F, 0x94, 0x07])
