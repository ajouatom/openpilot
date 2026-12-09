"""Pure decoders: UDS 0x22 payloads (bytes after the 62 xx xx echo) -> obdData field values. Ioniq 5 PE (E-GMP, 192S);
every Hyundai/Kia EV uses this set as is (owner 12-09). Non-EV cars: Mode 01 PIDS below.

Index 0 is the first byte after the echo, i.e. letter `a` of the public Torque Ioniq 5 PID map. Offsets come from the
owner's own logger (project/obd ioniq5_logger.py decode(), README "MCU 22E001", docs/ioniq5_diag_map.md) and were
cross-checked against that map and the owner's 2026-09-24 decoded log (tests/test_decode.py).
A decoder returns {} when its payload is too short, so a truncated reply leaves the fields NaN instead of guessing.
"""
import math
import struct

NAN = math.nan
TIRES = 0x7A0, 0xC00B  # BDC/TPMS
CELL_DIDS = 0x0102, 0x0103, 0x0104, 0x010A, 0x010B, 0x010C  # 32 cells each, cells 1..192 in this order
DET_DIDS = 0x0135, 0x0136  # 16 modules each, modules 1..32 in this order (6 cells per module)
# Non-EV Hyundai/Kia (ICE, HEV, PHEV): SAE J1979 Mode 01 from the engine ECU. A PID is stored as the pseudo-DID
# 0xF400 | pid (the J1979-2 DID numbering for OBD PIDs) so latest/raw keep one (ecu, did) shape for both kinds of read.
ENGINE_ECU = 0x7E0
PID_BASE = 0xF400


def _s8(x):
  return x - 256 if x > 127 else x


def _u16(b, o):
  return (b[o] << 8) | b[o + 1]


def _s16(b, o):
  return struct.unpack_from('>h', b, o)[0]


def _u32(b, o):
  return struct.unpack_from('>I', b, o)[0]


def bms_0101(b):
  """7E4 220101: SOC, pack V/A, temperatures, cell extremes, cumulative counters, motor rpm."""
  if len(b) < 59:
    return {}
  volts, amps = _u16(b, 12) / 10, _s16(b, 10) / 10
  return {
    'socBms': b[4] / 2,
    'requestedChargeCurrent': _u16(b, 7) / 10,
    'packCurrent': amps,  # + discharge
    'packVoltage': volts,
    'packPower': volts * amps / 1000,
    'battTempMax': _s8(b[14]), 'battTempMin': _s8(b[15]),
    'moduleTemps': [_s8(x) for x in b[16:21]],  # B01..B05; B06..B16 are in 220105
    'cellVoltageMax': b[23] / 50, 'cellVoltageMaxNo': b[24],
    'cellVoltageMin': b[25] / 50, 'cellVoltageMinNo': b[26],
    'auxBatteryVoltage': b[29] / 10,
    'cumChargeAh': _u32(b, 30) / 10, 'cumDischargeAh': _u32(b, 34) / 10,
    'cumEnergyCharged': _u32(b, 38) / 10, 'cumEnergyDischarged': _u32(b, 42) / 10,
    'operatingHours': _u32(b, 46) / 3600,
    'inverterCapVoltage': _u16(b, 51),
    'motorRpmRear': _s16(b, 53), 'motorRpmFront': _s16(b, 55),  # RWD car: front is always 0
    'isolationKohm': _u16(b, 57),
  }


def bms_0105(b):
  """7E4 220105: SOH, display SOC, power limits, remaining energy, heater and module B06..B16 temperatures."""
  if len(b) < 43:
    return {}
  return {
    'availChargePower': _u16(b, 16) / 100, 'availDischargePower': _u16(b, 18) / 100,
    'battHeaterTemp': _s8(b[23]),
    'soh': _u16(b, 25) / 10,
    'remainingEnergy': _u16(b, 28) * 2 / 1000,  # Wh*2 -> kWh
    'socDisplay': b[31] / 2,
    'moduleTempsHigh': [_s8(x) for x in b[9:16]] + [_s8(x) for x in b[39:43]],  # B06..B12, B13..B16
    # Torque map ab / ae: "Maximum / Minimum Deterioration Cell No". 09-24: ab = 84 sits in module 14 (cells 79..84),
    # one of the two lowest modules (96.8 %), so ab pairs with the lowest % (deteriorationMin). ae read 0 (unknown).
    'deteriorationMinCellNo': b[27], 'deteriorationMaxCellNo': b[30],
  }


def mcu_e001(b):
  """7E3 22E001, little-endian (owner's own decode of 09-17/18 drives, not in the Torque map)."""
  if len(b) < 26:
    return {}
  return {
    'dcLinkVoltage': struct.unpack_from('<H', b, 6)[0] * 0.02,
    'motorTorque': struct.unpack_from('<h', b, 18)[0] * 0.1,
    # Bytes 24-25 / 100: README (10-26) lists it as motor temperature; the 09-23 logger still marked it unconfirmed.
    'mcuTemp': struct.unpack_from('<H', b, 24)[0] / 100,
  }


def hvac_0100(b):
  """7B3 220100 (FATC): Torque map letters F/G. The owner was still checking the outdoor slot against Car Scanner."""
  if len(b) < 7:
    return {}
  return {'indoorTemp': b[5] / 2 - 40, 'outdoorTemp': b[6] / 2 - 40}


def tires(b):
  """7A0 22C00B: per wheel FL, FR, RL, RR a 5-byte block; pressure psi*5 at 4+5i, temperature degC+50 at 5+5i."""
  if len(b) < 21:
    return []
  return [(b[4 + 5 * i] / 5, b[5 + 5 * i] - 50) for i in range(4)]


def deterioration(b):
  """7E4 220135/220136: 32 u16 at bytes 4..67, 0.1 %. The odd slots (1, 3, .. 31) hold the 16 module values, the even
  slots read 100.0 (owner's logger det_mXX, "짝수 위치가 실제값"). 100.0 = new, lower = more worn."""
  return [_u16(b, 6 + 4 * i) / 10 for i in range(16)] if len(b) >= 68 else []


def cells(b):
  """7E4 220102..22010C: 32 cell voltages at bytes 4..35, V*50."""
  return [x / 50 for x in b[4:36]] if len(b) >= 36 else []


# PID -> (obdData field, bytes needed, SAE J1979 formula). Same public formulas as diag.MODE01 (web display).
PIDS = {
  0x0C: ('engineRpm', 2, lambda b: _u16(b, 0) / 4),
  0x05: ('coolantTemp', 1, lambda b: b[0] - 40),
  0x04: ('engineLoad', 1, lambda b: b[0] * 100 / 255),
  0x0F: ('intakeAirTemp', 1, lambda b: b[0] - 40),
  0x2F: ('fuelLevel', 1, lambda b: b[0] * 100 / 255),
  0x42: ('controlModuleVoltage', 2, lambda b: _u16(b, 0) / 1000),
  0x46: ('ambientAirTemp', 1, lambda b: b[0] - 40),
}


DECODERS = {(0x7E4, 0x0101): bms_0101, (0x7E4, 0x0105): bms_0105, (0x7E3, 0xE001): mcu_e001, (0x7B3, 0x0100): hvac_0100}


def decode_all(latest):
  """{(ecu, did): payload} -> obdData values. Absent keys mean unknown (NaN / empty list / 0 for the cell numbers)."""
  out = {}
  for key, fn in DECODERS.items():
    if key in latest:
      out.update(fn(latest[key]))
  low, high = out.pop('moduleTemps', None), out.pop('moduleTempsHigh', None)
  if low or high:
    out['moduleTemps'] = (low or [NAN] * 5) + (high or [NAN] * 11)
  blocks = [cells(latest.get((0x7E4, did), b'')) for did in CELL_DIDS]
  if any(blocks):
    out['cellVoltages'] = [v for blk in blocks for v in (blk or [NAN] * 32)]
  det = [deterioration(latest.get((0x7E4, did), b'')) for did in DET_DIDS]
  if any(det):
    mods = out['moduleDeterioration'] = [v for blk in det for v in (blk or [NAN] * 16)]
    known = [v for v in mods if not math.isnan(v)]
    out['deteriorationMin'], out['deteriorationMax'] = min(known), max(known)
  if TIRES in latest:
    out['tires'] = tires(latest[TIRES])
  for pid, (name, need, fn) in PIDS.items():
    data = latest.get((ENGINE_ECU, PID_BASE | pid), b'')
    if len(data) >= need:
      out[name] = fn(data)
  return out
