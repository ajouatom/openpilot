"""Hyundai CAN-FD SPAS stock-contract validation for Panda/Kick output.

No vehicle-name allowlist: exact ECAN contracts and advancing stock counters are
required. All timing is monotonic. This module has no sockets, Params or threads.
"""
from dataclasses import dataclass
import math

from opendbc.car import CanData
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.stalks import stalk_address

SPAS = {0x165: 24, 0x16A: 32}
# joongyu01: UDS frames kept for AprkDiag (aprk_diag.py) and the panda 0x7B1 rule tests
APRK, RESPONSE = 0x7B1, 0x7B9
EXTENDED = bytes.fromhex('0210030000000000')
PATCH_DISABLE = bytes.fromhex('0328830100000000')
DISABLE = bytes.fromhex('0328030100000000')  # request positive acknowledgement
ENABLE = bytes.fromhex('0328000100000000')
DEFAULT = bytes.fromhex('0210010000000000')
PRESENT = bytes.fromhex('023e800000000000')


def checksum(address, data):
  crc = 0
  for b in bytes(data[2:]) + address.to_bytes(2, 'little'):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ b]) & 0xffff
  return crc ^ {24: 0x819d, 32: 0x9f5b}[len(data)]


def compatible(fingerprint, bus):
  return all(fingerprint.get(bus, {}).get(a) == size for a, size in SPAS.items())


def kick_compatible(fingerprint, bus, camera_scc):
  # Panda's Kick output uses ECAN0/ACAN1 on the camera-SCC harness.
  # An independent, recognized lever input is required for driver priority.
  return bool(camera_scc and bus % 4 == 0 and compatible(fingerprint, bus) and
              stalk_address(fingerprint, bus) is not None)


def frame(address, counter, direction, bus):
  data = bytearray(SPAS[address])
  data[2] = counter
  if address == 0x16A:
    data[16] = {None: 0, 'left': 0x60, 'right': 0x80, 'hazards': 0x20}[direction]  # BLINKER_CONTROL << 5
  data[:2] = checksum(address, data).to_bytes(2, 'little')
  return CanData(address, bytes(data), bus)


@dataclass
class Stock:
  stamp: float = -math.inf
  counter: int = -1
  consecutive: int = 0


class StockMonitor:
  """Receive-only CRC/counter admission; never sends ECU or indicator commands."""
  def __init__(self, bus):
    self.bus = bus
    self.stock = {a: Stock() for a in SPAS}
    self.stock_direction = None

  def observe(self, address, bus, data, now):
    if bus != self.bus or address not in SPAS:
      return
    st = self.stock[address]
    if len(data) != SPAS[address] or int.from_bytes(data[:2], 'little') != checksum(address, data):
      if address == 0x16A:
        self.stock_direction = None
      st.consecutive = 0
      return
    st.consecutive = min(20, st.consecutive+1) if 0 <= now-st.stamp < .1 and data[2] == (st.counter+1) % 256 else 1
    st.stamp, st.counter = now, data[2]
    if address == 0x16A:
      self.stock_direction = data[16] >> 5

  def stock_ready(self, now):
    return all(s.consecutive >= 10 and 0 <= now-s.stamp < .1 for s in self.stock.values())
