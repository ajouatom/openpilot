"""Retired SPAS and parked-stalk paths must stay closed, even with cached flags."""
import sys
import pytest
from opendbc.car.structs import CarParams
from opendbc.car.hyundai.spas import SPAS, frame
from opendbc.safety.tests.libsafety import libsafety_py

pytestmark = pytest.mark.skipif(sys.platform != 'linux', reason='native CAN packet ABI requires Linux')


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
  commands = [(0x7B1, bytes.fromhex(s)) for s in ('0210030000000000', '0328030100000000', '0328830100000000')]
  commands += [(a, frame(a, 12, 'left', bus).dat) for a in SPAS]
  commands += [(0x3C1, bytes(8))]
  for addr, data in commands:
    assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data))
