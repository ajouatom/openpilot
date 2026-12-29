from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.hyundai.carstate import CANFD_NAVI_TBT_DBC, CANFD_NAVI_TBT_MSG, CarState
from opendbc.car.hyundai.tests.test_speed_camera import _make_real_canfd_navi
from opendbc.car.hyundai.values import CAR


@pytest.mark.parametrize('model', [CAR.HYUNDAI_IONIQ_5, CAR.KIA_EV6, CAR.KIA_EV9])
@pytest.mark.parametrize('fault', [None, 'checksum', 'length', 'bus', 'reserved', 'expired', 'missing'])
def test_common_tbt_requires_protocol_and_freshness(monkeypatch, model, fault):
  state, parsers = _make_real_canfd_navi(monkeypatch, model)
  receiver = parsers[Bus.navi]
  shared = parsers[Bus.pt].dbc.addr_to_msg[0x2A3]
  assert (shared.name, shared.size) == ('CAM_0x2a3', 32)
  frame = CANPacker(CANFD_NAVI_TBT_DBC).make_can_msg(CANFD_NAVI_TBT_MSG, receiver.bus,
    {'TBT_DISPLAY_TYPE': 0x46, 'TBT_DISTANCE_TURN_POINT': 100})
  address, data, bus = frame
  if fault == 'checksum':
    data = bytes([data[0] ^ 1]) + data[1:]
  elif fault == 'length':
    address, data, bus = CANPacker('hyundai_canfd_generated').make_can_msg('CAM_0x2a3', bus, {})
  elif fault == 'bus':
    bus = (bus + 1) % 3
  elif fault == 'reserved':
    from binascii import crc_hqx
    raw = bytearray(data)
    raw[3] = 1
    raw[:2] = (crc_hqx(raw[2:] + b'\xa3\x02', 0) ^ 0x819D).to_bytes(2, 'little')
    data = bytes(raw)
  receiver.update([(1_000_000_000, [] if fault == 'missing' else [(address, data, bus)])])
  if fault == 'expired':
    receiver.update([(4_000_000_000, [])])
  ret = SimpleNamespace(vehicleNaviTurnInfo=-1, vehicleNaviAvailable=False, vEgo=0.)
  state._update_vehicle_navi_tbt(parsers[Bus.pt], ret, 5)
  assert ret.vehicleNaviTurnInfo == (1 if fault is None else -1)
  assert ret.vehicleNaviAvailable == (fault is None)
  assert receiver.can_valid  # Optional navigation never faults vehicle control.


@pytest.mark.parametrize('model', [CAR.HYUNDAI_IONIQ_5, CAR.KIA_EV6, CAR.KIA_EV9])
def test_common_tbt_factory_without_carstate(monkeypatch, model):
  state, parsers = _make_real_canfd_navi(monkeypatch, model)
  standalone = CarState.get_can_parsers_canfd(None, state.CP)
  assert standalone[Bus.navi].bus == parsers[Bus.navi].bus
  assert standalone[Bus.navi].dbc_name == CANFD_NAVI_TBT_DBC
  assert standalone[Bus.pt].dbc.addr_to_msg[0x2A3].size == 32


def test_decode_once_per_receipt_but_keep_link_distance_and_expiry_live(monkeypatch):
  from unittest.mock import Mock
  state, parsers = _make_real_canfd_navi(monkeypatch, CAR.HYUNDAI_IONIQ_5)
  receiver = parsers[Bus.navi]
  decode = Mock(wraps=state._decode_vehicle_navi_tbt)
  monkeypatch.setattr(state, "_decode_vehicle_navi_tbt", decode)
  frame = CANPacker(CANFD_NAVI_TBT_DBC).make_can_msg(CANFD_NAVI_TBT_MSG, receiver.bus,
    {"TBT_DISPLAY_TYPE": 0x47, "TBT_DISTANCE_TURN_POINT": 100})

  def tick(ns, distance, link, frames):
    receiver.update([(ns, frames)])
    state.totalDistance = distance
    ret = SimpleNamespace(vehicleNaviTurnInfo=-1, vEgo=0.)
    state._update_vehicle_navi_tbt(parsers[Bus.pt], ret, link)
    return ret

  assert tick(1_000_000_000, 0., 5, [frame]).vehicleNaviTurnInfo == 1
  assert tick(1_010_000_000, 2., 5, []).vehicleNaviTurnDistance == 98.
  assert decode.call_count == 1
  assert tick(1_020_000_000, 3., 1, []).vehicleNaviTurnInfo == 3
  assert decode.call_count == 2
  assert tick(3_000_000_001, 5., 1, []).vehicleNaviTurnInfo == -1
  assert tick(3_100_000_000, 6., 1, [frame]).vehicleNaviTurnDistance == 100.
  assert decode.call_count == 3
