import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.tests.test_speed_camera import _car_state
from opendbc.car.hyundai.values import CAR, HyundaiFlags


@pytest.fixture(params=[CAR.HYUNDAI_IONIQ_5_PE, CAR.HYUNDAI_IONIQ_5_N, CAR.GENESIS_GV80, CAR.KIA_EV4, CAR.KIA_PV5])
def receiver(request):
  cp = structs.CarParams(carFingerprint=request.param, flags=int(HyundaiFlags.CANFD))
  cp.safetyConfigs = [structs.CarParams.SafetyConfig()]
  parser = CarState.get_can_parsers_canfd(None, cp)[Bus.pt]
  state = _car_state()
  name = 'CANFD_NAVI_STUB_09A' if request.param in (CAR.KIA_EV4, CAR.KIA_PV5) else 'NEW_MSG_4BF'
  state.navi_stub_msg = name
  state.navi_stub_09a = parser.vl[name]
  state.vehicleNaviCurvePathIndex = 8
  packer = CANPacker('hyundai_canfd_generated')

  def frame(offset=200, path=8, branch=0x49, angle=16.875):
    return packer.make_can_msg(name, parser.bus, {
      'STUB_OFFSET': offset, 'STUB_PATH_INDEX': path, 'STUB_BRANCH_TYPE': branch, 'STUB_TURN_ANGLE': angle,
    })

  return state, parser, frame


def consume(state, parser, packets, now=1_000_000_000):
  parser.update(packets)
  parser._last_update_nanos = now
  state._consume_vehicle_navi_ramp_and_stub(parser)


def test_burst_keeps_both_exits_before_empty_padding(receiver):
  state, parser, frame = receiver
  consume(state, parser, [(1_000_000_000, [frame(200), frame(800, angle=-16.875), frame(8191, 63, 255)])])
  assert [(j['start'], j['side']) for j in state.vehicleNaviJunctions] == [(200, 2), (800, 1)]
  assert len(state.vehicleNaviExitPoints) == 2
  # Re-reading and an empty parser update must not reapply cached frames at a new vehicle position.
  state.totalDistance = 50
  state._consume_vehicle_navi_ramp_and_stub(parser)
  consume(state, parser, [(1_010_000_000, [])], 1_010_000_000)
  assert [j['start'] for j in state.vehicleNaviJunctions] == [200, 800]


def test_burst_filters_each_receipt_at_route_reset(receiver):
  state, parser, frame = receiver
  state.vehicleNaviRouteResetTimestamp = 900_000_000
  consume(state, parser, [(800_000_000, [frame(200)]), (1_000_000_000, [frame(800)])])
  assert [j['start'] for j in state.vehicleNaviJunctions] == [800]


def test_burst_rejects_wrong_path_and_mpp_turns(receiver):
  state, parser, frame = receiver
  consume(state, parser, [(1_000_000_000, [frame(200), frame(800, 9), frame(900, branch=0xA9, angle=101.25)])])
  assert [j['start'] for j in state.vehicleNaviJunctions] == [200]


def test_burst_does_not_use_expired_or_future_receipts(receiver):
  state, parser, frame = receiver
  consume(state, parser, [(1_000_000_000, [frame(200)]), (4_000_000_000, [frame(800)])], 3_500_000_000)
  assert state.vehicleNaviJunctions == []


def test_wrong_size_cannot_enter_stub_batch(receiver):
  state, parser, frame = receiver
  address, data, bus = frame(200)
  consume(state, parser, [(1_000_000_000, [(address, data + b'\0', bus), frame(800)])])
  assert len(parser.vl_all[state.navi_stub_msg]['STUB_OFFSET']) == 1
  assert [j['start'] for j in state.vehicleNaviJunctions] == [800]


def test_wrong_size_after_valid_receipt_cannot_hide_it(receiver):
  state, parser, frame = receiver
  address, data, bus = frame(800)
  consume(state, parser, [(1_000_000_000, [frame(200), (address, data[:4], bus)])])
  assert [j['start'] for j in state.vehicleNaviJunctions] == [200]


def test_old_receipt_in_same_update_does_not_gain_latest_timestamp(receiver):
  state, parser, frame = receiver
  consume(state, parser, [(1_000_000_000, [frame(200)]), (4_000_000_000, [frame(800)])], 4_000_000_000)
  assert [j['start'] for j in state.vehicleNaviJunctions] == [800]


def test_timestamp_ring_overflow_does_not_misalign_values(receiver):
  state, parser, frame = receiver
  consume(state, parser, [(1_000_000_000, [frame(200)] * 501)])
  assert state.vehicleNaviJunctions == []


def test_wrong_bus_is_not_consumed(receiver):
  state, parser, frame = receiver
  address, data, bus = frame(200)
  consume(state, parser, [(1_000_000_000, [(address, data, bus + 1)])])
  assert state.vehicleNaviJunctions == []


@pytest.mark.parametrize('path', [0, 63])
def test_unset_route_cannot_admit_invalid_path(path):
  assert CarState._decode_vehicle_navi_stub({
    'STUB_OFFSET': 200, 'STUB_PATH_INDEX': path, 'STUB_BRANCH_TYPE': 0x49, 'STUB_TURN_ANGLE': 16.875,
  }) is None


def test_recorded_mpp_and_padding_never_become_exit_instructions():
  # Ioniq 5 PE, guidance OFF: 0xA9 includes a +101.25 degree candidate.
  for hex_data in ('0b0019a9a60011e0', 'f80019a9a44811e0', 'ffffffffffffffff'):
    raw = int.from_bytes(bytes.fromhex(hex_data), 'little')
    angle = int.from_bytes(bytes.fromhex(hex_data)[5:6], 'little', signed=True) * 1.40625
    assert CarState._decode_vehicle_navi_stub({
      'STUB_OFFSET': raw & 8191, 'STUB_PATH_INDEX': (raw >> 13) & 63,
      'STUB_BRANCH_TYPE': (raw >> 24) & 255, 'STUB_TURN_ANGLE': angle,
    }) is None
