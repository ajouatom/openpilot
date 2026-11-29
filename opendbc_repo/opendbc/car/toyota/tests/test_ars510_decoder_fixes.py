"""Issue552 protocol regressions; recorded vectors from ds-sebastian/ars510-radar (MIT)."""
import pytest

from opendbc.car.toyota.ars510.interface import Ars510NativeRadarInterface, FUSED_CONFIG
from opendbc.car.toyota.ars510.support import parse_0x192, parse_acc_target, parse_acc_target_position
from opendbc.car.toyota.tests.test_ars510_carrot import speed_frame


def test_toyota_ego_reference_is_corrected_without_rescaling_direct_ego():
  decoder = Ars510NativeRadarInterface(FUSED_CONFIG)
  address, data, bus = speed_frame()
  decoder.update_frame(1.0, bus, address, data)
  assert decoder._fresh_ego_speed(1.0) == pytest.approx(15 / 0.9865)
  assert decoder.config.vground_scale == 1.0
  decoder.set_ego_speed(20.0, 1.1)
  assert decoder._fresh_ego_speed(1.1) == 20.0


def test_recorded_target_id_preserves_sixth_bit():
  target = parse_acc_target(bytes.fromhex("116569820B347D20"), bytes.fromhex("AD026580F2E8C550"))
  assert target.target_id == 32


def test_recorded_wrapped_lateral_position_is_consistent_for_both_decoders():
  position = bytes.fromhex("AD026580F2E8C550")
  distance, lateral = parse_acc_target_position(position)
  assert distance == pytest.approx(30.675)
  assert lateral == pytest.approx(21.26)
  target = parse_acc_target(bytes.fromhex("EA056C81CBDFAA1B"), position)
  assert target.y_rel == pytest.approx(lateral)


@pytest.mark.parametrize('data', ['FFFFFFFF', '20000000', '00002000', '00FF00FF', '0000'])
def test_corrupt_summary_does_not_supply_a_range_sample(data):
  assert parse_0x192(bytes.fromhex(data)) is None


def test_valid_summary_keeps_original_range_and_side():
  target = parse_0x192(bytes.fromhex('01E00800'))
  assert target.d_rel == 20.0
  assert target.y_rel == 0.0
