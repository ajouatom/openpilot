"""Independent 0x417 lever evidence and native-output driver priority."""
# ruff: noqa: F811 -- shared pytest fixtures.
import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.car import hyundai_kick as kick
from openpilot.selfdrive.car.tests.test_hyundai_kick import output, source_output, lever_frame, hold_record  # noqa: F401
from opendbc.car.hyundai.spas import SPAS, frame, kick_compatible
from opendbc.car.hyundai.stalks import ALT_STALK, CLASSIC_STALK, decode_stalk, stalk_address
from opendbc.car.hyundai.stalk_trial import crc
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiFlags, HyundaiSafetyFlags

pytestmark = pytest.mark.skip(reason='KickOutput is inert on joongyu01/carrot-wip-dev (CANFD_BLINKER_KICK = 0)')

# Stock RX bytes. Lamp continuation belongs to 0x413, not these switch bits.
NEUTRAL = bytes.fromhex('8210000700000000')
LEFT = bytes.fromhex('4f20000700040001')
RIGHT = bytes.fromhex('3050000700100004')
HELD_RIGHT = bytes.fromhex('2300000700100000')
RELEASE = bytes.fromhex('8a60000700000000')


@pytest.mark.parametrize('data,expected', [(NEUTRAL, (0, 0)), (LEFT, (1, 1)), (RIGHT, (2, 2)),
                                          (HELD_RIGHT, (2, 0)), (RELEASE, (0, 0))])
def test_recorded_switch_vectors(data, expected):
  assert decode_stalk(ALT_STALK, data) == expected
  assert decode_stalk(CLASSIC_STALK, data) is None


@pytest.mark.parametrize('bit', range(64))
def test_corrupted_switch_is_not_driver_evidence(bit):
  data = bytearray(LEFT)
  data[bit // 8] ^= 1 << (bit % 8)
  assert decode_stalk(ALT_STALK, data) is None


def test_unknown_layout_and_detent_without_direction_are_invalid():
  for data in (NEUTRAL[:-1], NEUTRAL + b'\x00', NEUTRAL * 3):
    assert decode_stalk(ALT_STALK, data) is None
  assert decode_stalk(0x413, NEUTRAL) is None
  data = bytearray(NEUTRAL)
  data[7] = 1
  data[0] = crc(data[1:]) ^ 0x55
  assert decode_stalk(ALT_STALK, data) is None


@pytest.mark.parametrize('length', [0, 7, 8, 16, 24, 32])
@pytest.mark.parametrize('bus', [0, 1, 4])
def test_alternative_admission_requires_exact_bus_and_length(length, bus):
  fp = {bus: {**SPAS, ALT_STALK: length}, 2: {CLASSIC_STALK: 8}}
  assert kick_compatible(fp, bus, True) == (bus % 4 == 0 and length == 8)
  assert not kick_compatible(fp, bus, False)
  assert stalk_address(fp, bus) == (ALT_STALK if length == 8 else None)


def test_classic_contract_has_priority_and_radar_id_does_not_match():
  assert stalk_address({0: {CLASSIC_STALK: 8, ALT_STALK: 8}}, 0) == CLASSIC_STALK
  assert stalk_address({0: {CLASSIC_STALK: 24, ALT_STALK: 32}}, 0) is None
  assert stalk_address({0: {ALT_STALK: 8}, 1: {CLASSIC_STALK: 24}}, 0) == ALT_STALK


@pytest.mark.parametrize('classic', [False, True])
def test_interface_serializes_the_selected_input_without_model_allowlist(classic):
  source = Path('opendbc_repo/opendbc/car/hyundai/interface.py')
  tree = ast.parse(source.read_text(encoding='utf8'))
  node = next(n for n in ast.walk(tree) if isinstance(n, ast.If) and ast.unparse(n.test) == 'kick')
  ret = car.CarParams.new_message(brand='hyundai', flags=int(HyundaiFlags.CAMERA_SCC))
  ret.init('safetyConfigs', 1)
  fp = {0: {**SPAS, ALT_STALK: 8, CLASSIC_STALK: 8 if classic else 24}}
  exec(compile(ast.Module(body=[node], type_ignores=[]), str(source), 'exec'),
       {'kick': True, 'ret': ret, 'fingerprint': fp, 'CAN': NS(ECAN=0), 'stalk_address': stalk_address,
        'ALT_STALK': ALT_STALK, 'HyundaiSafetyFlags': HyundaiSafetyFlags, 'HyundaiExtFlags': HyundaiExtFlags})
  with car.CarParams.from_bytes(ret.to_bytes()) as cp:
    assert bool(cp.extFlags & HyundaiExtFlags.CANFD_ALT_BLINKER_STALKS) == (not classic)
    assert cp.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK
    gate = kick.KickOutput(cp, NS())
    assert gate.stalk_address == (CLASSIC_STALK if classic else ALT_STALK)


def received(data, now, bus=0, address=ALT_STALK):
  return (int(now * 1e9), [(address, data, bus)])


def prepare(source_output):
  gate, values, record, feedback, cs = source_output
  gate.stalk_address = ALT_STALK
  gate.update(True, 10.)
  for i in range(12):
    now = round(10.+i*.02, 3)
    gate.owner.renewed = now
    packets = [(a, frame(a, i, None, 0).dat, 0) for a in SPAS]
    gate.observe_driver([(int(now*1e9), packets), received(NEUTRAL, now)], cs, now)
  assert gate.update(True, now), (gate.bus, gate.contract.stock, gate.driver_direction, gate.driver_stamp)
  hold_record(record, now)
  assert gate.request(cs, now, True, True) == 3
  return gate, record, cs


@pytest.mark.parametrize('data,side,lever', [(LEFT, 1, 1), (RIGHT, 2, 1), (HELD_RIGHT, 2, 2)])
def test_driver_press_stops_active_kick_and_counts_only_once(source_output, data, side, lever):
  gate, record, cs = prepare(source_output)
  gate.observe_driver([received(data, 10.23)], cs, 10.23)
  assert cs.turnSignalDriverValid and cs.turnSignalDriverDirection == side and cs.blinkerLever == lever
  assert (cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount) == (int(side == 1), int(side == 2))
  record['stamp'] = 10.23
  assert gate.request(cs, 10.23, True, gate.update(True, 10.23)) == 0
  gate.observe_driver([received(data, 10.25)], cs, 10.25)
  assert (cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount) == (int(side == 1), int(side == 2))
  next_cs = NS(canValid=True, blinkerLever=0)
  gate.observe_driver([], next_cs, 10.3)
  assert next_cs.turnSignalDriverValid and next_cs.blinkerLever == lever


@pytest.mark.parametrize('fault', ['crc', 'dlc', 'stale', 'future', 'loss', 'owner'])
def test_loss_of_independent_driver_evidence_stops_output(source_output, fault):
  gate, record, cs = prepare(source_output)
  data = bytes([NEUTRAL[0] ^ 1]) + NEUTRAL[1:] if fault == 'crc' else NEUTRAL[:-1] if fault == 'dlc' else NEUTRAL
  now = 10.61 if fault == 'loss' else 10.24
  stamp = 9. if fault == 'stale' else 11. if fault == 'future' else now
  if fault == 'owner':
    gate.owner.held = False
  gate.observe_driver([] if fault == 'loss' else [received(data, stamp)], cs, now)
  assert not cs.turnSignalDriverValid
  record['stamp'] = now
  assert gate.request(cs, now, True, gate.update(True, now)) == 0


def test_short_press_within_batch_and_lamp_tail_are_separate(source_output):
  gate, _, cs = prepare(source_output)
  gate.observe_driver([received(RIGHT, 10.23), received(RELEASE, 10.24)], cs, 10.24)
  assert cs.turnSignalDriverValid and cs.turnSignalDriverDirection == 0 and cs.blinkerLever == 0
  assert cs.rightBlinkerStalkCount == 1
  assert not gate.update(True, 10.24)  # Recent press wins even after release.
  gate.observe_driver([received(bytes.fromhex('3050000700100004'), 10.25, 1),
                       received(bytes.fromhex('3050000700100004'), 10.25, 128),
                       received(bytes.fromhex('a154004000000061'), 10.25, address=0x413),
                       lever_frame(1, 10.25)], cs, 10.25)
  assert cs.turnSignalDriverDirection == 0 and cs.rightBlinkerStalkCount == 1 and cs.leftBlinkerStalkCount == 0


def test_startup_and_recovery_cannot_invent_a_driver_press(source_output):
  gate, _, _, _, cs = source_output
  gate.stalk_address = ALT_STALK
  gate.update(True, 10.)
  gate.observe_driver([received(LEFT, 10.)], cs, 10.)
  assert not cs.turnSignalDriverValid
  gate.observe_driver([received(NEUTRAL, 10.1), received(LEFT, 10.2)], cs, 10.2)
  assert cs.turnSignalDriverValid and cs.leftBlinkerStalkCount == 1
  gate.owner.renewed = 10.7
  gate.observe_driver([received(LEFT, 10.7)], cs, 10.7)
  assert not cs.turnSignalDriverValid and cs.leftBlinkerStalkCount == 1


def test_existing_classic_observer_never_adopts_alternative_mid_request(source_output):
  gate, _, _, _, cs = source_output
  gate.update(True, 10.)
  gate.observe_driver([lever_frame(0), received(LEFT, 10.01)], cs, 10.01)
  assert cs.turnSignalDriverValid and cs.turnSignalDriverDirection == 0
  assert cs.leftBlinkerStalkCount == 0
