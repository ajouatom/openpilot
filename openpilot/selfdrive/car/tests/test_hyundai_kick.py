from openpilot.common.runtime_diagnostics import PhaseTiming
import sys
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car import hyundai_kick as kick
from opendbc.car.hyundai.spas import SPAS
from opendbc.car.hyundai.stalk_trial import crc
from tools.jetlink.blink_owner import Owner, GRACE, external_output_allowed  # noqa: TID251

# joongyu01/carrot-wip-dev: carrot-wip's KickOutput lease is inert here (HyundaiSafetyFlags.CANFD_BLINKER_KICK = 0, see
# values.py); our Kick runs on every CAN-FD / CGW1 car without it, tested in test_aprk_blinkers.py.
pytestmark = pytest.mark.skip(reason='KickOutput is inert on joongyu01/carrot-wip-dev (CANFD_BLINKER_KICK = 0)')


@pytest.fixture
def output(monkeypatch):
  values = {'CanfdBlinkerKick': True, 'IsOnroad': True}
  params = NS(get_bool=lambda key: values.get(key, False))
  cp = NS(brand='hyundai', flags=0, passive=False, safetyConfigs=[NS(safetyParam=32768)])
  owner = NS(held=False, renewed=10., acquire=lambda ready: setattr(owner, 'held', ready))
  monkeypatch.setattr(kick, 'Owner', lambda name, *, nonblocking_acquire: owner)
  return kick.KickOutput(cp, params), values


@pytest.mark.parametrize('onroad', [False, True])
@pytest.mark.parametrize('spas', [False, True])
@pytest.mark.parametrize('enabled', [False, True])
def test_external_gate(onroad, spas, enabled):
  values = {'IsOnroad':onroad, 'CanfdBlinkerControl':spas, 'CanfdBlinkerKick':enabled}
  assert external_output_allowed(NS(get_bool=values.get)) == (onroad and not spas and not enabled)


@pytest.fixture
def source_output(output, monkeypatch):
  gate, values = output
  incoming, feedback = {}, []
  worker = NS(process=NS(poll=lambda: None), latest=lambda: incoming,
              send=lambda value: feedback.append(value), close=lambda **kw: None)
  monkeypatch.setattr(kick, 'Process', lambda *args: worker)
  cs = NS(canValid=True, gearShifter='drive', blinkerLever=False, leftBlinker=False, rightBlinker=False)
  return gate, values, incoming, feedback, cs


def hold_record(record, now, ident='hold-1', direction='left', started=None):
  record.update(stamp=now, ok=True, events=[], hold={
    'id': ident, 'direction': direction, 'time': now if started is None else started, 'source': 'lane'})


def submitted(side):
  data = bytearray(32)
  data[16] = side << 5
  return [(0x16A, bytes(data), 0)]


def test_common_hold_acknowledgement_and_stop(source_output):
  gate, _, record, feedback, cs = source_output
  hold_record(record, 10.)
  assert gate.request(cs, 10., True, True) == 3
  gate.feedback(cs, 10., [])
  assert feedback[-1]['accepted_id'] is None
  gate.feedback(cs, 10.1, submitted(3))
  assert feedback[-1]['accepted_id'] == 'hold-1'
  assert feedback[-1]['first_sent'] == 10.1
  gate.feedback(cs, 10.2, submitted(3))
  assert feedback[-1]['first_sent'] == 10.1
  for now in (11., 25., 60.):
    hold_record(record, now, started=10.)
    assert gate.request(cs, now, True, True) == 3
  record.update(stamp=60.1, hold=None)
  assert gate.request(cs, 60.1, True, True) == 0
  gate.feedback(cs, 60.1, [])
  assert feedback[-1]['accepted_id'] is None


@pytest.mark.parametrize('starting', [False, True])
def test_request_samples_freshness_after_reading_worker(source_output, starting):
  gate, _, record, _, cs = source_output
  if not starting:
    hold_record(record, 10.)
    assert gate.request(cs, 10., True, True) == 3
  # Source publishes between card's earlier timestamp and latest() returning.
  hold_record(record, 10.1002, started=10.1002 if starting else 10.)
  assert gate.request(cs, 10.1, True, True, clock=lambda: 10.1004) == 3
  assert gate.request_id == 'hold-1'


@pytest.mark.parametrize('stamp', [9., 10.3])
def test_post_read_clock_still_rejects_expired_or_future_records(source_output, stamp):
  gate, _, record, _, cs = source_output
  hold_record(record, 10.)
  assert gate.request(cs, 10., True, True) == 3
  hold_record(record, stamp, started=10.)
  assert gate.request(cs, 10.1, True, True, clock=lambda: 10.1004) == 0


def test_request_end_records_one_bounded_diagnostic(source_output):
  gate, _, record, _, cs = source_output
  events = []
  gate.event = lambda name, **data: events.append((name, data))
  hold_record(record, 10.)
  assert gate.request(cs, 10., True, True) == 3
  assert gate.request(cs, 10.3, True, True) == 0
  assert gate.request(cs, 10.4, True, True) == 0
  assert len(events) == 1
  name, data = events[0]
  assert name == 'canfdIndicatorRequestEnd'
  assert data['request'] == 'hold-1' and data['first_sent'] is None
  assert not data['healthy'] and data['continuing'] and data['ready']
  assert data['source_stamp'] == 10. and data['now'] == 10.3
  assert 'error' not in data


@pytest.mark.parametrize('fault', ['old_record', 'future_record', 'invalid', 'owner', 'lever', 'hazard', 'gear', 'opposite', 'cancel'])
def test_interrupted_hold_cannot_resume_same_id(source_output, fault):
  gate, _, record, _, cs = source_output
  hold_record(record, 10.)
  assert gate.request(cs, 10., True, True) == 3
  hold_record(record, 10.1, started=10.)
  record['stamp'] = 9. if fault == 'old_record' else 11. if fault == 'future_record' else 10.1
  record['ok'] = fault != 'invalid'
  cs.blinkerLever = fault == 'lever'
  cs.leftBlinker = fault == 'hazard'
  cs.rightBlinker = fault in ('hazard', 'opposite')
  cs.gearShifter = 'park' if fault == 'gear' else 'drive'
  if fault == 'cancel':
    record['hold'] = None
  assert gate.request(cs, 10.1, True, fault != 'owner') == 0
  cs.blinkerLever = cs.leftBlinker = cs.rightBlinker = False
  cs.gearShifter = 'drive'
  hold_record(record, 10.2, started=10.)
  assert gate.request(cs, 10.2, True, True) == 0
  hold_record(record, 10.3, ident='hold-2')
  assert gate.request(cs, 10.3, True, True) == 3


def test_explicit_tap_is_once_and_bounded_after_handshake(source_output):
  gate, _, record, _, cs = source_output
  record.update(stamp=10., ok=True, hold=None, events=[{'id': 'tap', 'time':10., 'direction':'right'}])
  assert gate.request(cs, 10., True, True) == 4
  record.update(stamp=10.5, events=[])
  assert gate.request(cs, 10.5, True, True) == 4
  gate.feedback(cs, 10.5, submitted(4))
  record['stamp'] = 11.49
  assert gate.request(cs, 11.49, True, True) == 4
  record['stamp'] = 11.51
  assert gate.request(cs, 11.51, True, True) == 0


def test_output_toggle_closes_worker_without_replaying_old_request(source_output):
  gate, values, record, _, cs = source_output
  hold_record(record, 10.)
  assert gate.request(cs, 10., True, True) == 3
  values['CanfdBlinkerKick'] = False
  assert gate.request(cs, 10.1, True, False) == 0
  assert gate.worker is None
  values['CanfdBlinkerKick'] = True
  hold_record(record, 11.2, started=10.)
  assert gate.request(cs, 11.2, True, True) == 0


@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('selected', [False, True])
@pytest.mark.parametrize('legacy_mode', [0, 1, 2, 3, 4])
def test_common_detector_settings_match_external_output(mode, selected, legacy_mode):
  import ast
  from pathlib import Path
  path = Path(__file__).parents[2] / 'controls/lib/desire_helper.py'
  methods = [node for node in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
             if isinstance(node, ast.FunctionDef) and node.name in ('_update_params_periodic', 'read_indicator_settings', '_load_indicator_settings')]
  scope = {'RUNTIME':Path('.'), 'read_json':lambda *args:{}, 'time':NS(monotonic=lambda:10.), 'CV':NS(KPH_TO_MS=1/3.6),
           'BLINKER_NONE':0}
  exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), 'exec'), scope)
  for native in (False, True):
    bools = dict.fromkeys(('ManualLaneChangeIndicator', 'ManualTurnIndicator', 'ModelDesireIndicator', 'ModelPathIndicator'), selected)
    bools['CanfdBlinkerKick'] = native
    ints = {'AutoBlinkerControl':mode, 'CanfdBlinkerKickModelMode':legacy_mode}
    reads = []
    def get_int(key, reads=reads, ints=ints):
      reads.append(key)
      return ints.get(key, 0)
    helper = NS(frame=100, kick_supported=native, external_indicator_supported=not native,
                boundary_indicator_supported=True, indicator_journal_time=0.,
                params=NS(get_bool=lambda key, bools=bools:bools.get(key, False), get_int=get_int, get_float=lambda key:0.))
    helper.journal = helper.kick_feedback = helper.indicator_config = None
    helper._load_indicator_settings = scope['_load_indicator_settings'].__get__(helper)
    helper.read_indicator_settings = scope['read_indicator_settings'].__get__(helper)
    for snapshot in (None, helper.read_indicator_settings()):
      scope['_update_params_periodic'](helper, snapshot)
      assert helper.manual_indicator_minimum == (2. if native else 0.)
      for name in ('boundary_indicator_enabled', 'manual_turn_indicator_enabled', 'model_desire_indicator_enabled', 'model_path_indicator_enabled'):
        assert getattr(helper, name) == (selected and mode in (1, 2))
      assert 'CanfdBlinkerKickModelMode' not in reads


def test_kick_uses_advertised_common_voice_route():
  from openpilot.selfdrive.car.voice_indicator import native_indicator
  from opendbc.car.hyundai.values import HyundaiFlags
  flags = HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2 | HyundaiFlags.ENABLE_BLINKERS
  cp = NS(brand='hyundai', passive=False, flags=flags, safetyConfigs=[NS(safetyParam=32768)])
  assert native_indicator(cp) is None
  cp.safetyConfigs[0].safetyParam = 0
  assert native_indicator(cp) == 'SPAS2'


def test_toggle_and_stale_input_release_ownership(output):
  gate, values = output
  prime_contract(gate)
  assert gate.update(True, 10.)
  values['CanfdBlinkerKick'] = False
  assert not gate.update(True, 10.01)
  assert not gate.owner.held
  values['CanfdBlinkerKick'] = True
  assert not gate.update(True, 10.1)  # Reacquisition needs fresh stock again.
  prime_contract(gate, 10.1)
  assert gate.update(True, 10.1)
  assert not gate.update(False, 10.11)
  assert not gate.owner.held
  values['IsOnroad'] = False
  assert not gate.update(True, 10.2)


@pytest.mark.parametrize('direction', [1, 2])
def test_waits_for_model_lamp_isolation(output, monkeypatch, tmp_path, direction):
  gate, _ = output
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  prime_contract(gate)
  assert gate.update(True, 10.)
  data = bytearray(32)
  data[16] = (direction + 2) << 5
  frames = [(0x16A, bytes(data), 0), (0x165, bytes(24), 0), (0x1A0, bytes(32), 0)]
  model = NS(meta=NS(indicatorIsolationMask=0))
  assert gate.isolate(frames, model, 10.) == frames[2:]
  journal = kick.read_json(tmp_path/'boundary-indicator.json', {})
  assert journal['mask'] == direction
  model.meta.indicatorIsolationMask = direction
  assert gate.isolate(frames, model, 10.05) == frames
  gate.owner.held = False
  assert gate.isolate(frames, model, 10.06) == frames[2:]


def test_journal_failure_blocks_lamp(output, monkeypatch):
  gate, _ = output
  gate.update(True, 10.)
  monkeypatch.setattr(kick, 'read_json', lambda *args: {})
  def fail(*args):
    raise OSError('unavailable')
  monkeypatch.setattr(kick, 'atomic_json', fail)
  data = bytearray(32)
  data[16] = 3 << 5
  assert gate.isolate([(0x16A, data, 0)], NS(meta=NS(indicatorIsolationMask=1)), 10.) == []


@pytest.mark.parametrize('handover', [False, True])
def test_admitted_tbt_keeps_mask_with_short_permission_and_cancels_tail(source_output, monkeypatch, tmp_path, handover):
  gate, _, record, _, cs = source_output
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  gate.owner.held = True
  hold_record(record, 10., direction='right')
  record['tbt_lane_request'] = 'hold-1'
  assert gate.request(cs, 10., True, True) == 4
  frames = submitted(4)
  model = NS(meta=NS(indicatorIsolationMask=0))
  assert gate.isolate(frames, model, 10.01) == []  # still waits for model acknowledgement
  path = tmp_path/'boundary-indicator.json'
  journal = kick.read_json(path, {})
  assert journal['mask'] == 2 and 'tbt_lane_request' not in journal
  assert not gate.lane_permission(10.02)
  model.meta.indicatorIsolationMask = 2
  assert gate.isolate(frames, model, 10.05) == frames
  gate.feedback(cs, 10.05, frames)
  hold_record(record, 10.15, direction='right', started=10.)
  assert gate.request(cs, 10.15, True, True) == 4
  assert gate.isolate(frames, model, 10.15) == frames
  assert gate.lane_permission(10.16) == kick.TBT_RIGHT
  record.update(stamp=10.2, tbt_lane_request=None)
  if not handover: record['hold'] = None
  assert gate.request(cs, 10.2, True, True) == (4 if handover else 0)
  journal = kick.read_json(path, {})
  assert journal['mask'] == 2 and not gate.lane_permission(10.2)


@pytest.mark.parametrize('fault', ['missing', 'wrong_id', 'observation', 'old', 'other_mask', 'no_owner', 'left'])
def test_tbt_permission_cannot_promote_other_lamps(source_output, monkeypatch, tmp_path, fault):
  gate, _, record, _, cs = source_output
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  gate.owner.held = fault != 'no_owner'
  side = 3 if fault == 'left' else 4
  hold_record(record, 10., direction='left' if fault == 'left' else 'right')
  if fault != 'missing': record['tbt_lane_request'] = 'other' if fault == 'wrong_id' else 'hold-1'
  if fault == 'observation': record['hold']['source'] = 'observation'
  gate.request(cs, 10., True, True)
  if fault == 'old': record['stamp'] = 9.
  model = NS(meta=NS(indicatorIsolationMask=2 if fault == 'other_mask' else 0))
  gate.isolate(submitted(side), model, 10.01)
  gate.feedback(cs, 10.01, submitted(side))
  assert not gate.lane_permission(10.02)


@pytest.mark.parametrize('stamp', [0, 9790000000, 10100000000, 10000000000])
@pytest.mark.parametrize('source', [0, 1, 2, 3, 4])
def test_kick_car_state_wire_contract(source, stamp):
  from openpilot.cereal import car
  from openpilot.common.tbt_signal import lane_input
  cs = car.CarState(kickLaneRequest=source, kickLaneRequestMonoTime=stamp)
  with car.CarState.from_bytes(cs.to_bytes()) as decoded:
    assert lane_input(decoded, 10.) == (source if stamp == 10000000000 and source in (1, 2, 3) else 0)


def lever_frame(direction, stamp=10., bus=0):
  data = bytearray.fromhex('8f30300000000000')
  data[3] = 0x40 if direction & 1 else 0
  data[4] = 1 if direction & 2 else 0
  data[0] = crc(data[1:])
  return (int(stamp * 1e9), [(0x3C1, bytes(data), bus)])


@pytest.mark.parametrize('direction', [1, 2])
def test_verified_driver_press_is_published_and_stops_native_output(output, direction):
  gate, _ = output
  gate.update(True, 10.)
  cs = NS(canValid=True)
  gate.observe_driver([lever_frame(0)], cs, 10.)
  assert cs.turnSignalDriverValid and cs.turnSignalDriverDirection == 0
  gate.observe_driver([lever_frame(direction, 10.01)], cs, 10.01)
  assert cs.turnSignalDriverValid and cs.turnSignalDriverDirection == direction
  assert (cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount) == (int(direction == 1), int(direction == 2))
  assert not gate.update(True, 10.01)
  assert gate.owner.held  # External adapters stay excluded while the driver takes over.


def test_short_driver_press_survives_release_in_same_can_batch(output):
  gate, _ = output
  gate.update(True, 10.)
  cs = NS(canValid=True)
  gate.observe_driver([lever_frame(0)], cs, 10.)
  gate.observe_driver([lever_frame(1, 10.01), lever_frame(0, 10.02)], cs, 10.02)
  assert cs.turnSignalDriverValid and cs.turnSignalDriverDirection == 0 and cs.leftBlinkerStalkCount == 1
  assert not gate.update(True, 10.02)


@pytest.mark.parametrize('enabled', [False, True])
def test_ordinary_stalk_counters_work_without_kick_ownership(output, enabled):
  gate, values = output
  values['CanfdBlinkerKick'] = enabled
  cs = NS(canValid=True, leftBlinkerStalkCount=254, rightBlinkerStalkCount=7)
  gate.observe_driver([], cs, 10.)
  assert not cs.turnSignalDriverValid
  assert (cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount) == (254, 7)
  cs = NS(canValid=True, leftBlinkerStalkCount=1, rightBlinkerStalkCount=8)
  gate.observe_driver([], cs, 10.01)
  assert (cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount) == (1, 8)


def test_counter_source_handoff_does_not_create_a_press(output):
  gate, values = output
  gate.update(True, 10.)
  cs = NS(canValid=True, leftBlinkerStalkCount=7, rightBlinkerStalkCount=2)
  gate.observe_driver([lever_frame(0)], cs, 10.)
  # An unverified legacy count must not enter the trusted counter stream.
  cs = NS(canValid=True, leftBlinkerStalkCount=8, rightBlinkerStalkCount=2)
  gate.observe_driver([lever_frame(0, 10.01)], cs, 10.01)
  assert cs.leftBlinkerStalkCount == 7
  values['CanfdBlinkerKick'] = False
  gate.update(True, 10.02)
  cs = NS(canValid=True, leftBlinkerStalkCount=8, rightBlinkerStalkCount=2)
  gate.observe_driver([], cs, 10.02)
  assert cs.leftBlinkerStalkCount == 7
  cs = NS(canValid=True, leftBlinkerStalkCount=9, rightBlinkerStalkCount=3)
  gate.observe_driver([], cs, 10.03)
  assert (cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount) == (8, 3)
  values['CanfdBlinkerKick'] = True
  gate.update(True, 10.04)
  cs = NS(canValid=True, leftBlinkerStalkCount=9, rightBlinkerStalkCount=3)
  gate.observe_driver([lever_frame(0, 10.04)], cs, 10.04)
  assert (cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount) == (8, 3)
  cs = NS(canValid=True, leftBlinkerStalkCount=10, rightBlinkerStalkCount=3)
  gate.observe_driver([lever_frame(1, 10.05)], cs, 10.05)
  assert (cs.leftBlinkerStalkCount, cs.rightBlinkerStalkCount) == (9, 3)


@pytest.mark.parametrize('blocked', ['owner', 'old_owner', 'off', 'offroad', 'invalid_can', 'bad_crc',
                                   'wrong_bus', 'tx_echo', 'old_frame', 'future_frame', 'short_frame'])
def test_unverified_lever_cannot_bypass_lamp_isolation(output, blocked):
  gate, values = output
  gate.update(True, 10.)
  cs = NS(canValid=blocked != 'invalid_can')
  if blocked == 'owner':
    gate.owner.held = False
  if blocked == 'old_owner':
    gate.owner.renewed = 9.
  values['CanfdBlinkerKick'] = blocked != 'off'
  values['IsOnroad'] = blocked != 'offroad'
  gate.observe_driver([lever_frame(0)], cs, 10.)
  frame = lever_frame(1, 9. if blocked == 'old_frame' else 11. if blocked == 'future_frame' else 10.01,
                      1 if blocked == 'wrong_bus' else 0x80 if blocked == 'tx_echo' else 0)
  if blocked in ('bad_crc', 'short_frame'):
    data = frame[1][0][1]
    frame[1][0] = (0x3C1, bytes([data[0] ^ 1]) + data[1:] if blocked == 'bad_crc' else data[:7], 0)
  gate.observe_driver([frame], cs, 10.01)
  assert cs.turnSignalDriverDirection == 0 and cs.leftBlinkerStalkCount == 0


def test_lease_handoff_and_stale_recovery_require_neutral(output):
  gate, _ = output
  gate.update(True, 10.)
  cs = NS(canValid=True)
  gate.observe_driver([lever_frame(1)], cs, 10.)
  assert not cs.turnSignalDriverValid
  gate.observe_driver([lever_frame(0, 10.01), lever_frame(1, 10.02)], cs, 10.02)
  assert cs.turnSignalDriverValid and cs.leftBlinkerStalkCount == 1
  gate.owner.renewed = 10.5
  gate.observe_driver([], cs, 10.5)
  assert not cs.turnSignalDriverValid
  gate.observe_driver([lever_frame(1, 10.51)], cs, 10.51)
  assert not cs.turnSignalDriverValid and cs.leftBlinkerStalkCount == 1
  gate.observe_driver([lever_frame(0, 10.52), lever_frame(1, 10.53)], cs, 10.53)
  assert cs.turnSignalDriverValid and cs.leftBlinkerStalkCount == 2


def test_spas_lamp_frames_never_create_a_driver_press(output):
  gate, _ = output
  gate.update(True, 10.)
  cs = NS(canValid=True)
  gate.observe_driver([lever_frame(0)], cs, 10.)
  data = bytearray(32)
  data[16] = 3 << 5
  gate.observe_driver([(10_010_000_000, [(0x16A, bytes(data), 0), (0x413, bytes(8), 0)])], cs, 10.01)
  assert cs.turnSignalDriverValid and cs.turnSignalDriverDirection == 0 and cs.leftBlinkerStalkCount == 0


@pytest.mark.parametrize('direction', [1, 2])
@pytest.mark.parametrize('quick_release', [False, True])
def test_verified_driver_is_recognized_while_native_lamp_mask_is_active(output, direction, quick_release):
  import ast
  from pathlib import Path
  from openpilot.selfdrive.controls.lib.desire_lib.boundary_indicator import BoundaryIndicator

  # Execute the production decoding methods without platform-only modeld imports.
  path = Path(__file__).parents[2] / 'controls/lib/desire_helper.py'
  methods = [n for n in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
             if isinstance(n, ast.FunctionDef) and n.name in ('_update_driver_blinker', '_update_stalk')]
  ns = {'BLINKER_NONE': 0, 'BLINKER_LEFT': 1, 'BLINKER_RIGHT': 2, 'DT_MDL': .05}
  exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), 'exec'), ns)
  observer = BoundaryIndicator()
  observer.own(10., direction)
  helper = NS(boundary_indicator=observer, kick_supported=True, tesla_auto_signals=False,
              tbt_lane_signal=False, bluetooth_lane_signal=0,
              _driver_signal_counts=None, _manual_signal_direction=0, _manual_signal_grace=0.,
              driver_blinker_state=0, laneChangeNeedTorque=0, stalk_counts=None)
  gate, _ = output
  gate.update(True, 10.)
  cs = NS(canValid=True, leftBlinker=direction == 1, rightBlinker=direction == 2)
  gate.observe_driver([lever_frame(0)], cs, 10.)
  assert ns['_update_driver_blinker'](helper, cs)[0] == 0
  assert ns['_update_stalk'](helper, cs) == 0
  frames = [lever_frame(direction, 10.01)]
  if quick_release:
    frames.append(lever_frame(0, 10.02))
  gate.observe_driver(frames, cs, 10.02)
  assert ns['_update_driver_blinker'](helper, cs) == (direction, True, True)
  assert ns['_update_stalk'](helper, cs) == direction
  assert observer.blocked == direction and observer.isolate_until == 22.
  gate.observe_driver([lever_frame(0, 10.03)], cs, 10.03)
  assert ns['_update_driver_blinker'](helper, cs)[0] == direction
  assert ns['_update_stalk'](helper, cs) == 0
  gate.owner.held = False
  gate.observe_driver([], cs, 10.04)
  assert ns['_update_driver_blinker'](helper, cs)[0] == 0


@pytest.mark.skipif(sys.platform != 'linux', reason='real fcntl ownership')
@pytest.mark.parametrize('external_name', ['USB2CAN', 'BT2CAN'])
@pytest.mark.parametrize('shared', [False, True])
def test_native_waits_for_external_release_and_receiver_expiry(output, tmp_path, external_name, shared):
  from openpilot.common.control_io import ControlIO
  gate, values = output
  clock = [10.]
  external = Owner(external_name, tmp_path, lambda: clock[0])
  gate.owner = Owner('CANFD Kick', tmp_path, lambda: clock[0], nonblocking_acquire=True)
  io = ControlIO(lambda: clock[0])
  if shared:
    gate.bind_io(io)
  assert external.acquire(True)
  assert not gate.update(True, clock[0])
  io.service()
  assert not gate.owner.held
  external.release()
  clock[0] += .1
  assert not gate.update(True, clock[0])
  io.service()
  assert not gate.owner.held
  clock[0] += GRACE
  assert not gate.update(True, clock[0])  # Ownership alone cannot admit CAN output.
  io.service()
  assert gate.owner.held
  clock[0] += .18
  prime_contract(gate, clock[0])
  assert gate.update(True, clock[0])
  assert not external.acquire(True)
  values['CanfdBlinkerKick'] = False
  assert not gate.update(True, clock[0])
  assert not external.acquire(True)
  io.service()
  assert not io.errors and not external.acquire(True)
  clock[0] += GRACE + .01
  assert external.acquire(True)


@pytest.mark.parametrize('blocked', [None, 'stale_model', 'stale_control', 'invalid_can', 'dashcam', 'off', 'no_isolation', 'driver'])
@pytest.mark.parametrize('delay_phase', ['none', 'owner', 'request', 'controller', 'isolate'])
def test_production_card_send_boundary(output, monkeypatch, tmp_path, blocked, delay_phase):
  import ast
  from pathlib import Path
  from openpilot.cereal import car, log
  from openpilot.selfdrive.pandad import can_list_to_can_capnp
  from openpilot.common import runtime_diagnostics

  elapsed = [0, 0]
  monkeypatch.setattr(runtime_diagnostics, 'time', NS(monotonic_ns=lambda: elapsed[0], thread_time_ns=lambda: elapsed[1]))

  gate, values = output
  record = {}
  hold_record(record, 10.)
  worker = NS(process=NS(poll=lambda:None), latest=lambda:record, send=lambda value:True, close=lambda **kw:None)
  monkeypatch.setattr(kick, 'Process', lambda *args:worker)
  values['ImpactDashcamReboot'] = blocked == 'dashcam'
  values['CanfdBlinkerKick'] = blocked != 'off'
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  path = Path(__file__).parents[1] / 'card.py'
  method = next(n for n in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
                if isinstance(n, ast.FunctionDef) and n.name == 'controls_update')
  ns = {'PhaseTiming': PhaseTiming, 'car':car, 'REPLAY':False, 'can_list_to_can_capnp':can_list_to_can_capnp,
        'time':NS(monotonic=lambda:10., monotonic_ns=lambda:10_000_000_000)}
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), ns)
  model = log.ModelDataV2.new_message()
  model.meta.indicatorIsolationMask = 0 if blocked == 'no_isolation' else 1
  class Messages(dict):
    def all_alive(self, services):
      return True
  sm = Messages(modelV2=model.as_reader(), radarState=None)
  sm.valid = sm.alive = dict.fromkeys(('carControl', 'modelV2', 'radarState'), True)
  sm.recv_time = dict.fromkeys(sm.valid, 10.)
  if blocked in ('stale_model', 'stale_control'):
    sm.recv_time['modelV2' if blocked == 'stale_model' else 'carControl'] = 9.
  controller = NS(kick_output_ready=False)
  payload = bytearray(32)
  payload[16] = 3 << 5
  def apply(*args):
    frames = [(0x16A, bytes(payload), 0)] if controller.kick_output_ready and controller.kick_direction else []
    return car.CarControl.Actuators.new_message().as_reader(), frames
  stages = ('apply', 'sendcan', 'total')
  sent = []
  card = NS(apply_timing=PhaseTiming(), apply_detail={}, kick_output=gate, spas_signals=NS(enabled=False), native_voice_indicator=None, initialized_prev=True,
            params=gate.params, sm=sm, CI=NS(CC=controller, apply=apply), tesla_signals=NS(configured=False),
            lateral_startup=NS(update=lambda *args:True), pm=NS(send=lambda *args:sent.append(args)),
            card_diag_recv_ns=10_000_000_000, card_diag_stage_names=stages,
            card_diag_stage_current=dict.fromkeys(stages, 0), card_diag_stage_sum_us=dict.fromkeys(stages, 0),
            card_diag_stage_max_us=dict.fromkeys(stages, 0), card_diag_process_max_us=0,
            card_diag_slow_process=0, card_diag_frames=0)
  prime_contract(gate)
  cs = car.CarState.new_message(canValid=blocked != 'invalid_can', gearShifter='drive')
  if blocked == 'driver':
    gate.update(True, 10.)
    gate.observe_driver([lever_frame(0, 9.99), lever_frame(1, 10.)], cs, 10.)
  if delay_phase != 'none':
    if delay_phase == 'owner':
      gate.next_update = 0.  # Include the owner renewal even after the driver setup call.
    obj, method, metric = {'owner': (gate.owner, 'acquire', 'kick_owner'),
                           'request': (gate, 'request', 'apply_kick_request'),
                           'controller': (card.CI, 'apply', 'apply_ci'),
                           'isolate': (gate, 'isolate', 'apply_isolate')}[delay_phase]
    original = getattr(obj, method)
    def delayed(*args, **kwargs):
      elapsed[0] += 100_000_000
      elapsed[1] += 2_000_000
      return original(*args, **kwargs)
    monkeypatch.setattr(obj, method, delayed)
  ns['controls_update'](card, cs.as_reader(), car.CarControl.new_message().as_reader())
  with log.Event.from_bytes(sent[-1][1]) as event:
    assert len(event.sendcan) == int(blocked is None)
  if delay_phase != 'none':
    assert card.apply_detail[f'{metric}_ms'] == 100.
    assert card.apply_detail[f'{metric}_cpu_ms'] == 2.


def prime_contract(gate, now=10., fault=None):
  from opendbc.car.hyundai.spas import frame
  if not isinstance(gate.owner, kick.KickLease):
    gate.owner.held = True
  cs = NS(canValid=True)
  for counter in range(10):
    stamp = now - (9-counter)*.02
    if not isinstance(gate.owner, kick.KickLease):
      gate.owner.renewed = stamp
    packets = [frame(addr, counter if fault != 'counter' else 0, None, gate.bus) for addr in SPAS]
    if fault == 'missing':
      packets = packets[:1]
    if fault == 'crc':
      packets = [(addr, bytes(len(data)), bus) for addr, data, bus in packets]
    if fault == 'bus':
      packets = [(addr, data, bus+1) for addr, data, bus in packets]
    if fault == 'length':
      packets = [(addr, data[:8], bus) for addr, data, bus in packets]
    gate.observe_driver([(int(stamp*1e9)-100, packets), lever_frame(0, stamp-1e-7)], cs, stamp)


@pytest.mark.parametrize('fault', ['missing', 'crc', 'counter', 'bus', 'length', 'stale', 'driver_stale', None])
def test_kick_requires_live_protocol_before_any_request(output, fault):
  gate, _ = output
  assert not gate.update(True, 10.)
  prime_contract(gate, fault=fault)
  if fault == 'driver_stale':
    gate.driver_stamp = 9.
  assert bool(gate.update(True, 10.2 if fault == 'stale' else 10.)) == (fault is None)


def test_admitted_kick_allows_ecu_silence_but_requires_fresh_driver(output):
  gate, _ = output
  prime_contract(gate)
  assert gate.update(True, 10.)
  gate.request_id = 'active'
  gate.owner.renewed = 10.2
  gate.observe_driver([lever_frame(0, 10.2)], NS(canValid=True), 10.2)
  assert gate.update(True, 10.2)
  assert not gate.update(True, 10.6)
  gate.request_id = None
  gate.driver_stamp = 10.6
  assert not gate.update(True, 10.6)  # A new request cannot reuse the old stock admission.


@pytest.mark.parametrize('counter,corrupt', [(9, False), (11, False), (10, True)])
def test_active_kick_stops_on_invalid_stock_contract(output, counter, corrupt):
  from opendbc.car.hyundai.spas import frame
  gate, _ = output
  prime_contract(gate)
  assert gate.update(True, 10.)
  gate.request_id = 'active'
  packet = frame(0x16A, counter, None, gate.bus)
  if corrupt:
    packet = (packet[0], bytes(32), packet[2])
  gate.owner.renewed = 10.02
  gate.observe_driver([(10_020_000_000, [packet]), lever_frame(0, 10.02)], NS(canValid=True), 10.02)
  assert not gate.update(True, 10.02)


@pytest.mark.parametrize('source', [1, 2, kick.TBT_RIGHT])
def test_kick_car_state_revokes_before_journal_worker_runs(source_output, tmp_path, monkeypatch, source):
  from openpilot.common.control_io import ControlIO
  gate, _, record, _, cs = source_output
  monkeypatch.setattr(kick, 'RUNTIME', tmp_path)
  now = [10.]
  io = ControlIO(lambda: now[0])
  gate.bind_io(io)
  gate.owner.acquire(True)
  assert gate.request(cs, 10., True, True) == 0
  io.service()
  if source == kick.TBT_RIGHT:
    hold_record(record, 10., direction='right')
    record['tbt_lane_request'] = 'hold-1'
  else:
    event = {'id': 'button', 'time': 10., 'direction': 'left' if source == 1 else 'right', 'device': 'remote'}
    record.update(stamp=10., ok=True, events=[event], devices=['remote'])
  side = gate.request(cs, 10., True, True)
  frames = submitted(side)
  model = NS(meta=NS(indicatorIsolationMask=0))
  assert not gate.isolate(frames, model, 10.)
  io.service()
  model.meta.indicatorIsolationMask = side - 2
  now[0] = 10.04
  assert gate.isolate(frames, model, io.clock()) == frames
  gate.feedback(cs, io.clock(), frames)
  now[0] = 10.05
  gate.observe_driver([lever_frame(0, 10.049)], cs, io.clock())
  assert cs.kickLaneRequest == source and cs.kickLaneRequestMonoTime > 0
  record.update(devices=[], events=[], hold=None, tbt_lane_request=None)
  assert not gate.request(cs, io.clock(), True, True)
  now[0] = 10.06
  gate.observe_driver([lever_frame(0, 10.059)], cs, io.clock())
  assert not cs.kickLaneRequest and not cs.kickLaneRequestMonoTime
  assert kick.read_json(tmp_path / 'boundary-indicator.json', {})['mask'] == side - 2
  assert not io.errors
