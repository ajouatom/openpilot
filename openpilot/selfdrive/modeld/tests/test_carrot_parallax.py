"""Real NumPy head, Jetlink parsing, mode selection and loss of eligibility."""
from types import SimpleNamespace as NS
import json

import numpy as np
import pytest

from jetlink import parallax_wire as px
from openpilot.cereal import log
from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.controls.lib.carrot_cruise import candidate, longitudinal_targets
from openpilot.selfdrive.modeld.jetlink.contracts import ModelSpec, parse_outputs, validate_model_spec
from openpilot.selfdrive.modeld.parallax import PARALLAX_SHA, policy
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parse_model_outputs import Parser


class State(dict):
  def tick(self, now):
    self.logMonoTime = {k: int(now * 1e9) for k in self}
    self.recv_time = dict.fromkeys(self, now)
    self.valid = self.alive = dict.fromkeys(self, True)


def state():
  cs = NS(gearShifter='drive', carrotCruise=1, vEgo=13., leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False, softHoldActive=0)
  sm = State(carState=cs, modelV2=log.ModelDataV2.new_message(), longitudinalPlan=None, controlsState=NS(curvature=0.), liveCalibration=None)
  sm.tick(20.)
  sm['modelV2'].timestampEof = 20_000_000_000
  return sm


def test_local_experiment_uses_exact_boot_pin(tmp_path, monkeypatch):
  monkeypatch.setattr(catalog, 'parallax_requested', lambda: False)
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'a')
  catalog.select('springbock')
  catalog.freeze_boot()
  spec = validate_model_spec(ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text())))
  assert spec.sha256 == PARALLAX_SHA and spec.output_nelem == 22040
  assert spec.output_slices == ModelSpec.from_dict(catalog.model_spec('springbock')).output_slices
  profile = json.loads((catalog.DIRECTORY / 'parallax-local.json').read_text())
  assert profile['model'] == {'sha256': spec.sha256, 'size': spec.nbytes}
  catalog.atomic_json(tmp_path / 'parallax-jetson.json', profile)
  assert catalog.parallax_profile() is None
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'b')
  catalog.freeze_boot()
  assert catalog.parallax_profile() == profile
  from openpilot.common import jetson_model
  original = jetson_model.Path.is_file
  monkeypatch.setattr(jetson_model.Path, 'is_file', lambda x: x.as_posix() == '/TICI' or original(x))
  assert jetson_model.read_spec() == spec.to_dict()
  assert jetson_model.selected_release(tmp_path / 'host_release.json') == profile
  assert policy.prepare(None)
  catalog.select('n16')
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'c')
  catalog.freeze_boot()
  assert catalog.parallax_profile() is None
  assert jetson_model.read_spec() == catalog.model_spec('n16')
  assert not policy.prepare(None)


@pytest.mark.parametrize('mode', [0, 1, 2, 3, 4])
@pytest.mark.parametrize('v4', [False, True])
def test_real_policy(monkeypatch, mode, v4):
  sm = state()
  if mode == 3:
    sm['carState'].carrotCruise = 0
    sm['carState'].parallaxAutoState = 1
  if v4:
    from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
    from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head
    reference = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
  else:
    reference = ParallaxRunner()
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  host = px.HostPolicy(spec)
  rng = np.random.default_rng(19)
  clock = NS(monotonic=lambda: now)
  monkeypatch.setattr(policy, 'time', clock)
  for i in range(33):
    now = 20.06 + i * .05
    sm.tick(now)
    ts = 20_000_000_000 + i * 50_000_000
    meta = NS(frame_id=i, timestamp_eof=ts, timestamp_sof=ts)
    row = rng.normal(0., .1, spec.output_nelem).astype(np.float32)
    pred = reference.step_output(i, ts, 13., 0., False, False, row)
    sample = policy.request(mode, sm, meta, meta, True, now, v4=v4)
    reply = host.reply(row, sample if sample is not None else np.zeros(px.MOTION, np.float32), np.array([1., 0.]))
    np.testing.assert_array_equal(reply[:px.PREFIX], row[:px.PREFIX])
    outputs = parse_outputs(Parser(), spec, reply)
    assert 'hidden_state' not in outputs
    action = log.ModelDataV2.Action(desiredCurvature=.001, desiredAcceleration=.5)
    policy.publish(outputs, action, mode, sm, meta, meta, True, now - .035, v4=v4)
    assert action.desiredAcceleration == .5 and action.desiredCurvature == pytest.approx(.001)
    if mode in (1, 2, 3) and i >= 30:
      assert action.parallaxMode == mode
      assert action.parallaxAcceleration == pytest.approx(pred.acceleration)
      assert action.parallaxCurvature == pytest.approx(pred.curvature if mode in (2, 3) else 0.)
      assert action.parallaxShouldStop == pred.should_stop
    else:
      assert action.parallaxMode == 0
  action = log.ModelDataV2.Action()
  policy.publish({}, action, mode, sm, meta, meta, True, now)
  assert action.parallaxMode == 0
  assert host.reply(row, np.zeros(px.MOTION, np.float32), np.array([1., 0.]))[-4] == 0
  assert host.runner.context.last_frame_id is None


@pytest.mark.parametrize('condition', ['off', 'pedal', 'hold', 'stale', 'late', 'invalid', 'nan', 'no_long', 'changed', 'good'])
def test_controls_gate(condition):
  sm = state()
  cs, action = sm['carState'], sm['modelV2'].action
  action.parallaxMode = 2
  action.parallaxAcceleration = -.6
  if condition == 'off':
    cs.carrotCruise = 0
  if condition == 'pedal':
    cs.gasPressed = True
  if condition == 'hold':
    cs.softHoldActive = 1
  if condition == 'stale':
    sm.logMonoTime['longitudinalPlan'] -= 300_000_000
  if condition == 'late':
    sm['modelV2'].timestampEof -= 300_000_000
  if condition == 'invalid':
    sm.valid['modelV2'] = False
  if condition == 'nan':
    action.parallaxCurvature = float('nan')
  result = candidate(sm, cs, condition != 'no_long', 20., NS(get_int=lambda _: 0 if condition == 'changed' else 2))
  assert (result is not None) == (condition == 'good')


def test_longitudinal_limits():
  action = NS(parallaxAcceleration=-1., parallaxShouldStop=False)
  assert longitudinal_targets(None, 10., .4, 11., False) == (.4, 11., False)
  assert longitudinal_targets(action, 10., .4, 11., False) == (-1., 9.95, False)
  assert longitudinal_targets(action, 10., -2., 8., True) == (-2., 8., True)
  action.parallaxShouldStop = True
  assert longitudinal_targets(action, 0., .1, .01, False) == (-1., 0., True)


@pytest.mark.parametrize('fault', ['skew', 'calibration', 'budget', 'deadline', 'pedal', 'lost', 'cruise_off', 'bad_row'])
def test_no_stale_command(monkeypatch, fault):
  sm = state()
  monkeypatch.setattr(policy, 'time', NS(monotonic=lambda: 20.02 if fault == 'deadline' else 20.))
  main = NS(frame_id=31, timestamp_eof=19_950_000_000, timestamp_sof=19_930_000_000)
  extra = NS(timestamp_sof=main.timestamp_sof + (11_000_000 if fault == 'skew' else 0))
  sm['carState'].brakePressed = fault == 'pedal'
  sm['carState'].carrotCruise = int(fault != 'cruise_off')
  outputs = {}
  if fault != 'lost':
    outputs['_parallax'] = [2., .25, np.nan if fault == 'bad_row' else .001, 0.]
  action = log.ModelDataV2.Action()
  policy.publish(outputs, action, 2, sm, main, extra, fault != 'calibration', 19.949 if fault == 'budget' else 19.965)
  assert action.parallaxMode == 0


def test_wire_contract():
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  assert spec.wire_packed_nbytes == spec.packed_nbytes + 4 * (10 + 1 + 6400 + 2048 + 16)
  assert spec.wire_output_nelem * 4 == 8280 and spec.output_nbytes == 88160
  host = px.HostPolicy(spec)
  row = np.zeros(22040, np.float32)
  frame, ts = 2**32 - 2, 2**58 + 1234567
  sample = px.motion(2, 20., .001, True, False, frame, ts)
  assert host.reply(row, sample, np.array([0., 1.]))[-4] == 0.
  assert host.runner.context.rhd
  assert (host.runner.context.last_frame_id, host.runner.context.timestamp_ns) == (frame, ts)
  assert not host.reply(row, sample, np.array([1., 1.]))[-4:].any()
  assert host.runner.context.last_frame_id is None
  sample[-1] = .5
  assert not host.reply(row, sample, np.array([1., 0.]))[-4:].any()
  assert host.runner.context.last_frame_id is None
  for size in (2066, 22040, 2069, 2071):
    with pytest.raises(ValueError):
      parse_outputs(Parser(), spec, row[:size])
  spec.output_slices['pad'] = slice(18450, 18453)
  with pytest.raises(ValueError):
    validate_model_spec(spec)


@pytest.mark.parametrize('speed,standstill,gear,raw,accepted', [
  (-.0011, True, 'drive', 0., True), (-.0021, True, 'drive', 0., False),
  (0., True, 'park', 0., False), (1., False, 'reverse', 1., False),
  (-.001, False, 'drive', 0., False), (-.001, True, 'reverse', 0., False),
  (-.001, True, 'drive', .04, False), (float('nan'), True, 'drive', 0., False)])
def test_stationary_filter_residue(speed, standstill, gear, raw, accepted):
  sm = state()
  cs = sm['carState']
  cs.vEgo, cs.standstill, cs.gearShifter, cs.vEgoRaw = speed, standstill, gear, raw
  meta = NS(frame_id=30, timestamp_eof=19_950_000_000, timestamp_sof=19_930_000_000)
  sample = policy.request(2, sm, meta, meta, True, 20.)
  if accepted:
    assert sample[1] == 0.
  else:
    assert sample is None


@pytest.mark.parametrize('blocked', ['gasPressed', 'brakePressed', 'softHoldActive', 'carrotCruise', 'parallaxAutoState'])
def test_passive_context_never_supplies_control(blocked):
  sm = state()
  cs = sm['carState']
  mode = 3 if blocked == 'parallaxAutoState' else 2
  cs.gearShifter = 'drive'
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  host = px.HostPolicy(spec)
  row = np.zeros(spec.output_nelem, np.float32)
  for i in range(37):
    setattr(cs, blocked, int(i >= 35) if blocked in ('carrotCruise', 'parallaxAutoState') else i < 35)
    ts = 20_000_000_000 + i * 50_000_000
    now = ts / 1e9 + .06
    sm.tick(now)
    meta = NS(frame_id=i, timestamp_eof=ts, timestamp_sof=ts)
    sample = policy.request(mode, sm, meta, meta, True, now)
    assert sample[0] == (0 if i < 35 else 2)
    reply = host.reply(row, sample, np.array([1., 0.]))
    if i < 35:
      assert not np.any(reply[px.PREFIX:])
      assert not policy.eligible(mode, sm, meta, meta, True, now)
    else:
      assert reply[px.PREFIX] == 2
  assert policy.request(0, sm, meta, meta, True, now) is None
  assert policy.request(mode, sm, meta, meta, True, now + .5) is None
  assert not host.reply(row, np.zeros(px.MOTION, np.float32), np.array([1., 0.]))[px.PREFIX:].any()
  assert host.runner.context.last_frame_id is None


def test_camera_sensors(monkeypatch):
  from unittest.mock import Mock
  from openpilot.common.transformations.camera import DEVICE_CAMERAS
  from openpilot.selfdrive.modeld.parallax.sensors import Sensors
  from openpilot.selfdrive.modeld.parallax.vision.side import SideStrips

  monkeypatch.delenv('CARROT_PARALLAX_AUDIO', raising=False)
  messaging = Mock()
  sensors = Sensors(messaging, Mock())
  messaging.sub_sock.assert_not_called()
  assert sensors.read_audio() is None
  cam = DEVICE_CAMERAS[('mici', 'os04c10')].ecam
  pixels = np.random.default_rng(17).integers(0, 256, (cam.height, cam.width + 24), dtype=np.uint8)
  buf = NS(width=cam.width, height=cam.height, stride=pixels.shape[1], data=pixels)
  for i in range(2):
    rpy = np.array([.01, .01, i * .05])
    sample = px.motion(2, 5., 0., False, False, i, 20_000_000_000)
    packet = sensors.prepare(sample, buf, cam.intrinsics, rpy, None)
    strips, audio = px.sensors(packet)
    expected = SideStrips(cam.intrinsics)
    expected.calibrate(rpy)
    np.testing.assert_array_equal(strips, expected.extract(pixels[:, :cam.width]))
    assert audio is None
  buf.data = b''
  assert sensors.prepare(sample, buf, cam.intrinsics, rpy, None) is None


def test_sensor_history_and_reply():
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  host, reference = px.HostPolicy(spec), ParallaxRunner()
  rng = np.random.default_rng(43)
  row = np.zeros(22040, np.float32)
  for i in range(40):
    ts = 20_000_000_000 + 50_000_000 * i
    sample = px.motion(0 if i < 35 else 2, 9., .001, False, True, i, ts)
    strips = rng.integers(0, 256, (2, 80, 80), dtype=np.uint8)
    mel = rng.standard_normal((16, 128)).astype(np.float32)
    ok = np.arange(16) % 2 == 0
    px.add_sensors(sample, strips, (mel, ok))
    assert not sample[px.MEL].reshape(16, 128)[~ok].any()
    reference.prepare_side(i, strips)
    expected = reference.step_output(i, ts, 9., .001, False, True, row, audio=(np.where(ok[:, None], mel, 0.), ok))
    actual = host.reply(row, sample, np.array([1., 0.]))
    sample.fill(0)
    np.testing.assert_array_equal(host.runner.context.strips[i], strips)
    if i < 35:
      assert not actual[px.PREFIX:].any()
    else:
      np.testing.assert_allclose(actual[px.PREFIX:], [2., expected.acceleration, expected.curvature, expected.should_stop], atol=1e-6)
  for index, value in [(px.HEADER, 2), (px.SIDE.start, .5), (px.SIDE.start, 65536), (px.MASK.start, .5), (px.MEL.start, 1.)]:
    sample = px.motion(2, 9., .001, False, True, 40, ts + 50_000_000)
    px.add_sensors(sample, strips, None)
    sample[index] = value
    assert not host.reply(row, sample, np.array([1., 0.]))[px.PREFIX:].any()
    assert host.runner.context.last_frame_id is None


@pytest.mark.parametrize('v4', [True, False])
def test_cross_version_action_is_never_applied(monkeypatch, v4):
  sm = state()
  now = 15.
  sm.tick(now)
  monkeypatch.setattr(policy, 'time', NS(monotonic=lambda: now))
  meta = NS(frame_id=7, timestamp_eof=14_960_000_000, timestamp_sof=14_960_000_000)
  action = log.ModelDataV2.Action()
  wrong = 2 if v4 else px.V4_TAG + 2
  policy.publish({'_parallax': (wrong, .2, .003, 1)}, action, 2, sm, meta, meta, True, now, v4=v4)
  assert not action.parallaxMode and not action.parallaxShouldStop
  sm['carState'].parallaxAutoState = 6
  sample = policy.request(3, sm, meta, meta, True, now, v4=v4)
  assert sample[0] == (px.V4_TAG if v4 else 0)


def test_v4_standstill_history_handover_and_sensor_rejection():
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  host = px.HostPolicy(spec)
  row = np.zeros(spec.output_nelem, np.float32)
  side = np.array([1., 0.])
  def reply(frame, mode, bad=False):
    sample = px.motion(mode, 0., .01, False, False, frame, 20_000_000_000 + frame * 50_000_000)
    if bad:
      sample[px.HEADER] = 1
    return host.reply(row, sample, side)[px.PREFIX:]
  for i in range(31):
    assert not reply(i, px.V4_TAG).any()
  active = reply(31, px.V4_TAG + 2)
  assert active[0] == px.V4_TAG + 2 and np.isfinite(active).all()
  assert not reply(32, 2).any()
  assert not reply(33, px.V4_TAG + 2).any()
  assert not reply(34, px.V4_TAG + 2, True).any()
  assert host.runner.context.last_frame_id is None


def test_v4_only_accepts_current_signed_peer(monkeypatch):
  from openpilot.selfdrive.modeld.jetlink.link import check_parallax_peer
  monkeypatch.setattr(catalog, 'parallax_v4_active', lambda: True)
  monkeypatch.setattr(catalog, 'parallax_profile', lambda: {'source_commit': 'a'*40})
  hello = {px.CAPABILITY: px.SPEC_SHA}
  for peer in ({}, {px.V4_CAPABILITY: px.V4_SHA}, {'carrot_source_commit': 'a'*40},
               {px.V4_CAPABILITY: 'wrong', 'carrot_source_commit': 'a'*40}):
    with pytest.raises(ValueError):
      check_parallax_peer({**hello, 'peer': peer})
  check_parallax_peer({**hello, 'peer': {px.V4_CAPABILITY: px.V4_SHA, 'carrot_source_commit': 'a'*40}})
