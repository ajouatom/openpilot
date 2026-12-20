"""Real NumPy head, Jetlink parsing, mode selection and loss of eligibility."""
from types import SimpleNamespace as NS
import json
from pathlib import Path

import numpy as np
import pytest

from jetlink import parallax_wire as px
from openpilot.cereal import log
from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.controls.lib.carrot_cruise import candidate, longitudinal_targets
from openpilot.selfdrive.modeld.jetlink.contracts import ModelSpec, parse_outputs, validate_model_spec
from openpilot.selfdrive.modeld.parallax import PARALLAX_SHA, policy
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parse_model_outputs import Parser


class State(dict):
  def tick(self, now):
    self.logMonoTime = {k: int(now * 1e9) for k in self}
    self.recv_time = dict.fromkeys(self, now)
    self.valid = self.alive = dict.fromkeys(self, True)


def state():
  cs = NS(gearShifter='drive', carrotCruise=1, vEgo=13., leftBlinker=False, rightBlinker=False,
          leftBlindspot=False, rightBlindspot=False, brakePressed=False, gasPressed=False, softHoldActive=0)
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
def test_real_policy(monkeypatch, mode):
  sm = state()
  if mode == 3:
    sm['carState'].carrotCruise = 0
    sm['carState'].parallaxAutoState = 1
  reference = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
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
    cs = sm['carState']
    cs.leftBlindspot, cs.rightBlindspot = i % 5 == 0, i % 7 == 0
    reference.set_blindspot(cs.leftBlindspot, cs.rightBlindspot)
    pred = reference.step_output(i, ts, 13., 0., False, False, row)
    sample = policy.request(mode, sm, meta, meta, True, now)
    reply = host.reply(row, sample if sample is not None else np.zeros(px.MOTION, np.float32), np.array([1., 0.]))
    np.testing.assert_array_equal(reply[:px.PREFIX], row[:px.PREFIX])
    outputs = parse_outputs(Parser(), spec, reply)
    assert 'hidden_state' not in outputs
    action = log.ModelDataV2.Action(desiredCurvature=.001, desiredAcceleration=.5)
    policy.publish(outputs, action, mode, sm, meta, meta, True, now - .035)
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


@pytest.mark.parametrize('fault', ['skew', 'calibration', 'budget', 'deadline', 'pedal', 'lost', 'cruise_off', 'bad_row', 'v4_reply'])
def test_no_stale_command(monkeypatch, fault):
  sm = state()
  monkeypatch.setattr(policy, 'time', NS(monotonic=lambda: 20.02 if fault == 'deadline' else 20.))
  main = NS(frame_id=31, timestamp_eof=19_950_000_000, timestamp_sof=19_930_000_000)
  extra = NS(timestamp_sof=main.timestamp_sof + (11_000_000 if fault == 'skew' else 0))
  sm['carState'].brakePressed = fault == 'pedal'
  sm['carState'].carrotCruise = int(fault != 'cruise_off')
  outputs = {}
  if fault != 'lost':
    outputs['_parallax'] = [4022. if fault == 'v4_reply' else 2., .25, np.nan if fault == 'bad_row' else .001, 0.]
  action = log.ModelDataV2.Action()
  policy.publish(outputs, action, 2, sm, main, extra, fault != 'calibration', 19.949 if fault == 'budget' else 19.965)
  assert action.parallaxMode == 0


def test_wire_contract():
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  assert spec.wire_packed_nbytes == spec.packed_nbytes + 4 * (10 + 1 + 6400 + 2048 + 16)
  assert spec.wire_output_nelem * 4 == 8880 and spec.output_nbytes == 88160
  host = px.HostPolicy(spec)
  row = np.zeros(22040, np.float32)
  frame, ts = 2**32 - 2, 2**58 + 1234567
  sample = px.motion(2, 20., .001, True, False, frame, ts)
  assert host.reply(row, sample, np.array([0., 1.]))[-4] == 0.
  assert host.runner.context.rhd
  assert host.runner.context.blindspot == (False, False)
  assert (host.runner.context.last_frame_id, host.runner.context.timestamp_ns) == (frame, ts)
  assert not host.reply(row, sample, np.array([1., 1.]))[-4:].any()
  assert host.runner.context.last_frame_id is None
  for value in (-1, .5, 16):
    sample[3] = value
    assert not host.reply(row, sample, np.array([1., 0.]))[px.PREFIX:].any()
    assert host.runner.context.last_frame_id is None
  sample[3] = 1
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


def test_default_microphone_missing_stale_and_disabled(monkeypatch):
  from unittest.mock import Mock
  from openpilot.selfdrive.modeld.parallax import sensors

  monkeypatch.delenv('CARROT_PARALLAX_AUDIO', raising=False)
  bus = Mock()
  bus.sub_sock.side_effect = lambda name, conflate: name
  now = 20_000_000_000
  monkeypatch.setattr(sensors, 'time', NS(monotonic_ns=lambda: now))
  messages = []
  bus.drain_sock.side_effect = lambda sock: messages if sock == 'rawAudioData' else []
  source = sensors.Sensors(bus, Mock())
  assert source.audio is not None
  def packet():
    sample = px.motion(2, 9., .001, False, True, 35, now)
    px.add_sensors(sample, None, source.read_audio())
    return px.sensors(sample)[1]

  assert packet() is None
  pcm = np.arange(800, dtype=np.int16).tobytes()
  messages.extend(NS(logMonoTime=now - (32 - i) * 50_000_000, rawAudioData=NS(data=pcm)) for i in range(33))
  mel, ok = packet()
  assert ok.all() and mel.shape == (16, 128) and np.isfinite(mel).all()
  messages.clear()
  batch = source.read_audio(defer=True)
  now += 200_000_000
  deferred_mel, deferred_ok = batch()
  np.testing.assert_array_equal(deferred_ok, ok)
  np.testing.assert_array_equal(deferred_mel, mel)
  assert packet() is None
  assert source.read_audio(active=False) is None and source.audio.total == 0
  bus.sub_sock.side_effect = RuntimeError('missing microphone')
  assert sensors.Sensors(bus, Mock()).read_audio() is None


def test_camera_sensors(monkeypatch):
  from unittest.mock import Mock
  from openpilot.common.transformations.camera import DEVICE_CAMERAS
  from openpilot.selfdrive.modeld.parallax.sensors import Sensors
  from openpilot.selfdrive.modeld.parallax.vision.side import SideStrips

  monkeypatch.setenv('CARROT_PARALLAX_AUDIO', '0')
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


def test_wrong_weights_cannot_start_usb_policy(monkeypatch):
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  monkeypatch.setattr(px, 'WEIGHTS_SHA', '0' * 64)
  with pytest.raises(ValueError, match='weights'):
    px.HostPolicy(spec)


def test_sensor_history_and_reply():
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  host = px.HostPolicy(spec)
  reference = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
  card = json.loads((Path(__file__).parents[1] / 'parallax/heads/model_card.json').read_text())
  assert card['id'] == px.WEIGHTS_SHA[:12] and card['name'] == host.runner.heads.name
  assert 0 < len(card['summary']) <= 90
  titles = [section['title'] for section in card['sections']]
  assert 'watch for' in titles and set(titles) <= {'better', 'worse', 'watch for'} and len(titles) == len(set(titles))
  for section in card['sections']:
    assert 1 <= len(section['items']) <= 4 and all(0 < len(line) <= 34 for line in section['items'])
  assert not host.runner.heads.motion_mask.any() and host.runner.context.lamp_width == 160
  assert host.runner.heads.name == 'V4.1.3' and host.runner.heads.has_audio and host.runner.heads.side is not None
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
    expected = reference.step_output(i, ts, 9., float(sample[2]), False, True, row, audio=(np.where(ok[:, None], mel, 0.), ok))
    actual = host.reply(row, sample, np.array([1., 0.]))
    sample.fill(0)
    np.testing.assert_array_equal(host.runner.context.strips[i], strips)
    if i < 35:
      assert not actual[px.PREFIX:].any()
    else:
      assert host.runner.heads.side_used
      expected_scene = np.concatenate([expected.scene[key].reshape(count) for key, count in px.SCENE_FIELDS])
      np.testing.assert_allclose(actual[px.ACTION_END:px.SCENE_END], expected_scene, atol=1e-6)
      assert expected.horn.shape == (6,) and np.all((expected.horn >= 0.) & (expected.horn <= 1.))
      np.testing.assert_allclose(actual[px.SCENE_END:], expected.horn, atol=1e-6)
      np.testing.assert_allclose(actual[px.PREFIX:px.ACTION_END], [2., expected.acceleration, expected.curvature, expected.should_stop], atol=1e-6)
  for index, value in [(px.HEADER, 2), (px.SIDE.start, .5), (px.SIDE.start, 65536), (px.MASK.start, .5), (px.MEL.start, 1.)]:
    sample = px.motion(2, 9., .001, False, True, 40, ts + 50_000_000)
    px.add_sensors(sample, strips, None)
    sample[index] = value
    assert not host.reply(row, sample, np.array([1., 0.]))[px.PREFIX:].any()
    assert host.runner.context.last_frame_id is None


def test_horn_only_changes_display_payload():
  from openpilot.selfdrive.modeld.parallax.runner import BLINKER_T
  from openpilot.selfdrive.modeld.parallax.scene import publish_horn
  from openpilot.selfdrive.ui.onroad.horn_indicator import current_horn, horn_text

  assert tuple(BLINKER_T) == px.HORN_T
  spec = ModelSpec.from_dict(json.loads((catalog.DIRECTORY / 'parallax.json').read_text()))
  host = px.HostPolicy(spec)
  host.runner.finish = lambda _: None
  pred = NS(acceleration=.2, curvature=.002, should_stop=False, scene=None)
  row = np.zeros(spec.output_nelem, np.float32)
  cases = [None, np.zeros(4), np.full(6, np.nan), np.full(6, 1.1), np.full(6, -.1), np.ones(6),
           np.array([.012, .1, .25, .3, .35, .4], np.float32)]
  baseline = None
  for i, horn in enumerate(cases):
    pred.horn = horn
    reply = host.reply_prepared(row, (2, pred))
    assert np.isfinite(reply).all()
    if baseline is None:
      baseline = reply[:px.SCENE_END].copy()
    np.testing.assert_array_equal(reply[:px.SCENE_END], baseline)
    parsed = parse_outputs(Parser(), spec, reply)
    assert parsed['_parallax'][0] == 2
    model = log.ModelDataV2.new_message()
    model.parallaxHead = 'V4.1.3'
    model.action.parallaxMode = 2
    publish_horn(model, parsed['_parallax_horn'])
    with log.ModelDataV2.from_bytes(model.to_bytes()) as received:
      requests = received.modelRequests
      assert not requests.leftBlinkerProbs and not requests.rightBlinkerProbs and not requests.reverseProbs
      if i < 5:
        assert not requests.hornProbs
      else:
        np.testing.assert_array_equal(list(requests.hornProbs), horn)
        assert list(requests.t) == list(px.HORN_T)
  sm = State(modelV2=model)
  sm.tick(10.)
  sm.recv_frame = {'modelV2': 2}
  state = NS(sm=sm, started=True, started_frame=1, parallax_horn=False)
  assert current_horn(state, 10.) is None
  state.parallax_horn = True
  assert current_horn(state, 10.01) == ('horn now 1.2% · 2s 10% · 4s 25%', .25)
  assert current_horn(state, 9.99) is None and current_horn(state, 10.16) is None
  for field in (sm.valid, sm.alive):
    field['modelV2'] = False
    assert current_horn(state, 10.) is None
    field['modelV2'] = True
  state.started_frame = 2
  assert current_horn(state, 10.) is None
  state.started_frame = 1
  model.action.parallaxMode = 0
  assert current_horn(state, 10.) is None
  assert horn_text(px.HORN_T, []) is None and horn_text(px.HORN_T, [0., 1.]) is None
  assert horn_text(px.HORN_T, [np.nan, .6, .2, .3, .4, .5]) == ('horn 2s 60% · 4s 20%', .6)
  assert horn_text(px.HORN_T, [.0004, .003, .0061, .02, .02, .02]) == ('horn now 0.0% · 2s 0.3% · 4s 0.6%', .0061)
