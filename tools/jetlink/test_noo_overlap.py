"""Exercise the v8 request path with real Parallax and a deterministic stock engine."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest

from jetlink import parallax_wire as px
from jetlink.noo_host import Policy
from jetlink.spec import ModelSpec
import test_output_projection as harness


@pytest.fixture
def pipeline(monkeypatch):
  spec = ModelSpec.from_dict(json.loads((Path(__file__).resolve().parents[2] /
      'openpilot/selfdrive/modeld/model_catalog/parallax.json').read_text()))
  monkeypatch.setattr(harness, 'SPEC', spec)
  monkeypatch.setattr(px, 'V8', True)
  monkeypatch.setattr(px, 'CAPABILITY', px.NOO_CAPABILITY)
  monkeypatch.setattr(px, 'WIRE', px.PIXELS.stop)
  client, session, loaded, out = harness.pair()
  client._lz4 = False
  p = loaded.policy = object.__new__(Policy)
  p.stock = loaded.engine
  p.px = px.HostPolicy(spec)
  p.curb = None
  p.history = np.zeros(1, np.float32)
  buffers = {k: np.zeros_like(loaded.host_inputs[k]) for k in ('traffic_convention', 'action_t', 'desire')}
  buffers.update(stock_outputs=np.zeros((1, spec.output_nelem), np.float32), view_39=np.zeros(16384, np.float16),
                 nav_map=np.zeros(65536, np.uint8), navigation=np.zeros(47, np.float32))
  for key in ('state_map_features_q', 'state_navigation_features_q'):
    buffers[key] = np.zeros(1, np.float32)
  p.turn = NS(host_input=buffers.__getitem__, run=lambda: {
    'lateral_values': np.zeros(166), 'steering_candidate': np.zeros((1, 1)),
    'next_state_map_features_q': np.zeros(1), 'next_state_navigation_features_q': np.zeros(1)})
  image = np.zeros(spec.warped_shape, np.uint8)
  packed = np.zeros(spec.wire_packed_nelem, np.float32)
  packed[8] = 1.
  wire = packed[spec.packed_nelem:]
  strips = np.random.default_rng(42).integers(256, size=(2, 80, 80), dtype=np.uint8)

  def infer(i, mode=2, reset=False, bad=False, route=False, pixel=0xAB12, distance=0., route_id=4):
    wire.fill(0)
    if mode is not None:
      wire[:px.MOTION] = px.motion(mode, 10., .001, False, True, i, 1_000_000_000 + 50_000_000*i)
      px.add_sensors(wire[:px.MOTION], strips, None)
      if bad:
        wire[px.HEADER] = 2
    if route:
      wire[px.ROUTE] = [1, 2, 3, route_id]
      wire[px.COMMAND][10] = 1
      wire[px.COMMAND][-1] = distance
      wire[px.PIXELS] = pixel
    return client.infer(image, packed, i, reset=reset)

  infer.client, infer.session = client, session
  with ThreadPoolExecutor(max_workers=1) as pool:
    p.executor = pool
    yield p, out, infer


def test_prepare_concurrent_with_stock_and_reset_before_reuse(pipeline, monkeypatch):
  p, outputs, infer = pipeline
  entered, release = threading.Event(), threading.Event()
  prepare = p.px.runner.prepare_side
  def side(*args):
    entered.set()
    assert release.wait(2)
    prepare(*args)
  def stock():
    assert entered.wait(2)
    release.set()
    return outputs
  monkeypatch.setattr(p.px.runner, 'prepare_side', side)
  monkeypatch.setattr(p.stock, 'run', stock)
  for i in range(30):
    assert not infer(i, mode=0)[px.PREFIX:].any()
  assert infer(30)[px.PREFIX] == 2
  assert infer(31, mode=1)[px.PREFIX] == 1
  assert not infer(32, bad=True)[px.PREFIX:].any()
  assert p.px.runner.context.last_frame_id is None
  assert not infer(33, reset=True)[px.PREFIX:].any()
  assert not infer(34, mode=None)[px.PREFIX:].any()
  assert p.px.runner.context.last_frame_id is None


def test_navigation_staged_during_stock_and_cleared_on_next_request(pipeline, monkeypatch):
  p, outputs, infer = pipeline
  staged = threading.Event()
  original = p._stage_turn

  def stage(*args):
    active = original(*args)
    staged.set()
    return active

  def stock():
    assert staged.wait(2)
    staged.clear()
    return outputs

  monkeypatch.setattr(p, '_stage_turn', stage)
  monkeypatch.setattr(p.stock, 'run', stock)
  infer(0, route=True)
  assert p.last_route == ((1, 2, 3, 4), 10)
  assert p.turn.host_input('navigation')[10] == 1
  assert p.turn.host_input('nav_map').tobytes() == bytes([0x12, 0xAB]) * 32768
  infer(1)
  assert p.last_route is None
  assert not p.turn.host_input('navigation').any()
  assert not p.turn.host_input('nav_map').any()


@pytest.mark.parametrize('value', [-1, .5, 65536, np.nan])
def test_staged_map_validation(pipeline, value):
  p, _, _ = pipeline
  wire = np.zeros(px.WIRE, np.float32)
  wire[px.PIXELS][-1] = value
  with pytest.raises(ValueError, match='Invalid NOO'):
    p._stage_turn(wire, {})


def test_failed_stock_drains_preparation_before_reset(pipeline, monkeypatch):
  p, outputs, infer = pipeline
  started, completed = threading.Event(), threading.Event()
  def stock():
    assert started.wait(2)
    raise RuntimeError('failed stock')
  def side(*args):
    started.set()
    completed.set()
  monkeypatch.setattr(p.px.runner, 'prepare_side', side)
  monkeypatch.setattr(p.stock, 'run', stock)
  with pytest.raises(RuntimeError, match='failed stock'):
    infer(0)
  assert completed.is_set() and p.px.runner.context.last_frame_id is None
  monkeypatch.setattr(p.stock, 'run', lambda: outputs)
  assert not infer(1, reset=True)[px.PREFIX:].any()


def test_standard_session_on_noo_host(monkeypatch):
  spec = ModelSpec.from_dict(json.loads((Path(__file__).resolve().parents[2] /
      'openpilot/selfdrive/modeld/model_catalog/parallax.json').read_text()))
  monkeypatch.setattr(harness, 'SPEC', spec)
  # Keep the client standard. Only the receiving side has a v8 installation.
  client, session, loaded, outputs = harness.pair()
  transport = session.t
  handle = transport.handler
  def serve(message):
    with monkeypatch.context() as host:
      host.setattr(px, 'V8', True)
      host.setattr(px, 'CAPABILITY', px.NOO_CAPABILITY)
      host.setattr(px, 'WIRE', px.PIXELS.stop)
      handle(message)
  transport.handler = serve
  p = loaded.policy = object.__new__(Policy)
  p.stock = loaded.engine
  p.px = px.HostPolicy(spec)
  p.reset = p.px.reset
  reference = px.HostPolicy(spec)
  image = np.zeros(spec.warped_shape, np.uint8)
  packed = np.zeros(spec.wire_packed_nelem, np.float32)
  packed[8] = 1.
  with ThreadPoolExecutor(max_workers=1) as p.executor:
    client.hello()
    assert session._standard_on_noo and client._parallax_negotiated
    for i in range(36):
      sample = px.motion(2, 10., .001, False, True, i, 1_000_000_000 + 50_000_000*i)
      packed[spec.packed_nelem:] = sample
      actual = client.infer(image, packed, i, reset=i == 0)
      expected = reference.reply(outputs['outputs'].reshape(-1), sample, loaded.host_inputs['traffic_convention'])
      np.testing.assert_array_equal(actual, expected)
    assert actual[px.PREFIX] == 2
    client.hello()
    assert not client.infer(image, packed, 36)[px.PREFIX:].any()
    with monkeypatch.context() as v8:
      v8.setattr(px, 'CAPABILITY', px.NOO_CAPABILITY)
      client.hello()
      assert not session._standard_on_noo and client._parallax_negotiated
    for fields in ({px.STANDARD_CAPABILITY: 'wrong'},
                   {px.STANDARD_CAPABILITY: px.SPEC_SHA, px.NOO_CAPABILITY: px.SPEC_SHA}):
      body = json.dumps({'client': fields}).encode()
      serve(harness.Message(harness.P.Msg.HELLO_REQ, 1, 0, memoryview(body)))
      assert not session._standard_on_noo and not session._parallax_negotiated


def test_noo_map_references_keep_current_controls_and_pixels(pipeline):
  policy, _, infer = pipeline
  client, session = infer.client, infer.session
  now = 100.
  client._noo_maps.clock = session._noo_maps.clock = lambda: now
  for i, (frame, route, pixel, reset, reused) in enumerate([
    (1, 1, 11, True, False), (2, 1, 11, False, True), (3, 1, 12, False, False),
    (4, 2, 12, False, False), (5, 2, 12, False, True), (6, 2, 12, True, False),
    (8, 2, 12, False, False), (9, 0, 0, False, False), (10, 2, 12, False, False),
    (11, 2, 12, False, True), (12, 2, 12, False, False),
  ]):
    now += .31 if frame == 12 else .05
    infer(frame, route=bool(route), pixel=pixel, distance=i / 16, route_id=route, reset=reset)
    assert client.last_noo_map_reused is reused
    assert client.last_request_bytes == 427380 + (8 if reused else 65536 if route else 0)
    assert policy.turn.host_input('nav_map').tobytes() == bytes([pixel, 0]) * 32768
    assert policy.turn.host_input('navigation')[-1] == (i / 16 if route else 0)
  client.hello()
  infer(13, route=True, pixel=12, route_id=2)
  assert client.last_request_bytes == 492916


@pytest.mark.parametrize('side', ['client', 'host'])
@pytest.mark.parametrize('value', [None, False, 1, 'true'])
def test_noo_legacy_peer_keeps_inline_wire(pipeline, side, value):
  policy, _, infer = pipeline
  client = infer.client
  original = client.t.send
  def send(kind, seq, parts=(), flags=0, timeout=None):
    if kind == (harness.P.Msg.HELLO_REQ if side == 'client' else harness.P.Msg.HELLO_RESP):
      body = json.loads(b''.join(parts))
      fields = body.get('client', body)
      if value is None:
        del fields[px.MAP_CAPABILITY]
      else:
        fields[px.MAP_CAPABILITY] = value
      parts = (json.dumps(body).encode(),)
    original(kind, seq, parts, flags, timeout)
  client.t.send = send
  client.hello()
  assert client._noo_maps is None
  for i in range(3):
    infer(i, route=True)
    assert client.last_request_bytes == 492916
    assert policy.turn.host_input('nav_map').tobytes() == bytes([0x12, 0xAB]) * 32768


@pytest.mark.parametrize('failure', ['token', 'expiry', 'gap', 'route', 'reset', 'short', 'unnegotiated'])
def test_noo_invalid_reference_never_reaches_engine(pipeline, failure):
  policy, _, infer = pipeline
  session, transport = infer.session, infer.client.t
  now = 1.
  session._noo_maps.clock = infer.client._noo_maps.clock = lambda: now
  infer(1, route=True)
  original = transport.handler
  def corrupt(msg):
    assert len(msg.payload) == 427388
    if failure == 'token':
      msg.payload[-1] ^= 1
    elif failure == 'gap':
      msg.payload[0] += 1
    elif failure == 'route':
      msg.payload[8 + 393216 + 48 + px.ROUTE.start * 4] ^= 1
    elif failure == 'reset':
      msg.payload[4] |= 1
    elif failure == 'short':
      msg = harness.Message(msg.msg_type, msg.seq, msg.flags, msg.payload[:-1])
    elif failure == 'unnegotiated':
      session._noo_maps = None
    elif failure == 'expiry':
      session._noo_maps.clock = lambda: now + .5
    original(msg)
  transport.handler = corrupt
  policy.stock.run = lambda: pytest.fail('bad reference reached the engine')
  with pytest.raises(harness.LinkError, match='BAD_SHAPE'):
    infer(2, route=True)
  assert infer.client.dead
  assert session._noo_maps is None or session._noo_maps.pixels is None
