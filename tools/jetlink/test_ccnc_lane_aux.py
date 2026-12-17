from hashlib import sha256
import json
from queue import Queue
from types import SimpleNamespace

import pytest
import ccnc_lane_aux as aux


def test_bundled_stripnet_matches_the_lane_observer():
  root = aux.MODEL.parents[5]
  manifest = json.loads((root / 'rust/crates/ccnc-lane-type/assets/lane_strip_v4.json').read_text())
  assert sha256(aux.MODEL.read_bytes()).hexdigest() == manifest['model_sha256']
  assert list(aux.INPUT_SHAPE[1:]) == manifest['input']['shape']


def test_auxiliary_frame_rejects_bad_lengths():
  for data in [b'', b'\xff' * 12, b'\x02\0\0\0[]', b'\x02\0\0\0{}' + bytes(200_900)]:
    with pytest.raises(ValueError):
      aux.decode(data)


@pytest.mark.skipif(not aux.LaneAux.available(), reason='requires optional Jetson ONNX Runtime and NumPy')
def test_jetlink_stripnet_load_and_both_request_formats():
  import numpy as np
  replies = Queue()
  worker = aux.LaneAux(lambda kind, seq, parts: replies.put((kind, seq, parts[0])))

  def exchange(kind, head, blob=b''):
    worker.handle(SimpleNamespace(seq=12, msg_type=kind, payload=aux.encode(head, blob)))
    reply, seq, data = replies.get(timeout=10)
    assert (reply, seq) == (kind + 1, 12)
    return aux.decode(data)

  try:
    model = aux.MODEL.read_bytes()
    digest = sha256(model).hexdigest()
    assert exchange(aux.LOAD, {'sha256': '0' * 64, 'nbytes': len(model)})[0]['state'] == 'failed'
    assert exchange(aux.LOAD, {'sha256': digest, 'nbytes': len(model)})[0]['state'] == 'ready'
    request = {'id': 7, 'sha256': digest, 'outputs': ['type', 'color']}
    tensor = np.arange(3 * 128 * 128, dtype=np.uint8)
    float_head, float_data = exchange(aux.REQUEST, request, (tensor.astype('<f4') / 255.).tobytes())
    half_head, half_data = exchange(aux.REQUEST, dict(request, input='u8', outputs_dtype='f16'), tensor.tobytes())
    for head in [float_head, half_head]:
      assert head['ok'] and head['id'] == 7
      assert [out['shape'] for out in head['outputs']] == [[1, 5], [1, 3]]
    np.testing.assert_array_equal(np.frombuffer(float_data, '<f4').astype('<f2'), np.frombuffer(half_data, '<f2'))
    assert not exchange(aux.REQUEST, request, b'invalid')[0]['ok']
    assert not exchange(aux.REQUEST, dict(request, sha256='0' * 64), tensor.tobytes())[0]['ok']
  finally:
    worker.close()


def test_auxiliary_reply_waits_for_driving_reply_and_close_releases_worker():
  from threading import Event
  replies = Queue()
  worker = aux.LaneAux(lambda kind, seq, parts: replies.put(seq))
  ready = Event()

  def reject_model(digest, size):
    ready.set()
    raise ValueError('unsupported auxiliary model')

  worker._load = reject_model
  worker.driving_idle.clear()
  try:
    worker.handle(SimpleNamespace(seq=1, msg_type=aux.LOAD, payload=aux.encode({})))
    assert ready.wait(2)
    assert replies.empty()
    worker.driving_idle.set()
    assert replies.get(timeout=2) == 1
    ready.clear()
    worker.driving_idle.clear()
    worker.handle(SimpleNamespace(seq=2, msg_type=aux.LOAD, payload=aux.encode({})))
    assert ready.wait(2)
  finally:
    worker.close()
    worker.worker.shutdown(wait=True)
  assert replies.empty()
