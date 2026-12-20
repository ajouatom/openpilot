"""Owner v8 checks for the last local and first external prediction."""
from concurrent.futures import Future, ThreadPoolExecutor
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.modeld.jetlink import model
from openpilot.selfdrive.modeld.jetlink.noo_v8 import px, warm_parallax
from jetlink.spec import ModelSpec
from test_hotplug_resources import joining_model


@pytest.mark.parametrize('fail', [False, True])
def test_restored_graph_runs_during_local_frame_before_handshake(monkeypatch, fail):
  events = []
  m = joining_model(monkeypatch)
  m.warp = None
  m.phase_enabled = m.small.isolated_runtime = True
  pending = Future()
  pending.set_result((b'warp', 1.))
  m.preparation = NS(future=pending, cache_status='hit')
  monkeypatch.setattr(model, 'ClientConnection', lambda: events.append('connect') or NS(future=Future()))
  monkeypatch.setattr(px, 'V8', True)

  prime = Future()
  m.prime_frames = object()
  m.prime_pool = NS(submit=lambda fn, *a: fn(*a), shutdown=lambda wait: None)
  monkeypatch.setattr(model, 'prime_restored_warp', lambda *a: events.append('prime') or prime)
  for _ in range(5):
    assert m.run({}, {}, {}, False) == 'local'
  assert m.small_runs == 8 and events == ['prime']
  assert m.warp is None and m.frame == 0 and m.reset and m.client is None and not m.active
  m.join_allowed = False
  if fail:
    prime.set_exception(ValueError('cold dispatch failed'))
  else:
    prime.set_result((object(), object(), (21., 2.)))
  assert m.run({}, {}, {}, False) == 'local' and 'connect' not in events
  assert m.priming is None
  if fail:
    assert m.warp is None and m.primed_noo is None and m.refresh_warp_cache and m.next_join > 0
    return
  assert m.primed_noo is not None and m.prime_frames is m.prime_pool is None
  m.join_allowed = True
  assert m.run({}, {}, {}, False) == 'local'
  assert events == ['prime', 'connect']


def test_prime_worker_finishes_before_handoff(monkeypatch):
  import threading
  release = threading.Event()
  monkeypatch.setattr(model.os, 'sched_setscheduler', lambda *a: None, raising=False)
  monkeypatch.setattr(model.os, 'sched_setaffinity', lambda *a: None, raising=False)
  monkeypatch.setattr(model.os, 'sched_param', lambda n: n, raising=False)
  monkeypatch.setattr(model.os, 'SCHED_OTHER', 0, raising=False)
  monkeypatch.setattr(px, 'V8', True)
  frames = object()
  warp = NS(prime=lambda data: (data is frames and release.wait(2), 4.))
  monkeypatch.setattr(model, 'Warp', lambda *a, **kw: warp)
  pool = ThreadPoolExecutor(max_workers=1)
  pool.submit(model._prime_worker_init).result()
  future = pool.submit(model.prime_restored_warp, (1344, 760), b'warp', object(), frames)
  assert not future.done()
  release.set()
  result, navigation, timings = future.result(timeout=3)
  pool.shutdown()
  assert result is warp and navigation.motion is None and timings == (True, 4.)


@pytest.mark.parametrize('stale', [False, True])
def test_pre_ipc_synthetic_history_is_wiped(monkeypatch, stale):
  spec = ModelSpec.from_dict(catalog.model_spec('springbock-noo-v8'))
  monkeypatch.setattr(px, 'V8', True)
  monkeypatch.setattr(px, 'WIRE', px.PIXELS.stop)
  calls = []

  def infer(image, packed, frame, reset):
    calls.append((frame, reset))
    sample = packed[spec.packed_nelem:]
    assert not image.any() and not sample[px.MOTION:].any()
    answer = np.zeros(px.REPLY, np.float32)
    if frame == 36:
      assert not packed.any()
      answer[-1] = int(stale)
    else:
      assert sample[0] == 2 and sample[px.HEADER] == 1
      if frame >= 30:
        answer[px.PREFIX] = 2
    return answer

  client = NS(spec=spec, infer=infer)
  if stale:
    with pytest.raises(ValueError, match='clear'):
      warm_parallax(client)
  else:
    assert warm_parallax(client) == {'frames': 36, 'predictions': 6, 'reset': True}
  assert calls == [(i, i in (0, 36)) for i in range(37)]
