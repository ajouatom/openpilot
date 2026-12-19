"""엔진 교체 전에 이전 엔진 참조와 힙을 놓는지 검사한다. GPU 시험은 아니다."""
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import weakref

import pytest

from server_test_support import session as S


class Engine:
  def close(self): pass


def host(monkeypatch, events):
  h = S.EngineHost.__new__(S.EngineHost)
  h.lock, h.loaded, h.job, h.session = threading.Lock(), None, None, None
  h.cache = NS(remember_loaded=lambda *args: None, prune=lambda protect: events.append('prune'),
               sweep_temp=lambda: None)
  for name in ('_progress', '_write_spec', 'emit'):
    setattr(h, name, lambda *args, **kwargs: None)
  h.snapshot = dict
  h._build = lambda *args: events.append('build')
  monkeypatch.setattr(S, '_release_memory', lambda: events.append('release'))
  return h


def test_next_job_unloads_the_last_reference_before_loading(monkeypatch):
  events, refs = [], []
  h = host(monkeypatch, events)
  spec = NS(to_dict=dict)

  def load(path):
    if refs:
      events.append('old engine alive' if refs[-1]() else 'old engine gone')
    engine = Engine()
    refs.append(weakref.ref(engine))
    return engine
  h._load_engine = load
  h._warm = lambda engine, spec: S.Loaded('a' * 64, spec, engine, None, {})

  def run():
    req = S.Request('a' * 64, 1, 4)
    h._run(S.Job(req.sha256, load_only=True), req, NS(path='plan'), Path('onnx'), spec)

  # The finishing job starts the next one from its own frame (_serve_pending).
  h.session = NS(engine_update=lambda: None)
  pending = [run]
  h._serve_pending = lambda job, session: pending and pending.pop()()
  run()
  assert events == ['release', 'old engine gone']
  assert h.loaded.engine is refs[-1]()


def test_build_memory_is_released_before_the_new_engine_loads(monkeypatch):
  events = []
  h = host(monkeypatch, events)
  entry = NS(path='plan')
  h._build_job(S.Request('b' * 64, 1, 4), entry, Path('onnx'), NS(to_dict=dict))
  assert events == ['build', 'release', 'prune']


def test_release_memory_is_safe_without_glibc(monkeypatch):
  def missing(name):
    raise OSError
  monkeypatch.setattr(S.ctypes, 'CDLL', missing)
  S._release_memory()


@pytest.mark.parametrize('stage', ['build', 'warm'])
def test_failed_job_releases_memory_before_serving_pending(monkeypatch, stage):
  events = []
  h = host(monkeypatch, events)
  h.session = NS(engine_update=lambda: None)
  h._serve_pending = lambda job, session: events.append(job.state)
  h._load_engine = lambda path: NS(close=lambda: events.append('close'))

  def fail(*args):
    raise RuntimeError('synthetic failure')

  setattr(h, '_' + stage, fail)
  req = S.Request('a' * 64, 1, 4)
  h._run(S.Job(req.sha256, load_only=stage == 'warm'), req, NS(path='plan'), Path('onnx'), NS(to_dict=dict))
  assert events == (['close'] if stage == 'warm' else []) + ['release', 'failed']


@pytest.mark.parametrize('backend', ['trt', 'other'])
def test_only_trt_hello_adds_prunable_count(backend):
  replies = []
  cache = NS(inventory=lambda: ['visible'], artifact_count=lambda: 3)
  h = NS(cache=cache, backend=NS(describe=lambda: {'backend': backend, 'runtime_version': 'fixture'}),
         status=lambda *args: {'state': 'ready'}, loaded_sha=lambda: None, telemetry=NS(read=dict), sleep_after=0)
  session = S.Session(None, h)
  session._block_codec_available = lambda: False
  session._send_json = lambda kind, seq, response: replies.append(response)
  session.on_hello(NS(seq=1))
  response, = replies
  assert response['cached_models'] == ['visible']
  if backend == 'trt':
    assert response['cached_artifact_count'] == 3
    assert response['trt_version'] == 'fixture'
  else:
    assert 'cached_artifact_count' not in response
    assert 'trt_version' not in response
