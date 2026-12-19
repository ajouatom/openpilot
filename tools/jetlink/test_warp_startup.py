from concurrent.futures import Future
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.modeld.jetlink import model, prepare
from test_hotplug_resources import joining_model


def test_constructor_never_prepares_gpu_or_connects(monkeypatch):
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.modeld.parse_model_outputs', NS(Parser=lambda: None))
  monkeypatch.setitem(sys.modules, 'openpilot.system.hardware', NS(HARDWARE=NS(get_device_type=lambda: 'mici')))
  monkeypatch.setattr(model, 'Warp', lambda *a, **k: pytest.fail('eager GPU preparation'))
  monkeypatch.delenv('JETLINK_WARP_CACHE', raising=False)
  buffers = object()
  monkeypatch.setattr(model, 'make_warp_inputs', lambda: buffers)
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('eager connection'))
  m = model.JoiningModel(NS(), 1344, 760)
  assert m.warp is None and m.preparation is None and m.small_runs == 0
  assert m.warp_inputs is buffers
  assert m.warp_cache_enabled
  monkeypatch.setenv('JETLINK_WARP_CACHE', '0')
  assert not model.JoiningModel(NS(), 1344, 760).warp_cache_enabled


def test_isolated_worker_primes_parent_before_first_local_output(monkeypatch):
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.modeld.parse_model_outputs', NS(Parser=lambda: None))
  monkeypatch.setitem(sys.modules, 'openpilot.system.hardware', NS(HARDWARE=NS(get_device_type=lambda: 'mici')))
  inputs = object()
  calls = []
  monkeypatch.setattr(model, 'make_warp_inputs', lambda: ({}, inputs))
  monkeypatch.setattr(model, 'warm_parent_qcom', lambda *args: calls.append(args))
  monkeypatch.setattr(model, 'WarpPreparation', lambda *a: pytest.fail('early Jetlink compilation'))
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('early Jetlink connection'))
  m = model.JoiningModel(NS(isolated_runtime=True), 1344, 760)
  assert calls == [(1344, 760, inputs)]
  assert m.warp is None and m.preparation is None and m.small_runs == 0
  model.JoiningModel(NS(), 1344, 760)
  assert len(calls) == 1


def test_prepared_warp_never_discovers_default_gpu(monkeypatch):
  class Device:
    @property
    def DEFAULT(self):
      pytest.fail('live model must not probe unrelated GPU backends')
    def __getitem__(self, key):
      assert key == 'QCOM'
      return NS(device='QCOM')
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
  executable, transforms, inputs = object(), object(), object()
  identity = (1344, 760, get_nv12_info(1344, 760)[3], model.SPEC.sha256)
  monkeypatch.setitem(sys.modules, 'tinygrad', NS(Device=Device()))
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.modeld.helpers',
                      NS(load_oob=lambda _: {'identity': identity, 'warp': executable}))
  monkeypatch.setattr(model, 'make_warp_inputs', lambda: pytest.fail('late buffer allocation'))
  warp = model.Warp(1344, 760, prepared=b'captured', input_buffers=(transforms, inputs))
  assert warp.run_warp is executable and warp.transforms is transforms and warp.inputs is inputs


@pytest.mark.parametrize('ready,allowed,outputs', [(False, True, 3), (True, False, 3), (True, True, 0), (True, True, 2)])
def test_preparation_waits_for_internal_outputs_and_ready_peer(monkeypatch, ready, allowed, outputs):
  m = joining_model(monkeypatch)
  m.warp = None
  m.ready, m.join_allowed, m.small_runs = ready, allowed, outputs
  monkeypatch.setattr(model, 'WarpPreparation', lambda *a: pytest.fail('premature preparation'))
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('premature connection'))
  assert m.run({}, {}, {}, False) == 'local'


def test_slow_preparation_keeps_internal_frames_and_gates_connection(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  pending = NS(future=Future(), close=lambda: None)
  starts = []
  def start(*args, use_cache, refresh_cache):
    assert not use_cache and not refresh_cache
    starts.append(args)
    return pending
  monkeypatch.setattr(model, 'WarpPreparation', start)
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('connection before warp ready'))
  for _ in range(100):
    assert m.run({}, {}, {}, False) == 'local'
  assert starts == [(1344, 760)] and m.small_runs == 103


def test_completed_preparation_obeys_current_join_permission(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  future = Future()
  future.set_result((b'validated', 6.8))
  m.preparation = NS(future=future, cache_status='hit')
  m.join_allowed = False
  installed = []
  def install(*args, prepared, input_buffers):
    assert input_buffers is m.warp_inputs
    installed.append(prepared)
    return lambda *a: None
  monkeypatch.setattr(model, 'Warp', install)
  monkeypatch.setattr(model, 'ClientConnection', lambda: NS(future=Future()))
  assert m.run({}, {}, {}, False) == 'local'
  assert not installed and m.connection is None
  m.join_allowed = True
  assert m.run({}, {}, {}, False) == 'local'
  assert installed == [b'validated'] and m.preparation is None and m.connection is not None


def test_disconnect_cancels_preparation_and_keeps_local_model(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  closed = []
  m.preparation = NS(future=Future(), close=lambda: closed.append(True))
  m.ready = False
  assert m.run({}, {}, {}, False) == 'local'
  assert closed == [True] and m.preparation is None and not m.active


@pytest.mark.parametrize('stage', ['worker', 'install'])
def test_failed_preparation_has_bounded_retry_and_never_enters_external_model(monkeypatch, stage):
  m = joining_model(monkeypatch)
  m.warp = None
  future = Future()
  if stage == 'worker':
    future.set_exception(ValueError('GPU unavailable'))
  else:
    future.set_result((b'bad', 1))
    def fail(*a, **k): raise ValueError('invalid executable')
    monkeypatch.setattr(model, 'Warp', fail)
  closed = []
  m.preparation = NS(future=future, cache_status='hit' if stage == 'install' else 'disabled', close=lambda: closed.append(True))
  monkeypatch.setattr(model, 'WarpPreparation', lambda *a: pytest.fail('retry before deadline'))
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('failed preparation must keep local'))
  for _ in range(5):
    assert m.run({}, {}, {}, False) == 'local'
  assert len(closed) == 1 and m.next_join > 0 and m.warp is None and not m.active
  assert m.refresh_warp_cache == (stage == 'install')


@pytest.mark.parametrize('outcome', ['success', 'failure', 'cancel', 'timeout'])
def test_worker_is_bounded_reaped_and_cleans_private_artifacts(monkeypatch, tmp_path, outcome):
  entered, release = threading.Event(), threading.Event()
  calls = []
  class Process:
    returncode = None
    def __init__(self, args, **kwargs):
      assert kwargs['env']['DEV'] == kwargs['env']['WARP_DEV'] == 'QCOM'
      self.target = Path(args[-1])
      calls.append(self.target.parent)
      self.target.write_bytes(b'executable')
      if outcome == 'failure':
        kwargs['stdout'].write(b'compiler failed')
      entered.set()
    def poll(self):
      if self.returncode is None and release.is_set():
        self.returncode = 1 if outcome == 'failure' else 0
      return self.returncode
    def kill(self):
      calls.append('killed')
      self.returncode = -9
    def wait(self):
      calls.append('reaped')
      return self.returncode
  monkeypatch.setattr(prepare.subprocess, 'Popen', Process)
  if hasattr(prepare.os, 'sched_setscheduler'):
    monkeypatch.setattr(prepare.os, 'sched_setscheduler', lambda *a: None)
    monkeypatch.setattr(prepare.os, 'sched_setaffinity', lambda *a: None)
  if outcome == 'timeout':
    monkeypatch.setattr(prepare, 'PREPARE_TIMEOUT', -.1)
  worker = prepare.WarpPreparation(1344, 760)
  assert entered.wait(2)
  try:
    if outcome == 'cancel':
      worker.close()
    elif outcome != 'timeout':
      release.set()
    worker.thread.join(2)
    assert not worker.thread.is_alive() and not calls[0].exists()
    if outcome == 'success':
      assert worker.future.result()[0] == b'executable'
    elif outcome == 'failure':
      with pytest.raises(RuntimeError, match='compiler failed'):
        worker.future.result()
    elif outcome == 'timeout':
      with pytest.raises(TimeoutError):
        worker.future.result()
    else:
      assert worker.future.cancelled()
    if outcome in ('cancel', 'timeout'):
      assert calls[-2:] == ['killed', 'reaped']
  finally:
    release.set()
    worker.close()
    worker.thread.join(2)


def test_parked_prewarm_waits_for_ready_and_join(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  m.ready = False
  m.prewarm_allowed = True
  worker = NS(future=Future(), cache_status='hit')
  calls = []
  def start(*args, **kw):
    calls.append('start')
    return worker
  monkeypatch.setattr(model, 'WarpPreparation', start)
  monkeypatch.setattr(model, 'ClientConnection', lambda: NS(future=Future()))
  monkeypatch.setattr(model, 'Warp', lambda *a, **kw: calls.append('install') or NS())
  m.small_runs = 2
  assert m.run({}, {}, {}, False) == 'local' and not calls
  assert m.run({}, {}, {}, False) == 'local'
  worker.future.set_result((b'ok', 17.0))
  for _ in range(5):
    assert m.run({}, {}, {}, False) == 'local'
  m.ready = True
  m.join_allowed = False
  assert m.run({}, {}, {}, False) == 'local'
  assert calls == ['start'] and m.connection is None
  m.join_allowed = True
  assert m.run({}, {}, {}, False) == 'local'
  assert calls == ['start', 'install'] and m.connection is not None


def test_prewarm_failure_does_not_backoff_join(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  m.ready = False
  m.prewarm_allowed = True
  calls = []
  worker = NS(future=Future(), close=lambda: calls.append('closed'))
  monkeypatch.setattr(model, 'WarpPreparation', lambda *a, **kw: worker)
  worker.future.set_exception(RuntimeError('failed'))
  for _ in range(4):
    assert m.run({}, {}, {}, False) == 'local'
  assert calls == ['closed'] and m.preparation is None and m.next_join == 0
