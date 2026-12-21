import io
import os
import time
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.runtime_diagnostics import RuntimeDiagnostics
from openpilot.selfdrive.modeld.egpu_frame import WorkerDiagnostics, bridge
from openpilot.selfdrive.modeld.egpu_output_recovery import OutputRecovery, RepeatedInvalidModelOutput
from openpilot.selfdrive.modeld.output_validation import NonFiniteModelOutput, validate_compiled_output
from openpilot.selfdrive.modeld.precompiled_worker import serve


@pytest.mark.parametrize('dtype', [np.float16, np.float32, np.float64])
def test_output_contract(dtype):
  if os.environ.get('USBGPU_FRAME_BRIDGE'):
    assert bridge is not None
  values = np.zeros(18452, dtype)
  values[0] = np.finfo(dtype).max
  validate_compiled_output(values, values.size)
  with pytest.raises(ValueError, match='count=18452'):
    validate_compiled_output(values, values.size + 1)
  values[[0, 2, -1]] = [np.nan, np.inf, -np.inf]
  with pytest.raises(NonFiniteModelOutput, match=r'nan=1, posinf=1, neginf=1, first_bad_indices=\[0, 2, 18451\]'):
    validate_compiled_output(values, values.size)
  with pytest.raises(NonFiniteModelOutput):
    validate_compiled_output(values[::2], values.size // 2)


def test_worker_summary_matches_reference_across_schema_changes():
  for cls in (RuntimeDiagnostics, WorkerDiagnostics):
    reports = []
    timing = cls('worker', lambda *a, **kw: reports.append(kw['metrics']), interval=3600)
    timing.record(a=-3., b=np.nan)
    timing.record(a=-1., b=5.)
    timing.interval = 0
    timing.record(b=3., a=np.inf)
    timing.record(c=1.)
    assert reports == [
      {'a': {'mean': -2., 'max': -1., 'count': 2}, 'b': {'mean': 4., 'max': 5., 'count': 2}},
      {'c': {'mean': 1., 'max': 1., 'count': 1}},
    ]


def test_worker_hold_and_reset_do_not_publish_stale_results():
  events = []
  results = iter([1., np.nan, 2., np.nan])
  runtime = SimpleNamespace(run=lambda: np.array([next(results)], np.float32),
                            init_recovery_state=lambda: None, save_recovery_state=lambda: events.append('save'),
                            restore_recovery_state=lambda: events.append('restore'), reset_state=lambda: events.append('reset'))
  recovery = OutputRecovery(runtime, 1, lambda *a, **kw: None, clock=lambda: 1.)
  progress = SimpleNamespace(frame=0, mark=lambda stage: None)
  output, control = np.zeros(1, np.float32), io.BytesIO()
  diagnostics = WorkerDiagnostics('worker', lambda *a, **kw: None)

  def run(commands):
    serve(io.BytesIO(commands), control, progress, output,
          lambda: (recovery.run(), time.monotonic(), {}), recovery.reset, diagnostics, {})

  run(b'rr')
  assert control.getvalue() == b'1\n0\n' and output[0] == 1.
  run(b'rz')
  assert control.getvalue() == b'1\n0\n1\nZ\n' and output[0] == 2.
  with pytest.raises(NonFiniteModelOutput):
    run(b'r')
  assert events == ['save', 'restore', 'save', 'reset']
  assert control.getvalue() == b'1\n0\n1\nZ\n' and output[0] == 2.


def test_repeated_invalid_output_stops_recovery():
  runtime = SimpleNamespace(init_recovery_state=lambda: None, restore_recovery_state=lambda: None,
                            run=lambda: np.array([np.inf], np.float32))
  recovery = OutputRecovery(runtime, 1, lambda *a, **kw: None, clock=lambda: 0.1)
  recovery.last_good = 0.
  assert recovery.run() is None
  with pytest.raises(RepeatedInvalidModelOutput):
    recovery.run()
