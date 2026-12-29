from types import SimpleNamespace

import pytest

from openpilot.common import runtime_diagnostics as diagnostics
from openpilot.common.utils import MovingAverage


def test_aggregation_is_bounded_and_logs_pre_error_baseline(monkeypatch, tmp_path):
  now = [0.0]
  monkeypatch.setattr(diagnostics.time, 'monotonic', lambda: now[0])
  events = []
  timing = diagnostics.RuntimeDiagnostics('modeld', lambda *a, **kw: events.append(kw))
  timing.sched_path = tmp_path / 'schedstat'
  timing.sched_prev = (1000000, 2000000, 3)
  timing.sched_path.write_text('6000000 11000000 7')
  for i in range(1000):
    timing.record(inference_ms=10 if i < 999 else 100, unavailable=float('nan'))
  assert len(timing.samples) == 1
  assert not events
  now[0] = 1.0
  timing.record(inference_ms=20)
  assert events[0]['metrics']['inference_ms'] == {'mean': 10.1, 'max': 100, 'count': 1001}
  assert events[0]['scheduler'] == {'cpu_ms': 5, 'runqueue_wait_ms': 9, 'timeslices': 4}
  assert timing.samples == {}
  now[0] = 2.0
  timing.record(inference_ms=12)
  assert events[1]['metrics']['inference_ms']['max'] == 12


def test_missing_schedstat_and_logging_failure_do_not_stop_inference(monkeypatch, tmp_path):
  now = [0.0]
  monkeypatch.setattr(diagnostics.time, 'monotonic', lambda: now[0])
  def fail(*args, **kwargs):
    assert kwargs['scheduler'] == {}
    raise OSError('log transport unavailable')
  timing = diagnostics.RuntimeDiagnostics('worker', fail)
  timing.sched_path = tmp_path / 'missing'
  now[0] = 1.0
  timing.record(work_ms=40)
  assert timing.frames == 0
  assert timing.samples == {}


def test_peak_keeps_one_actual_frame_not_unrelated_phase_maxima(monkeypatch):
  now = [0.]
  monkeypatch.setattr(diagnostics.time, 'monotonic', lambda: now[0])
  events = []
  timing = diagnostics.RuntimeDiagnostics('jetlinkd', lambda *a, **kw: events.append(kw), peak_metric='exchange')
  context = {'frame_id': 1}
  timing.record(context, exchange=45., send=5., server=25.)
  context['frame_id'] = 2
  timing.record(context, exchange=40., send=10., server=28.)
  timing.record({'frame_id': 3}, exchange=float('nan'), send=99.)
  now[0] = 1.
  timing.record({'frame_id': 4}, exchange=39., send=6., server=26.)
  peak = events[0]['peak_sample']
  assert peak == {'mono_time': 0., 'context': {'frame_id': 1},
                  'metrics': {'exchange': 45., 'send': 5., 'server': 25.}}
  assert events[0]['metrics']['send']['max'] == 99.
  assert timing.peak_sample is None
  now[0] = 2.
  timing.record({'frame_id': 5}, exchange=30., send=4., server=24.)
  assert events[1]['peak_sample']['context']['frame_id'] == 5


def test_communication_snapshot_distinguishes_ignored_service_and_real_low_rate(monkeypatch):
  monkeypatch.setattr(diagnostics.time, 'monotonic', lambda: 10.0)
  average = MovingAverage(20)
  for _ in range(20):
    average.add_value(1 / 15)
  empty = MovingAverage(20)
  names = ['driverAssistance', 'driverMonitoringState']
  sm = SimpleNamespace(
    freq_tracker={name: SimpleNamespace(avg_dt=avg, recent_avg_dt=avg, min_freq=16, max_freq=24)
                  for name, avg in zip(names, [average, empty], strict=True)},
    recv_time=dict.fromkeys(names, 9.9), seen=dict(zip(names, [True, False], strict=True)),
    valid=dict.fromkeys(names, True), alive=dict.fromkeys(names, True), freq_ok=dict.fromkeys(names, False),
    ignore_alive=['driverMonitoringState'], ignore_valid=['driverMonitoringState'], ignore_average_freq=[],
  )
  snapshot = diagnostics.communication_snapshot(sm, names + ['notSubscribed'])
  assert snapshot['driverAssistance']['avg_hz'] == pytest.approx(15)
  assert snapshot['driverAssistance']['recv_age_ms'] == pytest.approx(100)
  assert not snapshot['driverAssistance']['ignore_freq']
  assert snapshot['driverMonitoringState']['ignore_freq']
  assert snapshot['driverMonitoringState']['avg_hz'] is None
  assert snapshot['driverMonitoringState']['recv_age_ms'] is None
  assert 'notSubscribed' not in snapshot


def test_apply_peak_is_not_lost_when_another_frame_has_the_slowest_state_tail(monkeypatch):
  now = [0.]
  monkeypatch.setattr(diagnostics.time, 'monotonic', lambda: now[0])
  events = []
  timing = diagnostics.RuntimeDiagnostics('card', lambda *a, **kw: events.append(kw),
                                           peak_metric='state_tail_ms', peak_metrics=('apply_ms',))
  timing.record({'frame': 1}, state_tail_ms=70., apply_ms=2., apply_ci_ms=1.)
  timing.record({'frame': 2}, state_tail_ms=1., apply_ms=100., apply_ci_ms=99., apply_ci_cpu_ms=2.)
  now[0] = 1.
  timing.record({'frame': 3}, state_tail_ms=1., apply_ms=3., apply_ci_ms=2.)
  assert events[0]['peak_sample']['context']['frame'] == 1
  peak = events[0]['peak_samples']['apply_ms']
  assert peak['context']['frame'] == 2
  assert peak['metrics']['apply_ci_ms'] == 99.
  assert peak['metrics']['apply_ci_cpu_ms'] == 2.
  assert timing.peak_samples == {}
  now[0] = 2.
  timing.record({'frame': 4}, state_tail_ms=1., apply_ms=2.)
  assert events[1]['peak_samples']['apply_ms']['context']['frame'] == 4


def test_phases_distinguish_blocking_wait_from_cpu_and_reset(monkeypatch):
  wall, cpu = [0], [0]
  monkeypatch.setattr(diagnostics.time, 'monotonic_ns', lambda: wall[0])
  monkeypatch.setattr(diagnostics.time, 'thread_time_ns', lambda: cpu[0])
  timing = diagnostics.PhaseTiming()
  wall[0], cpu[0] = 100_000_000, 2_000_000
  timing.mark('owner')
  wall[0], cpu[0] = 103_000_000, 5_000_000
  timing.mark('controller')
  previous = timing.metrics
  assert previous == {'owner_ms': 100., 'owner_cpu_ms': 2., 'controller_ms': 3., 'controller_cpu_ms': 3.}
  timing.reset()
  assert timing.metrics == {}
  assert previous['owner_ms'] == 100.


def test_card_deferred_reports_preserve_peaks_and_bound_pending_work(monkeypatch):
  from openpilot.common.control_io import ControlIO

  now = [0.]
  monkeypatch.setattr(diagnostics.time, "monotonic", lambda: now[0])
  io = ControlIO(split=True)
  events, reads = [], []
  timing = diagnostics.RuntimeDiagnostics("card", lambda *a, **kw: events.append(kw), peak_metric="work_ms")
  monkeypatch.setattr(timing, "_schedstat", lambda: reads.append(now[0]) or ())
  timing.defer_reports(io.background)
  for i in range(1, 4):
    now[0] = float(i)
    timing.record(work_ms=i, context={"frame": i})
    io.service()  # Kick renewal must never run the logging job
  assert not reads and not events
  timing.record(work_ms=9)
  now[0] += .01
  io.background.service()
  assert reads == [now[0]]
  assert len(events) == 1
  assert events[0]["metrics"]["work_ms"] == {"mean": 3, "max": 3, "count": 1}
  assert events[0]["peak_sample"]["context"] == {"frame": 3}
  assert events[0]["scheduler_sample_delay_ms"] == 10
  assert timing.samples["work_ms"][1] == 9
