"""Bounded timing summaries for diagnosing on-road process rate failures."""
import math
import os
from pathlib import Path
import threading
import time


class RuntimeDiagnostics:
  def __init__(self, component, emit, interval=1.0, *, peak_metric=None, peak_metrics=()):
    self.component, self.emit, self.interval = component, emit, interval
    self.peak_metric, self.peak_sample = peak_metric, None
    self.peak_metrics, self.peak_samples = tuple(peak_metrics), {}
    self.started = time.monotonic()
    self.samples = {}
    self.frames = 0
    self.sched_path = Path(f'/proc/self/task/{threading.get_native_id()}/schedstat')
    self.sched_prev = self._schedstat()
    self._submit = None
    try:
      self.schedstats_enabled = Path('/proc/sys/kernel/sched_schedstats').read_text().strip() == '1'
    except OSError:
      self.schedstats_enabled = None

  def _schedstat(self):
    try:
      return tuple(int(v) for v in self.sched_path.read_text().split()[:3])
    except (OSError, ValueError):
      return ()

  def record(self, context=None, **values):
    # No growing history or per-frame logging. One aggregate per second includes
    # healthy periods, so an uploaded segment also contains the pre-error baseline.
    self.frames += 1
    for name, value in values.items():
      if math.isfinite(value):
        sample = self.samples.get(name)
        if sample is None:
          self.samples[name] = [0.0 + value, value, 1]
        else:
          sample[0] += value
          if value > sample[1]:
            sample[1] = value
          sample[2] += 1
    now = time.monotonic()
    if self.peak_metric is not None:
      value = values.get(self.peak_metric, float('nan'))
      if math.isfinite(value) and (self.peak_sample is None or value > self.peak_sample['metrics'][self.peak_metric]):
        # One owned, correlated frame, not independently selected phase maxima.
        self.peak_sample = {'mono_time': now, 'context': dict(context or {}),
                            'metrics': {k: v for k, v in values.items() if math.isfinite(v)}}
    for name in self.peak_metrics:
      value = values.get(name, float('nan'))
      previous = self.peak_samples.get(name)
      if math.isfinite(value) and (previous is None or value > previous['metrics'][name]):
        self.peak_samples[name] = {'mono_time': now, 'context': dict(context or {}),
                                   'metrics': {k: v for k, v in values.items() if math.isfinite(v)}}
    if now - self.started < self.interval:
      return
    seconds, frames = now - self.started, self.frames
    peak = {'peak_sample': self.peak_sample} if self.peak_sample is not None else {}
    if self.peak_samples:
      peak['peak_samples'] = self.peak_samples
    self.peak_samples = {}
    self.peak_sample = None
    samples = self.samples
    self.started, self.frames, self.samples = now, 0, {}
    submit = self._submit or self._report
    submit((now, seconds, frames, samples, dict(context or {}), peak))

  def defer_reports(self, io):
    # Only completed summaries cross threads. A stalled sink retains the
    # newest interval, never a backlog of frames or a mutable live buffer.
    self._submit = io.writer(self._report)

  def _report(self, report):
    now, seconds, frames, samples, context, peak = report
    if self._submit is not None:
      context['scheduler_sample_delay_ms'] = round((time.monotonic() - now) * 1000, 3)
    metrics = {k: {'mean': round(s / n, 3), 'max': round(mx, 3), 'count': n}
               for k, (s, mx, n) in samples.items()}
    sched = self._schedstat()
    scheduler = {}
    if len(sched) == len(self.sched_prev) == 3:
      scheduler = {'cpu_ms': (sched[0] - self.sched_prev[0]) / 1e6,
                   'runqueue_wait_ms': (sched[1] - self.sched_prev[1]) / 1e6,
                   'timeslices': sched[2] - self.sched_prev[2]}
    self.sched_prev = sched
    try:
      self.emit('runtimeTiming', component=self.component, pid=os.getpid(), mono_time=now,
                seconds=round(seconds, 3), frames=frames, metrics=metrics, scheduler=scheduler,
                schedstats_enabled=self.schedstats_enabled, **context, **peak)
    except Exception:
      # A logging failure must not interrupt model inference or control planning.
      pass


class PhaseTiming:
  """One frame's wall/thread-CPU phase durations, without logging or file I/O."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.metrics = {}
    self.wall_ns, self.cpu_ns = time.monotonic_ns(), time.thread_time_ns()

  def mark(self, name):
    wall_ns, cpu_ns = time.monotonic_ns(), time.thread_time_ns()
    self.metrics[f'{name}_ms'] = (wall_ns - self.wall_ns) / 1e6
    self.metrics[f'{name}_cpu_ms'] = (cpu_ns - self.cpu_ns) / 1e6
    self.wall_ns, self.cpu_ns = wall_ns, cpu_ns


def communication_snapshot(sm, services):
  """Capture the receiver's actual frequency filters, including ignored checks."""
  now = time.monotonic()
  result = {}
  for service in services:
    if service not in sm.freq_tracker:
      continue
    tracker = sm.freq_tracker[service]
    def hz(average):
      dt = average.get_average() if average.count else 0
      return round(1.0 / dt, 3) if dt > 0 else None
    result[service] = {
      'avg_hz': hz(tracker.avg_dt), 'recent_hz': hz(tracker.recent_avg_dt),
      'min_hz': tracker.min_freq, 'max_hz': tracker.max_freq,
      'recv_age_ms': round((now - sm.recv_time[service]) * 1000, 3) if sm.seen[service] else None,
      'valid': sm.valid[service], 'alive': sm.alive[service], 'freq_ok': sm.freq_ok[service],
      'ignore_alive': service in sm.ignore_alive, 'ignore_valid': service in sm.ignore_valid,
      'ignore_freq': service in sm.ignore_average_freq or service in sm.ignore_alive,
    }
  return result
