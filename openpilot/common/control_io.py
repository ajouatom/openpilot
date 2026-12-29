"""Normal-priority I/O scheduling by latency class.

All registrations precede start(). A producer publishes a complete tuple by
reference. Consumers never wait, perform a retry, or run a missed I/O job.
"""
from collections import deque
import os
from pathlib import Path
import sys
import threading
import time


class ControlIO:
  def __init__(self, clock=time.monotonic, *, split=False):
    # Only native Kick needs its lease renewal isolated from slow storage.
    self._background = ControlIO(clock) if split else None
    self.clock = clock
    self.jobs = []
    self.errors = 0
    self.last_report = -float("inf")
    self.stop = threading.Event()
    self.thread = None

  @property
  def background(self):
    return self._background or self

  def every(self, callback, interval=0.):
    assert self.thread is None
    self.jobs.append([callback, interval, 0.])

  def watch(self, read, interval=0., *, changes=()):
    sample = Sample(self.clock, read, changes)
    self.every(sample.refresh, interval)
    return sample

  def writer(self, write):
    # Only for replaceable state, never for button edges or ordered operations.
    pending = deque(maxlen=1)

    def flush():
      if pending:
        write(pending.popleft())

    self.every(flush)
    return pending.append

  def service(self):
    for job in self.jobs:
      now = self.clock()
      if now < job[2]:
        continue
      job[2] = now + job[1]
      error = None
      try:
        job[0]()
      except Exception as exc:
        # A broken endpoint must not stop lease renewal or the other readers.
        self.errors += 1
        error = type(exc).__name__
      elapsed = self.clock() - now
      if self.thread is not None and (error or elapsed >= .01) and now - self.last_report >= 5.:
        self.last_report = now
        try:
          from openpilot.common.swaglog import cloudlog
          callback = job[0]
          if isinstance(getattr(callback, '__self__', None), Sample):
            callback = callback.__self__.read
          cloudlog.event('controlIO', job=callback.__qualname__, duration_ms=round(elapsed * 1000, 2),
                         error=error, errors=self.errors)
        except Exception:
          pass

  def start(self, period=.01, *, name='control-io'):
    assert self.thread is None
    if self._background is not None:
      self._background.start(period, name='settings-io')
    self.thread = threading.Thread(target=self._run, args=(period,), name=name, daemon=True)
    self.thread.start()

  def _run(self, period):
    if hasattr(os, 'sched_setscheduler'):
      os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    while not self.stop.is_set():
      start = self.clock()
      self.service()
      self.stop.wait(max(.001, period - (self.clock() - start)))

  def close(self):
    self.stop.set()
    if self._background is not None:
      self._background.close()
    if self.thread is not None:
      self.thread.join(timeout=.1)


class Sample:
  def __init__(self, clock, read, changes):
    from openpilot.common.command_revision import CommandRevision
    self.clock, self.read = clock, read
    self.revision = CommandRevision(*changes) if changes else None
    self.latest = None

  def refresh(self):
    started = self.clock()
    try:
      revision = self.revision.current() if self.revision else 0
      if revision is not None:
        self.latest = (started, self.read(), revision)
    except Exception:
      self.latest = None
      raise

  def current(self, item):
    return self.revision is None or item[2] == self.revision.current()

  def snapshot(self, max_age):
    item = self.latest
    # Include time spent reading. Never extend a producer's own TTL here.
    if item is not None and 0 <= self.clock() - item[0] <= max_age and self.current(item):
      return item
    return None

  def get(self, max_age, default=None):
    item = self.snapshot(max_age)
    return item[1] if item is not None else default


class Tuning:
  """Refresh a fixed group of numeric settings together, outside the loop."""
  def __init__(self, io, params, *, ints=(), floats=(), bools=(), live=(), live_ints=(), interval=.1):
    self.source = params
    self.fields = [(kind, key) for kind, keys in (('get_int', ints), ('get_float', floats), ('get_bool', bools))
                   for key in keys]
    # Never hold an old permission across a Params change. Only accept a
    # snapshot covered by a functioning directory watch, otherwise read through.
    self.live_keys = frozenset((*live, *live_ints))
    self.live = None
    if self.live_keys and sys.platform == 'linux' and hasattr(params, 'get_param_path'):
      paths = tuple(Path(params.get_param_path(key)) for key in self.live_keys)

      def sample():
        return {**{key: params.get_bool(key) for key in live}, **{key: params.get_int(key) for key in live_ints}}

      self.live = io.background.watch(sample, .05, changes=paths)
      self.live.refresh()
    self.refresh()
    self.begin_frame()
    if self.fields:
      io.background.every(self.refresh, interval)

  def refresh(self):
    self.latest = {(kind, key): getattr(self.source, kind)(key) for kind, key in self.fields}

  def begin_frame(self):
    self.values = self.latest

  def __getattr__(self, name):
    # Writes, readback and non-tuning keys retain the original Params contract.
    return getattr(self.source, name)

  def _get(self, kind, key):
    if self.live and key in self.live_keys:
      values = self.live.get(.25)
      if values is not None:
        return values[key]
    return self.values[kind, key] if (kind, key) in self.values else getattr(self.source, kind)(key)

  def get_int(self, key):
    return self._get('get_int', key)

  def get_float(self, key):
    return self._get('get_float', key)

  def get_bool(self, key):
    return self._get('get_bool', key)
