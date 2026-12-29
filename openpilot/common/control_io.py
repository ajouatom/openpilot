"""One normal-priority I/O scheduler per control process.

All registrations precede start(). A producer publishes a complete tuple by
reference. Consumers never wait, perform a retry, or run a missed I/O job.
"""
from collections import deque
import os
import threading
import time


class ControlIO:
  def __init__(self, clock=time.monotonic):
    self.clock = clock
    self.jobs = []
    self.errors = 0
    self.last_report = -float("inf")
    self.stop = threading.Event()
    self.thread = None

  def every(self, callback, interval=0.):
    assert self.thread is None
    self.jobs.append([callback, interval, 0.])

  def watch(self, read, interval=0.):
    sample = Sample(self.clock, read)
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

  def start(self, period=.01):
    assert self.thread is None
    self.thread = threading.Thread(target=self._run, args=(period,), name='control-io', daemon=True)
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
    if self.thread is not None:
      self.thread.join(timeout=.1)


class Sample:
  def __init__(self, clock, read):
    self.clock, self.read = clock, read
    self.latest = None

  def refresh(self):
    started = self.clock()
    try:
      self.latest = (started, self.read())
    except Exception:
      self.latest = None
      raise

  def get(self, max_age, default=None):
    item = self.latest
    # Include time spent reading. Never extend a producer's own TTL here.
    if item is not None and 0 <= self.clock() - item[0] <= max_age:
      return item[1]
    return default


class Tuning:
  """Refresh a fixed group of numeric settings together, outside the loop."""
  def __init__(self, io, params, *, ints=(), floats=(), bools=(), interval=.1):
    self.source = params
    self.fields = [(kind, key) for kind, keys in (('get_int', ints), ('get_float', floats), ('get_bool', bools))
                   for key in keys]
    self.refresh()
    self.begin_frame()
    io.every(self.refresh, interval)

  def refresh(self):
    self.latest = {(kind, key): getattr(self.source, kind)(key) for kind, key in self.fields}

  def begin_frame(self):
    self.values = self.latest

  def __getattr__(self, name):
    # Writes, readback and non-tuning keys retain the original Params contract.
    return getattr(self.source, name)

  def get_int(self, key):
    return self.values['get_int', key] if ('get_int', key) in self.values else self.source.get_int(key)

  def get_float(self, key):
    return self.values['get_float', key] if ('get_float', key) in self.values else self.source.get_float(key)

  def get_bool(self, key):
    return self.values['get_bool', key] if ('get_bool', key) in self.values else self.source.get_bool(key)
