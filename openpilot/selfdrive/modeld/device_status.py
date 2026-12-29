"""Keep USB enumeration and cached-model filesystem checks off the model thread."""
import os
import threading
import time


class DeviceStatus:
  def __init__(self, factory, present, compiled):
    self.factory = factory
    self.present = present
    self.compiled = compiled
    self.pending = threading.Event()
    self.sample = (0, 0., 0., 0., 0)
    self.worker = threading.Thread(name="model-status", target=self._run, daemon=True)
    try:
      self.worker.start()
    except RuntimeError:
      self.sample = (0, 0., 0., 0., 1)

  def request(self):
    self.pending.set()

  def _run(self):
    # A thread created by modeld can inherit its FIFO priority and CPU mask.
    try:
      if hasattr(os, 'SCHED_OTHER'):
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    except (OSError, AttributeError):
      self.sample = (0, 0., 0., 0., 1)
      return
    writer = None
    count = errors = 0
    while True:
      self.pending.wait()
      self.pending.clear()
      try:
        start = time.monotonic()
        if writer is None:
          writer = self.factory()
        plugged = self.present()
        mid = time.monotonic()
        built = self.compiled() is not None
        checked = time.monotonic()
        writer.put_bool_nonblocking("UsbGpuPresent", plugged)
        if plugged:
          writer.put_bool_nonblocking("UsbGpuHardwareSeen", True)
        writer.put_bool_nonblocking("UsbGpuCompiled", built)
        count += 1
        self.sample = (count, (mid - start) * 1000, (checked - mid) * 1000,
                       (time.monotonic() - start) * 1000, errors)
      except Exception:
        errors += 1
        self.sample = (*self.sample[:4], errors)
