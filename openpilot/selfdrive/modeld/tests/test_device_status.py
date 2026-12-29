import threading
import time

from openpilot.selfdrive.modeld.device_status import DeviceStatus


def test_poll_is_off_frame_thread_coalesces_and_recovers():
  started, release = threading.Event(), threading.Event()
  calls, writes = [], []

  class Writer:
    def put_bool_nonblocking(self, key, value):
      writes.append((key, value))

  def probe():
    calls.append(threading.current_thread())
    if len(calls) == 1:
      started.set()
      release.wait(3)
      raise OSError("temporary disconnect")
    return True

  status = DeviceStatus(Writer, probe, lambda: 'ready')
  status.request()
  try:
    assert started.wait(2)
    for _ in range(20):
      status.request()
    assert calls == [status.worker] and not writes
  finally:
    release.set()
  deadline = time.monotonic() + 3
  while not status.sample[0] and time.monotonic() < deadline:
    time.sleep(.01)
  assert status.sample[0] == status.sample[-1] == 1
  assert calls == [status.worker] * 2
  assert writes == [('UsbGpuPresent', True), ('UsbGpuHardwareSeen', True), ('UsbGpuCompiled', True)]
