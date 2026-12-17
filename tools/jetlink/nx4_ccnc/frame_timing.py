"""Optional NX4 Jetlink timing. Never retain a packet, image or model tensor."""
import json
import os
import queue
import stat
import threading
import time
from collections import deque
from pathlib import Path

# CLOCK_MONOTONIC on Linux. No wall-clock assumptions across devices.
now = time.monotonic_ns
_local = threading.local()


def _schedstats():
  try:
    return Path('/proc/sys/kernel/sched_schedstats').read_text().strip() == '1'
  except OSError:
    return False


_enabled = _schedstats()


def _wait():
  if not _enabled:
    return None
  try:
    with open('/proc/thread-self/schedstat', 'rb') as f:
      return int(f.read(128).split()[1])
  except (OSError, ValueError, IndexError):
    return None


class Recorder:
  """One bounded, nonblocking producer and a background tmpfs writer."""
  def __init__(self, path, limit=12 << 20):
    self.path = Path(path)
    self.limit = limit
    self.pending = queue.Queue(maxsize=64)
    self.dropped = 0

  def emit(self, row):
    try:
      row['dropped'] = self.dropped
      self.pending.put_nowait(row)
    except Exception:
      self.dropped += 1

  def _append(self, row):
    line = json.dumps(row, separators=(',', ':'), allow_nan=False).encode() + b'\n'
    flags = os.O_CREAT | os.O_APPEND | os.O_WRONLY | os.O_NOFOLLOW | os.O_NONBLOCK
    for _ in range(2):
      fd = os.open(self.path, flags, 0o600)
      try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_nlink != 1:
          raise OSError('unsafe log destination')
        if info.st_size + len(line) <= self.limit:
          if os.write(fd, line) != len(line):
            raise OSError('short diagnostic write')
          return
      finally:
        os.close(fd)
      os.replace(self.path, str(self.path) + '.1')

  def run(self):
    while True:
      row = self.pending.get()
      try:
        self._append(row)
      except Exception:
        self.dropped += 1
        time.sleep(1)


def _start():
  if os.environ.get('JETLINK_TIMING', '1') == '0':
    return None
  try:
    rec = Recorder('/dev/shm/jetlink-timing-%d.jsonl' % os.geteuid())
    threading.Thread(name='jetlink-timing', target=rec.run, daemon=True).start()
    return rec
  except Exception:
    return None


_writer = _start()


class Reception:
  """Per transport. The reader publishes timing before making a message visible."""
  def __init__(self):
    self.rows = deque(maxlen=8)
    self.first = self.last = self.submitted = self.entered = None
    self.count = 0

  def start(self):
    try:
      self.cpu = time.thread_time_ns()
      self.wait = _wait()
      self.entered = now()
    except Exception:
      self.entered = None

  def read(self, fn, dest, timeout):
    try:
      stamp = now()
    except Exception:
      stamp = None
    # The actual transport call must run once and propagate its own error.
    n = fn(dest, timeout)
    if n:
      try:
        self.last = now()
        if self.count == 0:
          self.submitted, self.first = stamp, self.last
      except Exception:
        self.last = None
      self.count += 1
    return n

  def finish(self, seq, infer):
    try:
      if not infer:
        return
      row = {'rx_done_ns': now(), 'rx_reads': self.count}
      if self.first is not None:
        row.update(rx_submit_ns=self.submitted, rx_first_ns=self.first, rx_last_ns=self.last)
      if self.entered is not None:
        row.update(rx_start_ns=self.entered, rx_cpu_ns=time.thread_time_ns() - self.cpu)
        wait = _wait()
        if wait is not None and self.wait is not None and wait >= self.wait:
          row['rx_wait_ns'] = wait - self.wait
      self.rows.append((seq, row))
    except Exception:
      pass
    finally:
      self.first = self.last = self.submitted = self.entered = None
      self.count = 0

  def take(self, seq):
    while self.rows:
      key, row = self.rows.popleft()
      if key == seq:
        return row
    return {}


def begin(transport, seq):
  _local.row = None
  if _writer is None:
    return
  try:
    rx = getattr(transport, 'timing_rx', None)
    row = rx.take(seq) if rx is not None else {}
    row.update(wire_seq=seq, dispatch_ns=now())
    _local.cpu = time.thread_time_ns()
    _local.wait = _wait()
    _local.row = row
  except Exception:
    pass


def mark(key):
  row = getattr(_local, 'row', None)
  if row is not None:
    try:
      row[key] = now()
    except Exception:
      pass


def identify(frame):
  if getattr(_local, 'row', None) is not None:
    _local.row['frame_id'] = frame


def finish():
  row = getattr(_local, 'row', None)
  _local.row = None
  try:
    if row is not None and 'frame_id' in row:
      row['thread_cpu_ns'] = time.thread_time_ns() - _local.cpu
      wait = _wait()
      if _local.wait is not None and wait is not None and wait >= _local.wait:
        row['runqueue_wait_ns'] = wait - _local.wait
      _writer.emit(row)
  except Exception:
    pass


class DeviceTimer:
  """CUDA stream span including copies, never add a synchronization."""
  def __init__(self, cuda):
    self.cuda = cuda
    self.events = []
    self.active = False
    if _writer is None or os.environ.get('JETLINK_TIMING_CUDA', '1') == '0':
      return
    try:
      for _ in range(2):
        self.events.append(cuda.check(cuda._rt.cudaEventCreateWithFlags(0)))
    except Exception:
      self.close()

  def record(self, stream, index):
    self.active = False
    if not self.events or getattr(_local, 'row', None) is None:
      return
    try:
      self.cuda.event_record(self.events[index], stream)
      self.active = True
    except Exception:
      self.close()

  def elapsed(self):
    if not self.active:
      return
    self.active = False
    try:
      # With device feedback the reply may precede the final copy.
      # A not-ready result leaves the CUDA sample absent for this frame.
      rt = self.cuda._rt
      if rt.cudaEventQuery(self.events[1])[0] == self.cuda.cudaSuccess:
        _local.row['cuda_elapsed_us'] = round(1000 * self.cuda.check(rt.cudaEventElapsedTime(*self.events)), 2)
    except Exception:
      self.close()

  def close(self):
    self.active = False
    while self.events:
      try:
        self.cuda.event_destroy(self.events.pop())
      except Exception:
        pass
