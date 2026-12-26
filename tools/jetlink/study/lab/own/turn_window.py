"""Private, bounded buffers for post-reply observation only."""
from collections import deque
import json
import os
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time


class Journal:
  """Flush each complete forecast outside both inference loops."""
  def __init__(self, root):
    self.root = Path(root)
    self.queue = Queue(maxsize=32)
    self.saved = self.failed = self.full = 0
    self.error = ''
    self.done = threading.Event()
    self.thread = threading.Thread(target=self._run, name='n0-journal', daemon=True)
    self.thread.start()

  def add(self, row):
    try:
      self.queue.put_nowait(row)
    except Full:
      self.full += 1

  def close(self):
    self.done.set()
    self.thread.join(1.)

  def _run(self):
    while not self.done.is_set() or not self.queue.empty():
      try:
        item = self.queue.get(timeout=.2)
      except Empty:
        continue
      try:
        self._append(json.dumps(item, allow_nan=False, separators=(',', ':')).encode()+b'\n')
        self.saved += 1
      except (OSError, ValueError, TypeError) as exc:
        self.error = str(exc)[:120]
        self.failed += 1
      finally:
        self.queue.task_done()

  def _append(self, data):
    self.root.mkdir(mode=0o700, exist_ok=True)
    fs = os.statvfs(self.root)
    if fs.f_bavail * fs.f_frsize < 1<<30:
      raise OSError('less than 1 GiB free')
    # Never append to the legacy file. Preserve a damaged tail separately.
    path = self.root/'turns-v2.jsonl'
    if path.exists() and path.stat().st_size >= 8<<20:
      path.replace(self.root/'turns-v2.previous.jsonl')
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_APPEND | os.O_NOFOLLOW, 0o600)
    try:
      n = os.fstat(fd).st_size
      if n and os.pread(fd, 1, n-1) != b'\n':
        tail = os.pread(fd, min(8192,n), max(0,n-8192))
        keep = tail.rfind(b'\n')+1
        if not keep and n>len(tail):
          raise ValueError('unexpected journal format')
        with (self.root/('partial-%s.bin' % time.time_ns())).open('xb') as fp:
          fp.write(tail[keep:])
          fp.flush()
          os.fsync(fp.fileno())
        os.ftruncate(fd,n-len(tail)+keep)
      if os.write(fd,data) != len(data):
        raise OSError('short journal write')
      os.fdatasync(fd)
    finally:
      os.close(fd)


class Turns:
  # Two seconds of lead-in plus the head's 30-frame warm-up.
  PRE = 70
  LIMIT = 220
  MAX_ROWS = 420

  def __init__(self):
    self.history = deque(maxlen=self.PRE)
    self.pending = deque()
    self.started = None
    self.current = None
    self.last = None
    self.count = self.straight = self.stable = 0
    self.events = self.gaps = self.evicted = self.baselines = 0

  def clear(self):
    self.history.clear()
    self.pending.clear()
    self.current = self.last = self.started = None
    self.count = self.straight = self.stable = 0

  def _start(self, phase):
    self.events += 1
    self.current = [(r,'before') for r in self.history]
    self.current[-1] = (self.history[-1],phase)

  def _finish(self):
    if self.current and self.current is not self.started and len(self.current)>30:
      self.pending.append((self.events,self.current))
    self.current = self.started = None
    self.count = self.straight = self.stable = 0

  def add(self, row, testing, busy, remaining):
    i,t,v,k,flags = row[:5]
    if self.last and (i!=self.last[0]+1 or not 0<t-self.last[1]<85000000):
      self.gaps += 1
      self._finish()
      self.history.clear()
    self.last = i,t
    if testing and busy:return
    self.history.append(row)
    if testing:
      if len(self.history)==64 and not busy and not self.pending:
        self.pending.append((0,[(r,'park') for r in self.history]))
        self.history.clear()
      return
    # Curvature is the measured vehicle-model value, never a shadow prediction.
    a = abs(k)
    active = v>=.6 and (a>=.016 or a*v>=.105 or (flags&3 and a>=.008))
    centered = a<=.006 and a*v<=.055
    self.count = self.count+1 if active else 0
    if self.current is None:
      self.straight += 1
      if self.count>=2:
        self._start('entry')
      elif not busy and not self.pending and self.straight>=1200 and len(self.history)>=40:
        self.pending.append((0,[(r,'straight') for r in list(self.history)[-40:]]))
        self.baselines += 1
        self.straight = 0
    else:
      self.stable = self.stable+1 if centered and v>.3 else 0
      self.current.append((row,'turn' if active else 'return'))
      if self.stable>=16 or len(self.current)>=self.LIMIT:
        continuing = self.stable<16
        self._finish()
        if continuing:
          self.current = [(r,'history') for r in list(self.history)[-30:]]
          self.events += 1
    # Account for the current GPU job, including images waiting for warm-up.
    while self.pending and (remaining+(0 if self.started is self.current else len(self.current or ()))+sum(len(x[1]) for x in self.pending)>self.MAX_ROWS):
      # Discard the weakest queued arc first. Keep the remaining events in time order.
      def merit(job):
        _,rows=job
        return sum(min(0.65, abs(r[3])*r[2]) for r,tag in rows if tag in ('turn','entry'))
      del self.pending[min(range(len(self.pending)),key=lambda i: merit(self.pending[i]))]
      self.evicted += 1
