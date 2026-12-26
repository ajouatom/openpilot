"""Optional numerical comparison of delayed wheel forecasts. No control interface."""
from collections import deque
import math
import os
from pathlib import Path
import shutil
import struct
import tempfile
import time

MAIL = Path('/dev/shm/owner-px425-k')
STORE = Path('/opt/carrot-jetlink/cache/owner-mix425')
MSG = struct.Struct('<IQQddd')
COLUMNS = ('frame,eof_ns,published_ns,source_ns,compare_frame,speed,flags,actual_flags,phase,weight,'
           'views_k,personal_k,fixed_k,adaptive_k,fixed_deg,adaptive_deg,actual_deg,skew_ms,'
           'fixed_correction_deg,adaptive_correction_deg,views_ms,arrival_ms,mix_us')


def private(root):
  root.mkdir(mode=0o700, exist_ok=True)
  st = root.stat()
  if root.is_symlink() or st.st_uid != os.getuid() or st.st_mode & 0o077:
    raise OSError('private directory unavailable')


def post(frame, eof, source, k, ms, root=MAIL):
  # Only the worker that received BOTH fresh camera results calls this.
  if not (0 < eof - source <= 85000000 and abs(k) < .5 and 0 <= ms < 150):
    return False
  private(root)
  dest = root / str(frame % 24)
  with tempfile.NamedTemporaryFile('wb', dir=root, delete=False) as fp:
    tmp = Path(fp.name)
    try:
      fp.write(MSG.pack(frame, eof, source, float(k), time.monotonic(), ms))
      fp.close()
      os.replace(tmp, dest)
    finally:
      tmp.unlink(missing_ok=True)
  return True


def correction(history, t, target):
  mag = abs(target)
  if not (6 < mag < 170 and t - history[0][0] >= 200000000):
    return 0.
  direction = math.copysign(1., target)
  deltas = []
  for dt in (50, 100, 200):
    at = t - dt * 1000000
    t0, a0 = history[0]
    for t1, a1 in list(history)[1:]:
      if t1 >= at:
        old = a0 + (a1 - a0) * (at - t0) / (t1 - t0)
        deltas.append(direction * (target - old))
        break
      t0, a0 = t1, a1
  if len(deltas) == 3 and max(deltas) < -.3:
    return direction * max(.6*deltas[1], .3*deltas[2], -2.) * min(1., (mag-6)/10., (170-mag)/10.)
  return 0.


class ViewMix:
  def __init__(self, mail=MAIL, root=STORE):
    self.mail, self.root = mail, root
    self.chunk = None
    self.retry = self.count = 0
    self.reset()

  def reset(self):
    self.last = None
    self.weight = .5
    self.histories = [deque(maxlen=14), deque(maxlen=14)]

  def save(self, row):
    if self.root is None or time.monotonic() < self.retry:
      return
    try:
      if self.chunk is None or self.count >= 1200:
        private(self.root)
        if shutil.disk_usage(self.root).free < 512 << 20:
          raise OSError('low disk')
        size = 0
        for i, p in enumerate(sorted(self.root.glob('mix-*.csv'), key=lambda x:x.stat().st_mtime_ns, reverse=True)):
          size += p.stat().st_size
          if i >= 255 or size > 63 << 20:
            p.unlink()
        with tempfile.NamedTemporaryFile('w', prefix='mix-', suffix='.csv', dir=self.root, delete=False) as fp:
          fp.write(COLUMNS + '\n')
          self.chunk = Path(fp.name)
        self.count = 0
      fd = os.open(self.chunk, os.O_WRONLY | os.O_APPEND | os.O_NOFOLLOW)
      try:
        payload = (','.join(map(str, row)) + '\n').encode('ascii')
        if os.write(fd, payload) != len(payload):
          raise OSError('short write')
        self.count += 1
      finally:
        os.close(fd)
    except OSError:
      self.chunk = None
      self.retry = time.monotonic() + 10

  def step(self, origin, current, observed, actual_flags, skew):
    start = time.monotonic()
    frame, eof, pub, speed, personal, flags = origin
    if self.last and frame == self.last[0]:
      return
    try:
      with (self.mail / str(frame % 24)).open('rb') as f:
        fid, end, source, k, stamp, ms = MSG.unpack(f.read(MSG.size + 1))
    except (OSError, struct.error):
      self.reset()
      return
    if not (fid == frame and end == eof and 0 < end-source <= 85000000 and 0 <= start-stamp < .45
            and 0 <= ms < 150 and 1 <= speed <= 10 and 0 < current-frame < 12 and abs(skew) <= 35
            and abs(k) < .5 and abs(personal) < .5 and abs(observed) <= 720 and not (flags | actual_flags) & 128):
      self.reset()
      return
    if self.last and not (frame == self.last[0]+1 and source == self.last[1] and 0 < pub-self.last[2] <= 100000000):
      self.reset()
    factor = -math.degrees(3.0 * 16.065 * (1 + .000568 * speed * speed))
    fixed_k = .5 * (k + personal)
    fixed = factor * fixed_k - .85
    if abs(fixed) > 720:
      self.reset()
      return
    # Live observer has no lane confidence or road roll. Classify using the
    # parallel SIM50 display target, using only samples at or before this origin.
    history = self.histories[0]
    phase = 'straight'
    at = pub - 100000000
    if history and history[0][0] <= at and abs(fixed) >= 12:
      t0, a0 = history[0]
      for t1, a1 in [*list(history)[1:], (pub, fixed)]:
        if t1 >= at:
          diff = abs(fixed) - abs(a0 + (a1-a0)*(at-t0)/(t1-t0))
          phase = 'entry' if diff > 1.2 else 'return' if diff < -1.2 else 'hold'
          break
        t0, a0 = t1, a1
    goal = .75 if phase in ('hold', 'return') else .5
    ticks = (pub-self.last[2])/10000000 if self.last else 1
    self.weight = goal + (self.weight-goal)*.9**ticks
    mixed_k = k*(1-self.weight) + personal*self.weight
    adaptive = factor*mixed_k - .85
    if abs(adaptive) > 720:
      self.reset()
      return
    self.last = frame, eof, pub
    history.append((pub, fixed))
    self.histories[1].append((pub, adaptive))
    c0 = correction(history, pub, fixed)
    c1 = correction(self.histories[1], pub, adaptive)
    fixed += c0
    adaptive += c1
    cost = (time.monotonic()-start)*1e6
    self.save((frame, eof, pub, source, current, speed, flags, actual_flags, phase, round(self.weight, 8),
               float(k), personal, fixed_k, mixed_k, fixed, adaptive, float(observed), skew, c0, c1,
               round(ms, 3), round((start-stamp)*1000, 3), round(cost, 1)))
    return [round(fixed, 2), round(adaptive, 2), round(100*self.weight), phase]
