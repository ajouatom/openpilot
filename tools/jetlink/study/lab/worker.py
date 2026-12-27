"""Low-priority Jetson study worker. Holds features only in a bounded memory queue."""

from collections import OrderedDict
from pathlib import Path
import base64
import json
import math
import os
import select
import socket
import struct
import sys
import time

if __name__ == '__main__':
  sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from tools.jetlink.study.lab.score import Comparison, SAMPLE, HEADER, WARM

PACKET = Path('/dev/shm/carrot-jetlink-hud.packet')
LENGTH = HEADER.size + 19968 * 4


def snapshot(packet, now, turns=None, maps=None):
  with packet.open('rb') as f:
    buf = f.read(98313)
  if not 8 < len(buf) <= 98312 or not -0.02 <= now - struct.unpack_from('<d', buf)[0] < 0.45:
    raise ValueError('Missing or stale snapshot')
  if b'"studyEntry3":' not in buf:
    raise ValueError('No study request')
  doc = json.loads(buf[8:])
  token, stamp, encoded = doc['studyEntry3']
  if (
    doc['version'] != 1
    or not -0.05 <= doc['sent'] - stamp < 0.25
    or not isinstance(token, str)
    or len(token) != 16
    or any(c not in '0123456789abcdef' for c in token)
    or len(encoded) > 1024
  ):
    raise ValueError('Unexpected study header')
  data = base64.b64decode(encoded, validate=True)
  if not 0 < len(data) <= SAMPLE.size * 10 or len(data) % SAMPLE.size:
    raise ValueError('Invalid observation window')
  if turns is not None and 'turnStudy' in doc:
    from tools.jetlink.study.lab.turn_live import ROW
    wire = base64.b64decode(doc['turnStudy'], validate=True)
    if len(wire) == len(data)//SAMPLE.size * ROW.size:
      for rec in ROW.iter_unpack(wire):
        turns[rec[:2]] = rec[2:]
  if maps is not None:
    maps.append(doc.get('ownerMap413'))
  return token, list(SAMPLE.iter_unpack(data))


class RouteRecords:
  """Local matching keys + predictions only. Keep a bounded private file set."""
  import struct
  fmt = struct.Struct('<4sIQQ33f')

  def __init__(self, root=Path('/opt/carrot-jetlink/cache/owner-route4225')):
    self.root, self.fp, self.check, self.room = root, None, 0., 0

  def put(self, row, pred):
    import tempfile
    import shutil
    now = time.monotonic()
    if now >= self.check:
      self.check, self.room = now+5, 0
      self.root.mkdir(mode=0o700, exist_ok=True)
      st = self.root.stat()
      if self.root.is_symlink() or st.st_uid != os.getuid() or st.st_mode & 0o077:
        return
      self.room = min((32<<20)-sum(q.stat().st_size for q in self.root.glob('*.bin')),
                      shutil.disk_usage(self.root).free-(1<<30), 1<<20)
    if self.room < self.fmt.size:
      return
    if self.fp is None or self.fp.tell() >= (1<<20):
      if self.fp is not None:
        self.fp.close()
      self.fp = tempfile.NamedTemporaryFile('wb', buffering=0, dir=self.root, prefix='route-', suffix='.bin', delete=False)
    self.room -= self.fmt.size
    if self.fp.write(self.fmt.pack(b'R425',*row[:3],*row[8:],*pred)) != self.fmt.size:
      self.fp.close()
      self.fp = None


class Join:
  def __init__(self):
    from tools.jetlink.study.lab.model import Estimator

    self.map_trial = None
    from tools.jetlink.study.lab.wheel_comparison import WheelComparison
    self.wheels = WheelComparison()
    self.est = Estimator()
    self.routes = RouteRecords()
    self.lab = None
    self.extra = OrderedDict()
    self.stats = Comparison()
    self.last_sample = None
    self.manual_lat = self.manual_both = 0
    self.assisted_predictions = self.overrides = 0
    self.pending = OrderedDict()
    self.meta = OrderedDict()

  def add(self, packet, now):
    if len(packet) == LENGTH:
      self.pending[HEADER.unpack_from(packet)] = (now, packet)
      while len(self.pending) > 16:
        self.pending.popitem(last=False)

  def update(self, rows, now, extra=None):
    if extra:
      self.extra.update(extra)
      while len(self.extra)>24:
        self.extra.popitem(last=False)
    import numpy as np

    for r in rows:
      self.meta[r[:2]] = r
    while len(self.meta) > 24:
      self.meta.popitem(last=False)
    for key in list(self.pending):
      stamp, packet = self.pending[key]
      if not 0 <= now - stamp < 0.45:
        del self.pending[key]
        continue
      if key not in self.meta:
        break
      del self.pending[key]
      row = self.meta.pop(key)
      if row[7] & 0x70:
        self.est.reset()
        self.stats.update(row, None)
        continue
      vector = np.frombuffer(packet, dtype='<f4', offset=HEADER.size)
      if not np.isfinite(vector).all() or np.max(np.abs(vector)) > 65504:
        self.est.reset()
        continue
      # Reproduce the reference feature precision, without writing a recording.
      try:
        vector = vector.astype('<f2').astype('f4')
        rec = self.extra.pop(key, None)
        # Flags come from the same frame and EOF as the image features.
        # 1=latActive, 2=longActive, 4=steeringPressed, 32=PX steer, 128=standstill.
        paired = rec is not None and len(rec) == 22 and all(map(math.isfinite, rec))
        bits = rec[0] if paired else 0
        assisted = bool(bits & (1 | 32))
        moving = paired and not bits & 128 and 1 <= row[3] <= 15
        same_run = (self.last_sample is not None and row[0] == self.last_sample[0] + 1
                    and 0 < row[1] - self.last_sample[1] <= 85_000_000
                    and 0 < row[2] - self.last_sample[2] <= 100_000_000)
        self.last_sample = row[:3]
        if not same_run:
          self.manual_lat = self.manual_both = 0
        # Keep manual steering even with longitudinal assistance. Joint training
        # files require both axes to be unassisted for the full feature window.
        manual = moving and not assisted and not (row[7] & WARM and row[3] <= 10)
        self.manual_lat = min(11, self.manual_lat + 1) if manual else 0
        self.manual_both = min(33, self.manual_both + 1) if manual and not bits & 2 else 0
        shadow = assisted and moving and row[3] <= 10
        pred = self.est.step(row, vector, assisted_shadow=shadow)
        try:
          self.wheels.step(row, pred, rec if paired else None, stamp)
        except Exception:
          self.wheels.reset()
        if shadow and pred is not None:
          self.assisted_predictions += 1
          self.overrides += int(bool(bits & 4))
          if self.assisted_predictions == 1 or self.assisted_predictions % 100 == 0:
            print('owner shadow predictions', self.assisted_predictions, 'steeringPressed', self.overrides, flush=True)
        eligible = self.manual_lat >= 11 and not row[7] & WARM
        if not eligible:
          # Discard pending manual scores across any assistance or telemetry gap.
          self.stats.update((*row[:7], row[7] | WARM, *row[8:]), None)
        else:
          self.stats.update(row, pred)
        if eligible and pred is not None:
          try:
            self.routes.put(row, pred)
          except OSError:
            self.routes.fp = None
        if self.map_trial is not None:
          try:
            self.map_trial.observe(row, vector, rec if paired else None, now)
          except Exception:
            self.map_trial = None
        if paired:
          try:
            if self.lab is None:
              from tools.jetlink.study.lab.turn_live import Lab
              self.lab = Lab()
            self.lab.step(row, vector, rec, stamp, manual_window=self.manual_both >= 33)
          except Exception:
            self.lab = None
      except (ValueError, ArithmeticError, IndexError):
        self.est.reset()


def loop(sock, packet=PACKET):
  sock.setblocking(False)
  active = join = None
  last_token = saved = None
  check = reply = 0.0
  while True:
    now = time.monotonic()
    if now >= check:
      check = now + 0.035
      try:
        extra = {}
        maps = []
        token, rows = snapshot(packet, now, extra, maps)
      except (OSError, ValueError, KeyError, IndexError, TypeError, RecursionError):
        if active:
          try:
            sock.send(b'off')
          except BlockingIOError:
            pass
        active = join = None
      else:
        if token != active:
          join = Join()
          if token == last_token:
            join.stats.stats = saved
          last_token, saved = token, join.stats.stats
          active = token
          reply = 0.0
          continue
        try:
          if maps[0] and join.map_trial is None:
            from tools.jetlink.study.lab.map_pair import MapTrial
            join.map_trial = MapTrial()
          if join.map_trial is not None:
            join.map_trial.receive(maps[0],now)
        except Exception:
          join.map_trial = None
        join.update(rows, now, extra)
        if now >= reply:
          reply = now + 0.15
          try:
            sock.send(json.dumps([now, active, join.stats.stats], separators=(',', ':')).encode())
          except BlockingIOError:
            pass
    if select.select([sock], [], [], 0.02 if active else 0.12)[0]:
      data = sock.recv(LENGTH + 1)
      if not data:
        return
      if join is not None:
        join.add(data, time.monotonic())


if __name__ == '__main__':
  if os.sched_getscheduler(0) != os.SCHED_OTHER:
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  os.nice(15)
  os.umask(0o077)
  with socket.socket(fileno=int(sys.argv[1])) as sock:
    loop(sock)
