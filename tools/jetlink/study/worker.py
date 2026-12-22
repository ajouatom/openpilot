"""Low-priority Jetson study worker. Holds features only in a bounded memory queue."""

from collections import OrderedDict
from pathlib import Path
import base64
import json
import os
import select
import socket
import struct
import sys
import time

if __name__ == '__main__':
  sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from tools.jetlink.study.score import Comparison, SAMPLE, HEADER

PACKET = Path('/dev/shm/carrot-jetlink-hud.packet')
LENGTH = HEADER.size + 19968 * 4


def snapshot(packet, now):
  with packet.open('rb') as f:
    buf = f.read(98313)
  if not 8 < len(buf) <= 98312 or not -0.02 <= now - struct.unpack_from('<d', buf)[0] < 0.45:
    raise ValueError('Missing or stale snapshot')
  if b'"study426":' not in buf:
    raise ValueError('No study request')
  doc = json.loads(buf[8:])
  token, stamp, encoded = doc['study426']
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
  return token, list(SAMPLE.iter_unpack(data))


class Join:
  def __init__(self):
    from tools.jetlink.study.model import Estimator

    self.est = Estimator()
    self.stats = Comparison()
    self.pending = OrderedDict()
    self.meta = OrderedDict()

  def add(self, packet, now):
    if len(packet) == LENGTH:
      self.pending[HEADER.unpack_from(packet)] = (now, packet)
      while len(self.pending) > 16:
        self.pending.popitem(last=False)

  def update(self, rows, now):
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
      if row[7] & 0xF0:
        self.est.reset()
        self.stats.update(row, None)
        continue
      vector = np.frombuffer(packet, dtype='<f4', offset=HEADER.size)
      if not np.isfinite(vector).all() or np.max(np.abs(vector)) > 65504:
        self.est.reset()
        continue
      # Reproduce the reference feature precision, without writing a recording.
      try:
        pred = self.est.step(row, vector.astype('<f2').astype('f4'))
        self.stats.update(row, pred)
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
        token, rows = snapshot(packet, now)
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
        join.update(rows, now)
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
