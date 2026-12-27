"""Nonblocking tap for NOO, after the inference response. No disk, CAN or control socket."""

from collections import deque
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
from .score import HEADER, validate


class Sender:
  def __init__(self):
    self.until = self.previous_us = self.stable = 0
    self.summary = None
    self.slow = deque(maxlen=20)
    self.paused = False
    self.tx, rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
      self.tx.setblocking(False)
      self.tx.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 512 * 1024)
      self.process = subprocess.Popen(
        [sys.executable, '-B', str(Path(__file__).with_name('worker.py')), str(rx.fileno())],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        pass_fds=(rx.fileno(),),
        env={**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
      )
    except Exception:
      self.tx.close()
      raise
    finally:
      rx.close()

    self.idle = None
    try:
      from .own_tap import OwnTap
      self.idle = OwnTap()
    except Exception:
      pass

  def close(self):
    if getattr(self, 'idle', None) is not None:
      try:
        self.idle.close()
      except Exception:
        pass
      self.idle = None
    if self.tx is not None:
      self.tx.close()
      self.tx = None
    self.summary = None
    if self.process.poll() is None:
      self.process.terminate()

  def _receive(self, now):
    try:
      data = self.tx.recv(2500)
    except BlockingIOError:
      return
    self.summary = None
    self.until = 0
    if not data:
      self.close()
      return
    if data == b'off':
      return
    stamp, token, rows = json.loads(data)
    if (
      0 <= now - stamp < 0.45 and isinstance(token, str) and len(token) == 16 and all(c in '0123456789abcdef' for c in token)
    ):
      self.until = stamp + 0.45
      self.summary = [token, validate(rows)]

  def submit(self, row, sample, total_us, send_us):
    if self.tx is None:
      return None
    start = time.monotonic()
    self._receive(start)
    if self.tx is None or start >= self.until:
      return None
    elapsed = total_us + send_us
    self.slow.append(elapsed >= 45000 or self.previous_us >= 1500)
    self.stable = self.stable + 1 if elapsed < 42000 else 0
    if sum(self.slow) >= 3:
      self.paused = True
    elif self.stable >= 100:
      self.paused = False
    self.previous_us = 0
    if not self.paused and row.shape == (22040,) and row.dtype.str == '<f4':
      hi, lo, a, b, c, d = map(int, sample[4:10])
      header = HEADER.pack((hi << 16) | lo, (a << 48) | (b << 32) | (c << 16) | d)
      view = memoryview(row)
      try:
        self.tx.sendmsg([header, view[2066:18450], view[18456:22040]])
      except (BlockingIOError, InterruptedError):
        pass
      self.previous_us = (time.monotonic() - start) * 1e6
    return self.summary
