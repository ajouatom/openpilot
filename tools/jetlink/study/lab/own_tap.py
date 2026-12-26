"""Opt-in observer. Called only after USB reply. Never waits for a worker."""
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time

# Host request time, completion time, frame sequence, capture timestamp, motion, flags, source.
PACK = struct.Struct('<ddIQffBB')
REQUEST = struct.Struct('<dB')
CAPTURE = 64


class OwnTap:
  def __init__(self):
    self.tx, rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    self.tx.setblocking(False)
    self.tx.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 512*1024)
    self.until = self.last = self.resume = 0.
    self.want = self.stable = 0
    with rx:
      self.proc = subprocess.Popen([sys.executable, '-B', str(Path(__file__).with_name('own') / 'observe.py'), str(rx.fileno())],
                                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, pass_fds=(rx.fileno(),),
                                   env={**os.environ, 'OPENBLAS_NUM_THREADS':'1', 'OMP_NUM_THREADS':'1',
                                        'CUDA_MODULE_LOADING':'EAGER', 'CUDA_CACHE_DISABLE':'1', 'PYTHONNOUSERSITE':'1'})

  def close(self):
    self.tx.close()
    if self.proc.poll() is None:
      self.proc.terminate()

  def offer(self, start, frame, image, sample, study, good):
    now = time.monotonic()
    try:
      msg = self.tx.recv(32)
      if not msg:
        self.tx.close()
        return
      stamp, want = REQUEST.unpack(msg)
      if 0 <= now - stamp < .2:
        self.until, self.want = stamp + .36, want
    except BlockingIOError:
      pass
    except (BrokenPipeError, ConnectionResetError):
      self.tx.close()
      return
    elapsed = now - start
    period = start - self.last
    self.last = start
    if not good or not .040 <= period <= .060 or not 0 < elapsed < .039:
      self.stable = 0
      if elapsed >= .043:
        self.resume = now + 5.
      return
    self.stable += 1
    if self.stable < 6 or now < self.resume or not now < self.until:
      return
    # A parked test uses only a short local lease renewed by an external park guard.
    test = bool(self.want & 2)
    if test:
      if sample[4] or sample[5] or sample[1] or sample[0]:
        return
      fid, eof, v, k, flags = int(frame), int(start * 1e9), 0., 0., 0
    else:
      if not study or sample[0] not in (0, 1, 2):
        return
      _, v, k, flags, hi, lo, a, b, c, d = sample[:10]
      fid = int(hi)<<16 | int(lo)
      eof = int(a)<<48 | int(b)<<32 | int(c)<<16 | int(d)
      if not eof or not 0 <= v <= 15 or not abs(k) < .5 or not 0 <= flags < 16:
        return
    hdr = PACK.pack(start, now, fid, eof, v, k, int(flags), int(test))
    parts = [hdr]
    if self.want & 1:
      if image.shape != (2,6,128,256) or image.dtype.str != '|u1' or not image.flags.c_contiguous:
        return
      parts.append(memoryview(image))
    try:
      self.tx.sendmsg(parts)
    except (BlockingIOError, InterruptedError):
      return
    if time.monotonic() - now > .0015:
      self.resume = now + 2.
