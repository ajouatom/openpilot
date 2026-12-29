"""The owner starts a separate camera producer. No source, no pictures."""
import os
import socket
import struct
import time
from jetlink import view_wire as vw

ADDRESS = b'\0jetlink-owner-px425'
META = struct.Struct('<QQ')
PEER = struct.Struct('3i')
STAMP = struct.Struct('<4sQ')


def trusted(sock):
  return PEER.unpack(sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, PEER.size))[1] == os.geteuid()


def research_budget_ok(now, sof, exposure_ns, previous_rtt_us):
  # Estimate age at publication before serializing the optional 67 KiB.
  # Reuse only last-frame timing. No wait, clock conversion or model changes.
  if not 0 < exposure_ns < 50_000_000 or not 0 < previous_rtt_us < 50_000:
    return False
  age = now - sof - exposure_ns
  # Allow 6 ms for response handling/publication. Leave headroom for
  # a larger request and USB jitter before the separate 90 ms circuit break.
  return 0 <= age and age + previous_rtt_us * 1000 + 6_000_000 < 86_000_000


def optional_view_busy(sof, previous, prior_view):
  # In 20 Hz traces adjacent frames are weak predictors of USB load.
  # Only consider the same phase, with two consecutive camera intervals
  # and a measured extra-view request. Never delay a driving request.
  older, rtt_us = prior_view
  return (older > 0 and 45_000_000 <= previous - older <= 55_000_000
          and 45_000_000 <= sof - previous <= 55_000_000 and rtt_us >= 39_500)


class ParkFeed:
  def __init__(self):
    self.sock = self.pipe = None
    self.sof = self.previous = self.last = 0
    self.pending = {}
    self.parked = None
    self.rtt = (0, 0)
    self.prior_view = self.last_view = (0, 0)
    self.report = None
    try:
      self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
      self.sock.setblocking(False)
      self.sock.bind(ADDRESS)
      self.sock.listen(1)
    except OSError:
      self.close()

  def close(self):
    for s in (self.sock, self.pipe):
      if s is not None:
        s.close()
    self.sock = self.pipe = None
    self.prior_view = self.last_view = (0, 0)
    self.pending.clear()

  def take(self, parked):
    now = time.monotonic_ns()
    sof, previous = self.sof, self.previous
    self.previous = sof
    self.report = None
    if self.sock is None or parked:
      self.pending.clear()
      return b''
    if parked != self.parked:
      self.parked = parked
      self.prior_view = self.last_view = (0, 0)
      self.pending.clear()
      previous = 0
    if self.pipe is None:
      try:
        conn, _ = self.sock.accept()
      except OSError:
        return b''
      if not trusted(conn):
        conn.close()
        return b''
      self.prior_view = self.last_view = (0, 0)
      self.pipe = conn
      self.pipe.setblocking(False)
    try:
      for _ in range(3):
        try:
          data = self.pipe.recv(META.size + vw.MAX_PACKET + 5)
        except BlockingIOError:
          break
        if not data:
          self.pipe.close()
          self.pipe = None
          self.pending.clear()
          return b''
        if not parked:
          if data[:4] != b'DV25':
            continue
          data = data[4:]
        if len(data) != META.size + vw.MAX_PACKET:
          continue
        stamp, eof = META.unpack_from(data)
        if 0 <= now-stamp < 145000000 and 0 < eof-stamp < 50000000:
          self.pending[stamp] = data
    except OSError:
      self.pipe.close()
      self.pipe = None
      self.pending.clear()
      return b''
    if not 0 <= now-sof < 125000000:
      self.pending.clear()
      return b''
    out = STAMP.pack(b'PK25' if parked else b'DV25', sof)
    for stamp in list(self.pending):
      if stamp < previous - 2000000:
        self.pending.pop(stamp)
      elif abs(previous-stamp) <= 2000000 and stamp > self.last and 0 <= now-stamp < 145000000:
        msg = self.pending.pop(stamp)
        self.last = stamp
        _, end = META.unpack_from(msg)
        last_rtt = self.rtt[1] if self.rtt[0] == previous else 0
        if not research_budget_ok(now, sof, end - stamp, last_rtt):
          return out
        if optional_view_busy(sof, previous, self.prior_view):
          return out
        self.report = vw.HEADER.unpack_from(msg, META.size)[1]
        if not parked:
          # Fixed-length road metadata: SOF, camera duration, matched previous USB round trip.
          _, eof = META.unpack_from(msg)
          rtt = self.rtt[1] if self.rtt[0] == previous else 0
          msg = struct.pack('<QII', stamp, eof - stamp, rtt) + msg[META.size:]
        return out + msg
    return out

  def record(self, started, sent, completed, client):
    if self.pipe is not None:
      self.rtt = self.sof, min(4294967295, max(0, int((completed - started) * 1e6)))
      self.prior_view = self.last_view
      self.last_view = self.rtt if self.report is not None else (0, 0)
      try:
        self.pipe.send(struct.pack('<QIIffIII', self.sof, self.report or 0, client.last_request_bytes,
                                   (sent-started)*1000, (completed-started)*1000, *client.last_timings))
      except (OSError, ValueError, struct.error):
        pass
