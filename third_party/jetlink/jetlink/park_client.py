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


class ParkFeed:
  def __init__(self):
    self.sock = self.pipe = None
    self.sof = self.previous = self.last = 0
    self.pending = {}
    self.parked = None
    self.rtt = (0, 0)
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
      try:
        self.pipe.send(struct.pack('<QIIffIII', self.sof, self.report or 0, client.last_request_bytes,
                                   (sent-started)*1000, (completed-started)*1000, *client.last_timings))
      except (OSError, ValueError, struct.error):
        pass
