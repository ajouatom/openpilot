"""Receive command invalidations independently of JSON parsing and other I/O.

All device publishers (including the native Web service) atomically replace
their journals. The kernel supplies the invalidation to both the receiver and
the producer of a sample. Notifications never carry authority to issue a command.
"""
import ctypes
import os
from pathlib import Path
import select
import struct
import sys
import threading
import weakref


_HEADER = struct.Struct('iIII')
# inotify.h: modify, attrib, close-write, moved-from/to, create, delete, delete-self, move-self.
_WATCH = 0x002 | 0x004 | 0x008 | 0x040 | 0x080 | 0x100 | 0x200 | 0x400 | 0x800
_LOST = 0x400 | 0x800 | 0x2000 | 0x4000 | 0x8000  # directory, mount, overflow, ignored
_BATCH = 8192


class CommandRevision:
  """A sample is usable only while its input revision is still current."""
  def __init__(self, *paths):
    self.number = 0
    self.lock = threading.Lock()
    self.names = frozenset(os.fsencode(p.name) for p in paths)
    self.fd = None
    if sys.platform != 'linux':
      # Single-process desktop simulation. No background device publishers.
      self.paths = frozenset(paths)
      _local.add(self)
      return
    directory = paths[0].parent
    assert all(p.parent == directory for p in paths)
    libc = ctypes.CDLL(None, use_errno=True)
    try:
      directory.mkdir(mode=0o700, parents=True, exist_ok=True)
      fd = libc.inotify_init1(os.O_NONBLOCK | os.O_CLOEXEC)
      if fd < 0:
        raise OSError(ctypes.get_errno(), 'inotify_init1')
      weakref.finalize(self, os.close, fd)
      if libc.inotify_add_watch(fd, os.fsencode(directory), _WATCH) < 0:
        raise OSError(ctypes.get_errno(), 'inotify_add_watch')
      self.fd = fd
    except OSError:
      self.number = None  # Never fall back to unguarded commands.
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception('Command notification setup failed')

  def current(self):
    if self.fd is None or self.number is None:
      return self.number
    # No control-side waits. Serialize only the nonblocking notification
    # dequeue and revision bump, never the actual read of a journal.
    # poll objects cannot be used concurrently by the worker and control loop.
    poll = select.poll()
    poll.register(self.fd, select.POLLIN)
    if not poll.poll(0):
      return None if self.lock.locked() else self.number
    if not self.lock.acquire(False):
      return None
    try:
      if poll.poll(0):
        data = os.read(self.fd, _BATCH)
        offset = 0
        while offset < len(data):
          _, event, _, size = _HEADER.unpack_from(data, offset)
          if event & _LOST:
            self.number = None
            return None
          offset += _HEADER.size
          if data[offset:offset+size].rstrip(b'\0') in self.names:
            self.number += 1
          offset += size
        if not data or poll.poll(0):
          self.number += 1
          return None  # Bounded work, do not trust an undrained queue.
      return self.number
    except (OSError, struct.error):
      self.number = None
      return None
    finally:
      self.lock.release()


_local = weakref.WeakSet()


def notify_local(path: Path):
  for watcher in list(_local):
    if path in watcher.paths:
      watcher.number += 1
