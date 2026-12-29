"""Bounded, replaceable local inputs for the control processes."""
import math
import time

from capnp import KjException

from openpilot.cereal import log
from openpilot.common.command_revision import CommandRevision


def event(name, stamp):
  # Use the beginning of the observation, never the time after parsing or a wait.
  msg = log.Event.new_message(valid=True, logMonoTime=int(stamp * 1e9))
  msg.init(name)
  return msg


def text(value, limit=128):
  return value if isinstance(value, str) and len(value) <= limit and '\0' not in value else ''


def number(value):
  return float(value) if type(value) in (float, int) and 0 <= value < 1e12 and math.isfinite(value) else -1.


class Latest:
  """At most one nonblocking receive. Never drain a backlog on the control thread."""
  def __init__(self, service, decode, clock=time.monotonic, *, changes=(), sock=None):
    self.service, self.decode, self.clock = service, decode, clock
    if sock is None:
      from openpilot.cereal import messaging
      sock = messaging.sub_sock(service, conflate=True)
    self.socket = sock
    self.revision = CommandRevision(*changes) if changes else None
    self.generation = self.revision.current() if self.revision else 0
    self.after = -1.
    self.latest = None

  def current(self, sample):
    if self.revision is None:
      return True
    revision = self.revision.current()
    if revision is None:
      return False
    if self.generation != revision:
      self.generation, self.after = revision, self.clock()
    return sample[0] > self.after

  def snapshot(self, max_age):
    raw = self.socket.receive(non_blocking=True)
    if raw is not None:
      self.latest = None
      if 0 < len(raw) <= 65536:
        try:
          with log.Event.from_bytes(raw, traversal_limit_in_words=65536) as msg:
            stamp = msg.logMonoTime / 1e9
            if msg.valid and msg.which() == self.service and 0 <= self.clock() - stamp <= max_age:
              self.latest = (stamp, self.decode(getattr(msg, self.service), stamp))
        except (ValueError, TypeError, OverflowError, KjException):
          pass
    item = self.latest
    if item is not None and 0 <= self.clock() - item[0] <= max_age and self.current(item):
      return item
    return None

  def get(self, max_age, default=None):
    item = self.snapshot(max_age)
    return item[1] if item is not None else default


def write_tap(target, value):
  if not isinstance(value, dict):
    return
  counts = value.get('counts')
  if (type(value.get('direction')) is not int or value['direction'] not in (1, 2)
      or not isinstance(counts, list) or len(counts) != 2 or any(type(n) is not int or not 0 <= n < 256 for n in counts)):
    return
  target.id, target.direction, target.counts = text(value.get('id')), value['direction'], counts
  target.start, target.request = number(value.get('start')), number(value.get('request'))


def read_tap(value):
  if value.id and len(value.counts) == 2:
    return {'id': value.id, 'direction': value.direction, 'counts': list(value.counts), 'start': value.start, 'request': value.request}
  return None
