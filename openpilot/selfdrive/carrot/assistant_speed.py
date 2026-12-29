"""Consume a fresh, single speed intent; no engagement or pedal commands."""
from collections import deque
from pathlib import Path
import time

from openpilot.selfdrive.carrot.cruise_gap import cruise_gap_levels
from openpilot.selfdrive.carrot.bluetooth.model import atomic_json, read_json
from openpilot.selfdrive.controls.lib.desire_lib.assistant_lane import ROOT, IDENTITY


class AssistantSpeed:
  def __init__(self, root=ROOT / 'speed', clock=time.monotonic):
    self.root, self.clock = Path(root), clock
    self.request_path = self.root / 'request.json'
    self.started = clock()
    self.seen = deque(maxlen=128)
    self.active = None
    # One producer and one consumer. The API allows one outstanding intent.
    # Never wait on a file, a Params read or a worker lock in the control loop.
    self.inbox = deque(maxlen=1)
    self.outbox = deque(maxlen=1)
    self.cancelled_id = self.revision = None
    self.last_poll = self.started
    self.gap_watch = None
    self.gap_observed = None

  @property
  def pending(self):
    return bool(self.inbox) and self.active is None

  def bind_io(self, io, params):
    from openpilot.common.command_revision import CommandRevision
    self.revision = CommandRevision(self.root / 'cancel.json')
    io.every(lambda: self.service(params))

  def service(self, params):
    """File side only. No vehicle decisions here, including when the worker is late."""
    started = self.clock()
    # Include a missed poll, not just time spent in this particular read.
    if self.revision and started - self.last_poll > .03:
      self.started = max(self.started, started - .03)
    self.last_poll = started
    if self.outbox:
      result = self.outbox.popleft()
      try:
        atomic_json(self.root / 'result.json', result)
      except OSError:
        pass  # Missing feedback never replays a consumed intent.

    watch = self.gap_watch
    if watch is not None:
      try:
        self.gap_observed = (watch, params.get_int('LongitudinalPersonality') + 1)
      except (OSError, ValueError, TypeError):
        self.gap_observed = None
      return

    if self.inbox:
      self.refresh_cancel()
      return

    revision = self.revision.current() if self.revision else 0
    if revision is None:
      return
    command = read_json(self.request_path, {})
    if not isinstance(command, dict):
      return
    identity = command.get('id')
    if (not isinstance(identity, str) or not IDENTITY.fullmatch(identity) or identity in self.seen or
        not isinstance(command.get('action'), str)):
      return
    gap = None
    if command.get('action') in ('gap_set', 'gap_min', 'gap_max'):
      try:
        gap = (params.get_int('LongitudinalPersonality') + 1,
               cruise_gap_levels(params.get_int('CruiseGapLevels'), params.get_int('LongitudinalPersonalityMax')))
      except (OSError, ValueError, TypeError):
        pass
    self.refresh_cancel()
    self.seen.append(identity)
    self.inbox.append((command, gap, started, revision))

  def refresh_cancel(self):
    cancelled = read_json(self.root / 'cancel.json', {})
    if isinstance(cancelled, dict) and cancelled.get('id'):
      self.cancelled_id = cancelled['id']

  def publish(self, status, reason='', current=None):
    if self.active is None:
      return
    result = {'id': self.active['id'], 'status': status, 'reason': reason, 'time': self.clock()}
    if current is not None:
      result.update(previous=self.active['previous'], current=float(current))
    if self.active['action'].startswith('gap_'):
      result['unit'] = 'gap_level'
    self.active = None
    self.gap_watch = None
    self.outbox.append(result)

  def read(self, *, allowed, current, minimum, maximum):
    if not self.pending:
      return None
    command, gap, started, revision = self.inbox.popleft()
    self.active = {**command, 'previous': float(current)}
    now, stamp = self.clock(), command.get('time')
    # Reject a stalled read or handoff after three control periods, even within the API TTL.
    if command['id'] == self.cancelled_id or (self.revision and self.revision.current() != revision):
      self.publish('cancelled', 'permission_revoked')
    elif type(stamp) not in (float, int) or not self.started <= stamp <= now or now - stamp > 1 or now - started > .03:
      self.publish('expired', 'request_expired')
    elif not allowed:
      self.publish('rejected', 'cruise_inactive_or_driver_override')
    elif command.get('action') in ('gap_set', 'gap_min', 'gap_max'):
      if gap is None:
        self.publish('rejected', 'gap_unavailable')
        return None
      gap_current, gap_maximum = gap
      if type(gap_current) is not int or not 1 <= gap_current <= 4 or type(gap_maximum) is not int or not 2 <= gap_maximum <= 4:
        self.publish('rejected', 'gap_unavailable')
        return None
      self.active['previous'] = gap_current
      target = {'gap_min': 1, 'gap_max': gap_maximum}.get(command['action'], command.get('value'))
      if type(target) is not int or not 1 <= target <= gap_maximum <= 4:
        self.publish('rejected', 'gap_out_of_range')
      elif target == gap_current:
        self.publish('unchanged', current=gap_current)
      else:
        self.active['target'] = target
        return {**command, 'gap_target': target}
    elif command.get('action') == 'speed_up':
      return command
    elif command.get('action') in ('speed_down', 'speed_set'):
      value = command.get('value')
      if type(value) is not int or not 1 <= value <= 199:
        self.publish('rejected', 'invalid_speed')
      else:
        target = current - value if command['action'] == 'speed_down' else value
        if minimum <= target <= maximum:
          self.active['target'] = float(target)
          return {**command, 'target': target}
        self.publish('rejected', 'speed_out_of_range')
    else:
      self.publish('rejected', 'unsupported_command')
    return None

  def finish(self, current):
    if self.active is None:
      return
    target = self.active.get('target')
    if self.active['action'].startswith('gap_'):
      # Start observing only after cruise has submitted its nonblocking write.
      self.gap_watch = self.active
      observed = self.gap_observed
      if observed is None or observed[0] is not self.gap_watch:
        if self.clock() - self.active['time'] >= .5:
          self.publish('unverified', 'gap_feedback_unavailable')
        return
      current = observed[1]
      if type(current) is not int or not 1 <= current <= 4:
        self.publish('unverified', 'gap_feedback_unavailable')
        return
      # Params writes are asynchronous. Observe without repeating the write.
      if current != target and self.clock() - self.active['time'] < .5:
        return
    if target is not None and abs(current - target) > .01:
      self.publish('unverified', 'target_overridden', current)
    elif self.active['action'] == 'speed_up' and current < self.active['previous']:
      self.publish('unverified', 'target_overridden', current)
    else:
      self.publish('unchanged' if abs(current - self.active['previous']) < .01 else 'applied', current=current)
