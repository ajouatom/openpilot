"""First-ready physical indicator ownership shared by comma BLE and USB sources."""
import json
import math
import os
from pathlib import Path
import secrets
import time

DIRECTORY = Path('/dev/shm/carrot-bluetooth')
GRACE = .9  # Longer than the old receiver's command lease and in-flight send.


def external_output_allowed(params):
  # Retired legacy selection remains a block, never an automatic USB/BLE migration.
  return (params.get_bool('IsOnroad') and not params.get_bool('CanfdBlinkerControl')
          and not params.get_bool('CanfdBlinkerKick'))


def current(record, now):
  until = record.get('until') if isinstance(record, dict) else None
  return type(until) in (int, float) and math.isfinite(until) and 0 < until-now <= GRACE+1


class Owner:
  def __init__(self, name, directory=DIRECTORY, clock=time.monotonic, *, nonblocking_acquire=False):
    self.name, self.directory, self.clock = name, directory, clock
    self.nonblocking_acquire = nonblocking_acquire
    self.path = directory / 'indicator-owner.json'
    self.temporary = self.path.with_suffix('.tmp')
    self.lock_path = directory / 'indicator-owner.lock'
    self.token = secrets.token_hex(16)
    self.held, self.renewed = False, 0.

  def acquire(self, ready):
    if not ready:
      self.release()
      return False
    # A stalled holder must stop its policy before competing again. It cannot
    # silently resume an old intention after another adapter acquired ownership.
    if self.held and self.clock()-self.renewed >= .5:
      self.release()
      return False
    try:
      return self._update(False)
    except OSError:
      self.held = False
      return False

  def release(self):
    if self.held:
      try:
        self._update(True)
      except OSError:
        pass  # The last bounded lease expires without a renewal.
    self.held = False

  def _update(self, release):
    import fcntl
    try:
      lock = open(self.lock_path, 'ab', buffering=0)
    except FileNotFoundError:
      self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
      lock = open(self.lock_path, 'ab', buffering=0)
    with lock:
      # A busy acquisition/renewal must not block card or grant permission.
      # Explicit release still serializes the full receiver handover grace.
      flags = fcntl.LOCK_NB if self.nonblocking_acquire and not release else 0
      fcntl.flock(lock, fcntl.LOCK_EX | flags)
      now = self.clock()
      try:
        with open(self.path, 'rb') as stream:
          record = json.loads(stream.read().decode('utf-8'))
      except (FileNotFoundError, ValueError):
        record = {}
      ours = isinstance(record, dict) and record.get('token') == self.token
      if release:
        if not ours:
          return False
        value = {'name':'switching', 'token':None, 'until':now+GRACE}
      else:
        if current(record, now) and not ours:
          self.held = False
          return False
        value = {'name':self.name, 'token':self.token, 'until':now+GRACE}
      with open(self.temporary, 'wb') as stream:
        stream.write(json.dumps(value, separators=(',', ':')).encode('utf-8'))
      os.replace(self.temporary, self.path)
      self.held, self.renewed = not release, now
      return self.held
