"""Right-exit observation for log replay. No CAN outputs or lane-change commands."""
from dataclasses import dataclass
import math

DASHED = (10, 15, 30, 35)


@dataclass
class ExitWindow:
  last: float = -1.
  edge_since: float = -1.
  armed: float = -1.
  opened: float = -1.
  dashed_since: float = -1.
  previous_distance: float = -1.

  def reset(self):
    self.last = self.edge_since = self.armed = self.opened = self.dashed_since = self.previous_distance = -1.

  def observe(self, now, distance, speed, *, preparing, active, valid, driver, earlier, last_lane,
              opening, raw, front, rear, clear, available):
    """Remember the last-lane approach across prepare -> active, never across conflicting exits."""
    if not (valid and (preparing or active) and not driver and not earlier and
            all(math.isfinite(x) for x in (now, distance, speed)) and now > 0 and
            0 < distance <= 2000 and speed > 0):
      self.reset()
      return 'driver' if driver else 'earlier' if earlier else 'invalid'
    if self.last >= 0 and (not 0 < now - self.last <= .15 or distance > self.previous_distance + 30):
      self.reset()
    self.last, self.previous_distance = now, distance
    if last_lane:
      if self.edge_since < 0:
        self.edge_since = now
      if now - self.edge_since >= .2:
        self.armed = now
      self.opened = -1.
    else:
      self.edge_since = -1.
    if self.armed >= 0 and now - self.armed > 1.5:
      self.armed = self.opened = -1.
    if self.armed >= 0 and not last_lane and opening:
      self.opened = now
    if not active or not front or not rear or not available or not clear or raw not in DASHED:
      self.dashed_since = -1.
    if not front or not rear:
      self.opened = -1.
    if preparing:
      return 'prepare'
    if distance / speed < 4.:
      self.armed = self.opened = self.dashed_since = -1.
      return 'late'
    if not rear:
      return 'rear'
    if not front:
      return 'front'
    if not available:
      return 'geometry'
    if raw not in DASHED:
      return 'line'
    if not clear:
      return 'blocked'
    if self.dashed_since < 0:
      self.dashed_since = now
    if now - self.dashed_since < .2:
      return 'confirm'
    return 'opening' if self.opened >= 0 and now - self.opened <= .75 else 'dashed'
