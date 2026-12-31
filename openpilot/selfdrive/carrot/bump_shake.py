"""Tell from the device's own motion that the car has already driven over the announced speed bump.

Why: the stock navigation's bump point can lie well behind the real bump. In a tester's route
(00000002--89d6c2a69e, minutes 6 and 8) the wheels hit it 25 and 31 m before the point, so the car kept
the bump speed for 2.4 and 3.3 s after it was over. A fixed early release cannot fix that: the offset differs
per place, and releasing early speeds up before the bumps whose point is right.

How: a bump lifts the front axle, then the rear axle 3 m later, whatever its shape, so the car pitches.
Only while a stock navigation bump is announced and within WINDOW_M:
  1. hit:    the pitch rate swings by SWING within SWING_S.
  2. passed: at least WHEELBASE_M since the hit and QUIET_M since the last strong pitch rate.
Anything unclear (no hit, one-sided hit, rough approach, stale pose) returns False, and the caller keeps
releasing at the navigation point as before. It can only release earlier, never later, and never asks for speed.

Known limit: on a 10 m raised crosswalk the car is released on the flat top, a few metres before the ramp down;
the second of two bumps closer than WINDOW_M is not seen as separate when the navigation announces only one.
Constants come from replaying 119 passes of one Ioniq 5 PE (12/2026) plus the two above.
"""
from collections import deque

WINDOW_M = 32.0      # the car's point may lie this far behind the real bump; consecutive bumps are 35 m apart in 30 km/h zones
SAME_BUMP_M = 10.0   # odometer jitter of one announced bump; Korean rules keep bumps at least 20 m apart
SETTLE_M = 8.0       # ignore the tail of the previous bump after the target changes
WHEELBASE_M = 3.0
QUIET_M = 1.0
SWING = 0.25         # rad/s, peak to peak pitch rate
SWING_S = 0.6
QUIET_RATE = 0.10    # rad/s
ONE_SIDED = 0.6      # roll swing / pitch swing: a pothole under one wheel rolls the car, a bump does not
ROUGH_RATE = 0.05    # rad/s
ROUGH_SHARE = 0.25   # of the samples 5..35 m before the hit
ROUGH_MIN_SAMPLES = 15


class BumpShake:
  def __init__(self):
    self.odometer = 0.0
    self.target = None
    self._reset(None)

  def _reset(self, target):
    self.target = target
    self.start = self.odometer
    self.samples = deque(maxlen=400)  # (time, odometer, pitch rate, roll rate): 20 s
    self.hit = None
    self.last_strong = 0.0
    self.passed = False
    self.ignored = False

  def update(self, delta_dist, bump_distance, pose):
    """Metres driven since the last call, announced distance [m] (0 = none), pose = (time, pitch rate, roll rate) or None."""
    self.odometer += max(0.0, delta_dist)
    if bump_distance <= 0.0:
      return False  # keep the state: the CAN distance can drop out and return for the same bump
    target = self.odometer + bump_distance
    if self.target is None or abs(target - self.target) > SAME_BUMP_M:
      self._reset(target)
    if self.passed:
      return True
    if pose is None or self.ignored or (self.samples and pose[0] <= self.samples[-1][0]):
      return False

    stamp, pitch, roll = pose
    self.samples.append((stamp, self.odometer, pitch, roll))
    if bump_distance > WINDOW_M or self.odometer - self.start < SETTLE_M:
      return False
    if self.hit is None:
      recent = [s for s in self.samples if s[0] >= stamp - SWING_S]
      pitch_swing = max(s[2] for s in recent) - min(s[2] for s in recent)
      if pitch_swing > SWING:
        roll_swing = max(s[3] for s in recent) - min(s[3] for s in recent)
        if roll_swing > ONE_SIDED * pitch_swing or self._rough_approach():
          self.ignored = True  # not clearly this bump: leave it to the navigation point
        else:
          self.hit = self.last_strong = self.odometer
      return False
    if abs(pitch) > QUIET_RATE:
      self.last_strong = self.odometer
    self.passed = self.odometer - self.hit >= WHEELBASE_M and self.odometer - self.last_strong >= QUIET_M
    return self.passed

  def _rough_approach(self):
    before = [abs(s[2]) > ROUGH_RATE for s in self.samples if 5.0 < self.odometer - s[1] < 35.0]
    return len(before) >= ROUGH_MIN_SAMPLES and sum(before) > ROUGH_SHARE * len(before)
