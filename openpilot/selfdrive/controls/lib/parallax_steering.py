"""Select only the lateral channel. Longitudinal admission stays in carrot_cruise."""
import math

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.carrot_cruise import uses_steering

LCS = log.LaneChangeState


class ParallaxSteering:
  def __init__(self):
    self.active = False
    self.turn_sign = 0
    self.exit_until = self.hold_until = 0.

  def select(self, now, cs, meta, action, lateral_active):
    self.active = False
    if not lateral_active:
      self.turn_sign = 0
      self.exit_until = self.hold_until = 0.
      return False

    # Observe even while candidate() rejects the automatic section or a pedal is held.
    # A turn desire can end several seconds before the steering wheel unwinds.
    turning = meta.desire in (log.Desire.turnLeft, log.Desire.turnRight)
    if turning:
      self.turn_sign = -1 if meta.desire == log.Desire.turnLeft else 1
      self.exit_until = now + 6.
    changing = meta.laneChangeState in (LCS.laneChangeStarting, LCS.laneChangeFinishing)
    if cs.steeringPressed or changing:
      # Bridge short gaps in steeringPressed and the end of the lane change.
      self.hold_until = max(self.hold_until, now + .75)
    if not uses_steering(action):
      return False

    # Positive curvature turns right. Veto a renewed request into the old
    # turn once the normal path has straightened or points the other way.
    if (not turning and now < self.exit_until and self.turn_sign * action.desiredCurvature <= 0.
        and self.turn_sign * action.parallaxCurvature > .003):
      self.hold_until = max(self.hold_until, self.exit_until)
    self.active = now >= self.hold_until
    return self.active

  @staticmethod
  def target(cs, meta, raw, previous, dt):
    # Fade the 100 ms filter out before bends. Do not delay a large new
    # request or filter the first straight samples out of a sharp bend.
    if cs.vEgo <= 20. or cs.leftBlinker or cs.rightBlinker or meta.laneChangeState != LCS.off or meta.desire != log.Desire.none:
      return raw
    accel = max(abs(raw), abs(previous)) * cs.vEgo ** 2
    weight = min(1., (cs.vEgo - 20.) / 2., max(0., (.8 - accel) / .4))
    return raw + weight * math.exp(-dt / .10) * (previous - raw)
