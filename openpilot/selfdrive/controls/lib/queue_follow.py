"""Short-gap queue comfort preferences. Never generate a launch or cancel a stop."""
import math


class QueueFollow:
  def __init__(self):
    self.reset()

  def reset(self):
    self.track = -1
    self.last_time = None
    self.distance = 0.
    self.slow_time = 0.
    self.relief = 0.

  def update(self, cs, lead, now, stop_distance, *, enabled, stopping):
    """Return the rolling comfort distance adjustment in metres."""
    if (not enabled or not lead.status or not lead.radar or lead.radarTrackId < 0
        or not all(map(math.isfinite, (cs.vEgo, cs.aEgo, lead.vLead, lead.vRel, lead.aLeadK,
                                      lead.dRel, stop_distance, now)))
        or not 0. < now or cs.gasPressed or cs.brakePressed or cs.softHoldActive
        or cs.brakeHoldActive or cs.parkingBrake or not cs.canValid
        or not -0.1 <= cs.vEgo < 2.3 or not 0. < lead.dRel < 12. or not 0. < stop_distance):
      self.reset()
      return 0.

    dt = now - self.last_time if self.last_time is not None else 0.
    if (self.track != lead.radarTrackId or not 0. < dt <= .15
        or abs(lead.dRel - self.distance - lead.vRel * dt) > .45):
      self.reset()
      self.track = lead.radarTrackId
      dt = 0.
    self.last_time, self.distance = now, lead.dRel
    self.slow_time += dt
    if stopping or cs.standstill:
      self.relief = 0.
      return 0.

    # Distinguish sustained crawling from the last metres of a faster approach.
    # Change only the lead cost. Do not spend this preference on a stopped
    # object, hard braking, a short gap, or when closing appreciably.
    v = cs.vEgo
    if (self.slow_time < 2. or v <= .1 or lead.vLead <= .1 or lead.vLead > 2.5
        or cs.aEgo < -.6 or lead.aLeadK < -.5 or lead.vRel < -.45):
      self.relief = 0.
    else:
      weight = min(1., (v - .1) / .3, (2.3 - v) / 1.3, (lead.vLead - .1) / .3)
      target = min(.5 * weight, stop_distance - 4.5, lead.dRel - stop_distance + min(0., lead.vRel))
      self.relief = max(0., min(self.relief + .25 * dt, target))
    return self.relief
