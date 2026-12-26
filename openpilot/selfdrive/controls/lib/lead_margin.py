"""Optional deceleration trim for sustained, same-lane radar following."""
import math


def margin_enabled_on_boot():
  # Separate control trial. Neither camera consent nor mode 3 enables it.
  from pathlib import Path
  try:
    return Path('/data/carrot-lead-margin-v1').read_bytes() == b'lead-margin-v1'
  except OSError:
    return False


class LeadMargin:
  def __init__(self):
    self.clear()

  def clear(self):
    self.track = self.last = None
    self.age = self.trim = 0.

  def step(self, now, target, enabled, lead, ego, desired):
    if not (enabled and lead.status and lead.radar and lead.radarTrackId >= 0 and
            all(map(math.isfinite, (now, target, ego, desired, lead.dRel, lead.vRel, lead.yRel))) and
            4. < ego < 22. and 3. < lead.dRel < 55. and 4. < desired < 65. and abs(lead.yRel) < 1.2):
      self.clear()
      return target
    if self.track != lead.radarTrackId or self.last is None or not 0 < now - self.last <= .15:
      self.clear()
      self.last, self.track = now, lead.radarTrackId
      return target
    dt = now - self.last
    self.last = now
    self.age += dt
    # Correct only a persistent closing deficit. Never soften existing braking.
    deficit = max(0., desired - lead.dRel - .25)
    closing = max(0., -lead.vRel - .20)
    request = 0.
    if self.age >= .5 and target < 0.:
      request = min(.45, .105 * deficit, .75 * closing) * min(1., max(0., (target + 1.8) / .8))
    self.trim = max(self.trim - .55 * dt, min(request, self.trim + .35 * dt))
    if target >= 0.:
      self.trim = 0.
      return target
    return min(target, max(-1.8, target - self.trim))

  def apply(self, sm, now, target, desired, enabled, minimum):
    # A stale car, controller or radar message must never authorize a new adjustment.
    if not enabled or not math.isfinite(minimum):
      self.clear()
      return target
    cs = sm['carState']
    eligible = (
      cs.canValid and not cs.standstill and str(cs.gearShifter) == 'drive'
      and not (cs.leftBlinker or cs.rightBlinker or cs.gasPressed or cs.brakePressed)
      and sm['carControl'].longActive and not sm['carControl'].actuators.parallaxActive
      and sm['selfdriveState'].enabled
      and all(sm.valid[name] and 0 <= now - sm.logMonoTime[name]*1e-9 < .15
              for name in ('carState', 'carControl', 'radarState', 'controlsState', 'selfdriveState'))
    )
    proposed = self.step(now, target, eligible, sm['radarState'].leadOne, cs.vEgo, desired)
    return min(target, max(minimum, proposed))
