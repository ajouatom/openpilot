"""Mode 3 READY. Confirm both forecasts and the same slowing moving radar lead."""
import math

from openpilot.selfdrive.car.parallax_auto import READY, predicts_braking


class ReadyFollow:
  def __init__(self):
    self.reset()

  def reset(self):
    self.frame = self.eof = self.since = self.track = None
    self.agreed = False

  def update(self, sm, cs, enabled, now, mode):
    if (not enabled or mode != 3 or cs.parallaxAutoState != READY or not cs.canValid or
        str(cs.gearShifter) != 'drive' or not 25 <= cs.vEgo * 3.6 < 82 or
        cs.standstill or cs.brakePressed or cs.gasPressed or cs.steeringPressed or cs.softHoldActive or
        cs.brakeHoldActive or cs.parkingBrake or cs.cruiseCancelState or cs.activateCruise < 0 or
        cs.leftBlinker or cs.rightBlinker or any(str(b.type) == 'cancel' for b in cs.buttonEvents) or
        not all(sm.valid[k] and sm.alive[k] and 0 <= now - sm.logMonoTime[k]*1e-9 < .15
                for k in ('modelV2', 'longitudinalPlan', 'carState', 'radarState'))):
      self.reset()
      return None
    m, p, lead = sm['modelV2'], sm['longitudinalPlan'], sm['radarState'].leadOne
    obs = m.readyForecast
    if (not obs.present or obs.parkedTest or m.action.parallaxMode or not m.nooReadout.present or
        not 0 <= now-obs.sourceEof*1e-9 < .20 or obs.sourceFrame + 1 != m.frameId or
        not 0 < m.timestampEof-obs.sourceEof < 100_000_000 or
        not -3.5 <= obs.accel < 0 or not 0 <= obs.speed3 <= 80 or not 0 <= obs.speed5 <= 80 or
        str(m.meta.laneChangeState) != 'off' or p.fcw or p.shouldStop or not math.isfinite(p.aTarget) or
        p.signalAssistAction != 0 or p.trafficState == 1 or p.signalObservationColor in (1, 3) or
        not (p.hasLead and lead.status and lead.radar and lead.radarTrackId >= 0 and not lead.fcw and
             lead.cutOutConfidence == 0 and 4 < lead.dRel <= 80 and lead.vLead >= 2 and lead.vRel <= -.5 and
             abs(cs.vEgo + lead.vRel - lead.vLead) < 3 and math.isfinite(lead.aLeadK) and lead.aLeadK <= -.3)):
      self.reset()
      return None
    if self.frame != m.frameId:
      continuous = (self.frame is not None and m.frameId == self.frame + 1 and
                    0 < m.timestampEof - self.eof < 100_000_000 and lead.radarTrackId == self.track)
      self.frame, self.eof, self.track = m.frameId, m.timestampEof, lead.radarTrackId
      self.agreed = (cs.vEgo - obs.speed3 >= 4/3.6 and cs.vEgo - obs.speed5 >= 8/3.6 and
                     predicts_braking(m.velocity, cs.vEgo))
      if not self.agreed:
        self.since = None
      elif not continuous or self.since is None:
        self.since = self.eof
    if self.track != lead.radarTrackId or self.eof != m.timestampEof:
      self.reset()
      return None
    if self.agreed and self.since is not None and self.eof - self.since >= 500_000_000 and obs.accel < min(0., p.aTarget):
      return float(obs.accel)
    return None


def ready_trim(previous, prediction, output, target, dt):
  # Use the stronger existing deceleration as the reference. Do not stack
  # offsets, initiate a stop, reduce stronger braking or increase speed.
  if prediction is None or not -3.5 <= prediction < 0 or not math.isfinite(output) or not math.isfinite(target):
    return 0.
  return min(.35, max(0., previous) + .5 * dt, max(0., min(output, target) - prediction))
