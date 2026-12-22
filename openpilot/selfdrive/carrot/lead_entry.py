"""Preview a closing lead. Only the low-speed path can request an earlier engagement."""

CRAWL_LIMIT = 3.0  # m/s
MAX_ENTRY_BRAKE = .35  # m/s^2, applies only to the extra handover term


def entry_accel(cs, radar, plan, *, moving=False, observing=False):
  """Estimate demand at a stable lead. Observing a pedal override never permits actuation."""
  lead = radar.leadOne
  errors = radar.radarErrors
  if moving:
    # The planner already accounts for speed, TF and relative braking distance.
    # Do not extend the low-speed auto-engage threshold to highway distances.
    if not (CRAWL_LIMIT <= cs.vEgo <= 40. and -.4 < cs.aEgo < 1.5
            and 4. < lead.dRel <= 120. and -12. < lead.vRel < -.45
            and 4. < plan.desiredDistance <= 150. and plan.longitudinalPlanSource in ('lead0', 'cruise')):
      return None
  elif not (.8 < cs.vEgo < CRAWL_LIMIT and -.4 < cs.aEgo < .8 and 4. < lead.dRel < 8.
            and -3. < lead.vRel < -.45 and plan.longitudinalPlanSource == 'lead0'):
    return None
  if not (cs.canValid and cs.gearShifter == 'drive' and cs.cruiseState.available and not cs.cruiseState.standstill
          and (not cs.gasPressed or (moving and observing))
          and not (cs.brakePressed or cs.standstill or cs.brakeHoldActive or cs.parkingBrake or cs.softHoldActive
                   or cs.stockAeb or cs.stockFcw or cs.accFaulted or cs.doorOpen or cs.seatbeltUnlatched or cs.carrotCruise
                   or cs.leftBlinker or cs.rightBlinker or cs.steeringPressed or cs.buttonEvents)
          and abs(cs.steeringAngleDeg) < 15.
          and plan.xState == 0 and not plan.signalAssistAction and plan.signalObservationColor not in (1, 3)
          and not plan.shouldStop and not plan.fcw
          and not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)
          and not (radar.leadTwo.status or radar.leadCutInRisk.status or radar.leadsCutIn)
          and lead.status and lead.radar and lead.radarTrackId >= 0 and .9 <= lead.modelProb <= 1. and abs(lead.yRel) < .6
          and -3. < lead.aLeadK < -.25
          and 0. <= lead.vLead < cs.vEgo and abs(lead.vLead - cs.vEgo - lead.vRel) < .5):
    return None

  # Project the gap and closing speed over the handover. Stop integrating a
  # decelerating lead at zero velocity. Never extrapolate a reversing lead.
  horizon = .45
  closing = -lead.vRel
  travel_time = min(horizon, lead.vLead / -lead.aLeadK)
  lost = closing * horizon - lead.aLeadK * travel_time * (horizon - .5 * travel_time)
  predicted_closing = min(cs.vEgo, closing - lead.aLeadK * travel_time)
  boundary = plan.desiredDistance if moving else 4. + (cs.vEgo**2 + predicted_closing**2) / 3.
  if lead.dRel - lost >= boundary:
    return None
  return -min(MAX_ENTRY_BRAKE, closing**2 / (2. * (lead.dRel - 4.)))


def fresh(sm, name, now):
  return (sm.alive[name] and sm.valid[name] and 0. <= now - sm.recv_time[name] <= .12
          and 0. <= now - sm.logMonoTime[name] * 1e-9 <= .12)


class LeadEntryPreview:
  """One observer per process. card requests engagement, controlsd never does."""
  def __init__(self, *, controller=False):
    self.controller = controller
    self.clear()

  def clear(self):
    self.track = -1
    self.moving = False
    self.distance = 0.
    self.first = self.last = self.request = self.start = None
    self.accel = None

  def update(self, sm, cs, now, allowed, active=False):
    if not allowed or not fresh(sm, 'radarState', now) or not fresh(sm, 'longitudinalPlan', now):
      self.clear()
      return None
    radar = sm['radarState']
    moving = self.controller and cs.vEgo >= CRAWL_LIMIT
    accel = entry_accel(cs, radar, sm['longitudinalPlan'], moving=moving, observing=not active)
    stamp = sm.logMonoTime['radarState']
    track = radar.leadOne.radarTrackId
    if accel is None or stamp <= 0:
      self.clear()
      return None
    if self.last is not None and stamp < self.last:
      self.clear()
      return None
    dt = (stamp - self.last) * 1e-9 if self.last is not None else 0.
    lead = radar.leadOne
    if (self.track != track or self.moving != moving or self.last is None or dt > .12
        or abs(lead.dRel - self.distance - lead.vRel * dt) > .6):
      self.clear()
      if active:
        return None
      self.track, self.first, self.moving = track, stamp, moving
    self.last, self.distance = stamp, lead.dRel
    if not active:
      if self.start is not None:
        self.clear()
        return None
      # A repeated radar packet cannot establish a track.
      self.accel = accel if stamp - self.first >= 90_000_000 else None
      if self.accel is not None and cs.activateCruise > 0:
        self.request = now
      # The controller can only consume a preview on an actual OFF -> ON edge.
      return None if self.controller else self.accel

    # Bridge only the initial reset samples following an actual request.
    if (moving or cs.activateCruise > 0) and self.start is None:
      self.request = now
    if self.accel is None or self.request is None or (self.start is None and not 0. <= now - self.request <= .10):
      self.clear()
      return None
    if self.start is None:
      self.start = now
    elapsed = now - self.start
    if not 0. <= elapsed < .30:
      self.clear()
      return None
    # Only the preview ramps in and out. A stronger normal command always wins.
    return max(self.accel, accel, -2. * (elapsed + .01), -3.5 * (.30 - elapsed))


def preview_vehicle(cp):
  return bool(getattr(cp, 'openpilotLongitudinalControl', False))
