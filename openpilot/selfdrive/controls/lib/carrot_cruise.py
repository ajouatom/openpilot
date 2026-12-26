"""Use a fresh optional Carrot Cruise candidate only inside normal control permissions."""
import math

from openpilot.selfdrive.car.parallax_auto import CROSSING, CROSSING_LONG, DECEL_ONLY, LONG_ONLY, REQUESTS, SECTION, SECTION_LONG
from openpilot.selfdrive.car.parallax_trial import following_motion


def decel_only(action):
  return getattr(action, 'parallaxMode', 0) == 3 and action.parallaxSection in DECEL_ONLY


def uses_steering(action):
  return action is not None and (action.parallaxMode == 2 or
                                 (action.parallaxMode == 3 and action.parallaxSection in (SECTION, CROSSING)))


def brake_trim(action, previous, output, dt):
  # Only trim the normal PID result. Never feed back a modified speed, integral or stop request.
  if not decel_only(action) or action.parallaxAcceleration >= 0.:
    return 0.
  return min(.35, previous + .5 * dt, max(0., output - action.parallaxAcceleration))


def candidate(sm, cs, enabled, now, params):
  model = sm['modelV2']
  action = model.action
  if action.parallaxMode == 3:
    if (action.parallaxSection not in REQUESTS or cs.parallaxAutoState != action.parallaxSection or
        (action.parallaxSection in LONG_ONLY and action.parallaxCurvature != 0.) or
        cs.steeringPressed or cs.cruiseCancelState or cs.brakeHoldActive or cs.parkingBrake or
        cs.activateCruise < 0 or str(cs.gearShifter) != 'drive' or not cs.canValid):
      return None
  elif cs.carrotCruise <= 0 or action.parallaxMode not in (1, 2):
    return None
  if (not enabled or
      cs.brakePressed or cs.gasPressed or cs.softHoldActive or
      params.get_int('CarrotCruiseMode') != action.parallaxMode or
      not all(sm.valid[k] and sm.alive[k] and 0 <= now - sm.logMonoTime[k] * 1e-9 < .15
              for k in ('modelV2', 'longitudinalPlan', 'carState')) or
      not 0 <= now - model.timestampEof * 1e-9 < .20 or
      not -3.5 <= action.parallaxAcceleration <= 2. or not math.isfinite(action.parallaxCurvature)):
    return None
  if action.parallaxMode == 3 and action.parallaxSection not in (SECTION, SECTION_LONG):
    plan = sm['longitudinalPlan']
    if (cs.standstill or cs.leftBlinker or cs.rightBlinker or plan.fcw or plan.shouldStop or
        plan.trafficState == 1 or plan.signalAssistAction == 1 or plan.signalObservationColor in (1, 3)):
      return None
    if action.parallaxSection in (CROSSING, CROSSING_LONG):
      if (plan.signalDetectionSuspended or plan.signalAssistAction == 2 or not sm.valid['radarState'] or
          not sm.alive['radarState'] or not 0 <= now - sm.logMonoTime['radarState'] * 1e-9 < .15):
        return None
      lead = sm['radarState'].leadOne
      track = cs.parallaxCrossingTrackId
      if track == -1:
        if plan.hasLead or lead.status:
          return None
      elif not (plan.hasLead and lead.radarTrackId == track and following_motion(lead, cs.vEgo)):
        return None
    if decel_only(action) and (not 25 <= cs.vEgo * 3.6 < 82 or not math.isfinite(plan.aTarget) or action.parallaxShouldStop or
                               action.parallaxCurvature != 0 or not action.parallaxAcceleration < min(0., plan.aTarget)):
      return None
  return action


def longitudinal_targets(action, speed, accel, velocity, stop):
  # Keep stronger braking, speed constraints, stop requests and existing jerk controls.
  if action is None or decel_only(action):
    return accel, velocity, stop
  target = min(accel, action.parallaxAcceleration)
  if target < accel:
    velocity = min(velocity, max(0., speed + .05 * target))
  return target, velocity, stop or action.parallaxShouldStop
