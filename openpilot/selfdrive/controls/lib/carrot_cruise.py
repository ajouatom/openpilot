"""Use a fresh optional Carrot Cruise candidate only inside normal control permissions."""
import math


def candidate(sm, cs, enabled, now, params):
  model = sm['modelV2']
  action = model.action
  if action.parallaxMode == 3:
    if (getattr(cs, 'parallaxAutoState', 0) != 1 or cs.steeringPressed or cs.cruiseCancelState or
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
  return action


def longitudinal_targets(action, speed, accel, velocity, stop):
  # Keep stronger braking, speed constraints, stop requests and existing jerk controls.
  if action is None:
    return accel, velocity, stop
  target = min(accel, action.parallaxAcceleration)
  if target < accel:
    velocity = min(velocity, max(0., speed + .05 * target))
  return target, velocity, stop or action.parallaxShouldStop
