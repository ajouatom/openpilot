"""Shared front-gap admission for ATC right-lane requests."""
import math

FRONT_GAP_MIN_M = 5.0
FRONT_PREDICT_SEC = 3.0


def right_front_clear(radar):
  """Check the full target-lane list: leadRight intentionally omits <=5m."""
  try:
    errors = radar.radarErrors
    if any((errors.canError, errors.radarFault, errors.wrongConfig, errors.radarUnavailableTemporary)):
      return False
    for lead in (*radar.leadsRight, radar.leadRight):
      if not lead.status:
        continue
      distance = lead.dRel
      if not math.isfinite(distance):
        return False
      if distance < 0:
        continue  # Rear admission is OEM BSD; do not reintroduce rear distance.
      relative_speed = lead.vRel
      if not math.isfinite(relative_speed):
        return False
      if distance < FRONT_GAP_MIN_M or distance + relative_speed * FRONT_PREDICT_SEC < FRONT_GAP_MIN_M:
        return False
    return True
  except (AttributeError, TypeError, ValueError):
    return False
