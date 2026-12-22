"""Shared live Carrot cruise status for the onroad HUD and USB cluster."""
from openpilot.selfdrive.car.parallax_auto import READY, REQUESTS

WAITING = (180, 180, 180, 230)
ACTIVE = (0, 255, 0, 230)


def carrot_cruise_color(sm) -> tuple[int, int, int, int] | None:
  valid = getattr(sm, "valid", None)
  alive = getattr(sm, "alive", None)
  if not (valid and alive and valid.get("carState") and alive.get("carState")):
    return None
  cs = sm["carState"]
  if cs.brakeHoldActive or cs.softHoldActive:
    return None

  section = getattr(cs, "parallaxAutoState", 0)
  if section == READY:
    return WAITING
  if section in REQUESTS:
    # An automatic section can request assistance before the controller applies it.
    applied = (valid.get("carControl") and alive.get("carControl")
               and sm["carControl"].actuators.parallaxActive)
    return ACTIVE if applied else WAITING
  return ACTIVE if section == 0 and cs.carrotCruise else None
