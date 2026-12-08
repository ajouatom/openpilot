import math
import time
from dataclasses import dataclass
from typing import Any

import numpy as np

# convert mapbox steps to valhalla enums the model was trained on
VALHALLA_COMMAND_COUNT = 46
# Cap maneuver distance fed into the nav model so long highway cruising distances (e.g. 10-56 km)
# do not push navigation[-1] (distance / 100) far outside the training distribution.
MAX_NAVIGATION_DISTANCE_M = 3000.0
VALHALLA_SIDED_TYPES = {  # (straight, right, left)
  'depart': (1, 2, 3), 'arrive': (4, 5, 6),
  'on ramp': (17, 18, 19), 'off ramp': (20, 20, 21), 'fork': (22, 23, 24),
  'roundabout': (26, 26, 26), 'rotary': (26, 26, 26), 'roundabout turn': (26, 26, 26),
  'exit roundabout': (27, 27, 27), 'exit rotary': (27, 27, 27),
}
VALHALLA_TURN_TYPES = {'straight': 8, 'slight right': 9, 'right': 10, 'sharp right': 11, 'uturn': 13,
                       'sharp left': 14, 'left': 15, 'slight left': 16}  # turn, continue, new name, end of road


def valhalla_type(maneuver_type: str, modifier: str) -> int | None:
  if maneuver_type not in {*VALHALLA_SIDED_TYPES, 'turn', 'continue', 'new name', 'end of road', 'merge', 'notification'}:
    return None
  if maneuver_type in ('merge', 'notification'):
    # Valhalla has no maneuver at a merge or straight/tollgate notification (28 is kFerryEnter).
    return None
  if maneuver_type in VALHALLA_SIDED_TYPES:
    straight, right, left = VALHALLA_SIDED_TYPES[maneuver_type]
    return right if 'right' in modifier else left if 'left' in modifier else straight
  return VALHALLA_TURN_TYPES.get(modifier, 8)


# Zero-distance arrival policy for NavigationInputTracker:
# Separate turn direction from 0 m distance confidence. When a maneuver reaches 0 m after a
# valid positive countdown, inter-frame traveled subtraction must not drop the turn input;
# however, if the source stays stuck at 0 m while moving (e.g. CarPlay 0x2A3 stuck at 0 m for
# 66 m in 000003a2 seg 36), stop repeating "turn now" once the bounded arrival window expires.
ZERO_DIST_APPROACH_MAX_M = 60.0
ZERO_DIST_APPROACH_MAX_AGE_S = 5.0
ZERO_DIST_FRESH_MAX_M = 20.0
ZERO_DIST_FRESH_MAX_S = 4.0
ZERO_DIST_MAPPED_MAX_M = 35.0
ZERO_DIST_MAPPED_MAX_S = 6.0
ZERO_DIST_STOPPED_MAX_S = 60.0
ZERO_DIST_MOVING_SPEED_MS = 0.5
CITY_RIGHT_TURN_VALHALLA_CMDS = frozenset((10, 11))    # right, sharp right (tight inner-corner arc)
CITY_TURN_VALHALLA_CMDS = frozenset((10, 11, 14, 15))  # right, sharp right, sharp left, left
CITY_TURN_ZERO_MAX_SPEED_MS = 60.0 / 3.6


def navigation_input(maneuvers: Any, traveled: float) -> np.ndarray:
  navigation = np.zeros(VALHALLA_COMMAND_COUNT + 1, dtype=np.float32)
  for maneuver in maneuvers:
    command, distance = valhalla_type(maneuver.type, maneuver.modifier), maneuver.distance - traveled
    if command is not None and command > 6 and math.isfinite(distance) and 0 <= distance <= MAX_NAVIGATION_DISTANCE_M:
      navigation[command], navigation[-1] = 1, distance / 100
      break
  return navigation


class NavigationInputTracker:
  """Stateful nav-command encoder that preserves fresh 0 m arrivals without holding stuck 0 m."""

  def __init__(self):
    self._last_time: float | None = None
    self._pos_cmd: int | None = None
    self._pos_dist: float | None = None
    self._pos_time: float = -1e9
    self._zero_cmd: int | None = None
    self._zero_start_time: float | None = None
    self._zero_moving_s: float = 0.0
    self._zero_traveled_m: float = 0.0

  def reset(self):
    self._last_time = None
    self._pos_cmd = None
    self._pos_dist = None
    self._pos_time = -1e9
    self._clear_zero()

  def _clear_zero(self):
    self._zero_cmd = None
    self._zero_start_time = None
    self._zero_moving_s = 0.0
    self._zero_traveled_m = 0.0

  def update(self, maneuvers: Any, traveled: float, now: float, speed: float, *, nav_map_valid: bool = False) -> np.ndarray:
    navigation = np.zeros(VALHALLA_COMMAND_COUNT + 1, dtype=np.float32)
    speed = max(0.0, float(speed)) if math.isfinite(speed) else 0.0
    traveled = max(0.0, float(traveled)) if math.isfinite(traveled) else 0.0
    if self._last_time is not None and not 0 <= now - self._last_time < 2:
      self.reset()
    dt = 0.0 if self._last_time is None else now - self._last_time
    self._last_time = now

    steps = iter(maneuvers)
    primary = next(steps, None)
    # Only the current instruction can establish an arrival at zero.
    steps = (step for step in steps if step.distance > 0)
    primary_cmd = valhalla_type(primary.type, primary.modifier) if primary is not None else None
    primary_raw_dist = float(primary.distance) if primary is not None else math.nan
    if primary_cmd is None or primary_cmd <= 6 or not (0 <= primary_raw_dist <= MAX_NAVIGATION_DISTANCE_M + traveled):
      self.reset()
      return navigation_input(steps, traveled)

    if primary_cmd != self._pos_cmd and primary_cmd != self._zero_cmd:
      self._pos_cmd = None
      self._clear_zero()
    rem = primary_raw_dist - traveled
    if primary_raw_dist > 0.0 and rem >= 0.0:
      if primary_raw_dist <= ZERO_DIST_APPROACH_MAX_M:
        self._pos_cmd, self._pos_dist, self._pos_time = primary_cmd, primary_raw_dist, now
      else:
        self._pos_cmd = None
      if primary_raw_dist > 2.0:
        self._clear_zero()
      navigation[primary_cmd], navigation[-1] = 1, rem / 100.0
      return navigation

    if primary_cmd not in CITY_TURN_VALHALLA_CMDS:
      steps = list(steps)
      upcoming = navigation_input(steps, traveled)
      if upcoming.any():
        self._clear_zero()
        return upcoming

    # Only preserve 0 m when the same maneuver genuinely counted down from positive distance.
    # For a fresh 0 m crossing (0 < raw_dist < traveled), primary_raw_dist itself proves the approach.
    fresh_crossing = 0.0 < primary_raw_dist <= ZERO_DIST_APPROACH_MAX_M
    approached_before = (
      self._pos_cmd == primary_cmd
      and self._pos_dist is not None
      and self._pos_dist <= ZERO_DIST_APPROACH_MAX_M
      and (self._zero_cmd == primary_cmd or 0.0 <= now - self._pos_time <= ZERO_DIST_APPROACH_MAX_AGE_S)
    )
    if not (fresh_crossing or approached_before):
      self._clear_zero()
      return navigation_input(steps, traveled)

    if self._zero_cmd != primary_cmd:
      self._zero_cmd = primary_cmd
      self._zero_start_time = now
      self._zero_moving_s = dt if speed >= ZERO_DIST_MOVING_SPEED_MS else 0.0
      self._zero_traveled_m = max(0.0, traveled - primary_raw_dist)
    else:
      if speed >= ZERO_DIST_MOVING_SPEED_MS:
        self._zero_moving_s += dt
        self._zero_traveled_m += speed * dt

    # High-speed straight pass-throughs should never keep emitting a 0 m city turn.
    if primary_cmd in CITY_TURN_VALHALLA_CMDS and speed > CITY_TURN_ZERO_MAX_SPEED_MS:
      return navigation_input(steps, traveled)

    # Tight inner-corner city right turns finish within 20 m; wide left turns/ramps may need up to 35 m with map backing.
    use_mapped_window = nav_map_valid and primary_cmd not in CITY_RIGHT_TURN_VALHALLA_CMDS
    max_m = ZERO_DIST_MAPPED_MAX_M if use_mapped_window else ZERO_DIST_FRESH_MAX_M
    max_moving_s = ZERO_DIST_MAPPED_MAX_S if use_mapped_window else ZERO_DIST_FRESH_MAX_S
    wall_elapsed = now - self._zero_start_time if self._zero_start_time is not None else 0.0
    if (self._zero_traveled_m <= max_m
        and self._zero_moving_s <= max_moving_s
        and 0.0 <= wall_elapsed <= ZERO_DIST_STOPPED_MAX_S):
      navigation[primary_cmd], navigation[-1] = 1, 0.0
      return navigation
    return navigation_input(steps, traveled)


def latest_gps_source(sm) -> str | None:
  """The service with the freshest usable GPS fix, or None."""
  now = time.monotonic()
  sources = [s for s in ('gpsLocation', 'gpsLocationExternal')
             if sm.valid[s] and sm[s].hasFix and 0 <= now - sm.recv_time[s] < 2
             and all(math.isfinite(v) for v in (sm[s].latitude, sm[s].longitude, sm[s].bearingDeg, sm[s].speed))
             and abs(sm[s].latitude) <= 85.05112878 and abs(sm[s].longitude) <= 180]
  return max(sources, key=lambda s: sm.logMonoTime[s]) if sources else None


@dataclass(frozen=True)
class NavigationPosition:
  latitude: float
  longitude: float
  bearing: float
  speed: float
  time: float
  fix_time: float


def navigation_position(sm) -> NavigationPosition | None:
  """Retain Carrot's phone/navigation fusion, bounded by ORIGINAL fix freshness."""
  now = time.monotonic()
  carrot = sm['carrotMan']
  if (sm.valid['carrotMan'] and 0 <= now - sm.recv_time['carrotMan'] < .5
      and (not getattr(carrot, 'positionSource', '') or carrot.positionHeadingValid)
      and carrot.positionFixMonoTime > 0 and 0 <= now - carrot.positionFixMonoTime / 1e9 < 2
      and 0 <= now - carrot.positionMonoTime / 1e9 < .5
      and all(math.isfinite(v) for v in (carrot.xPosLat, carrot.xPosLon, carrot.xPosAngle, carrot.xPosSpeed))
      and abs(carrot.xPosLat) <= 85.05112878 and abs(carrot.xPosLon) <= 180):
    return NavigationPosition(carrot.xPosLat, carrot.xPosLon, carrot.xPosAngle, max(0., carrot.xPosSpeed / 3.6),
                              carrot.positionMonoTime / 1e9, carrot.positionFixMonoTime / 1e9)
  source = latest_gps_source(sm)
  if source is None:
    return None
  gps = sm[source]
  return NavigationPosition(gps.latitude, gps.longitude, gps.bearingDeg, max(0., gps.speed), sm.recv_time[source], sm.recv_time[source])


class ParkedPosition:
  """Keep an observed parked position, never revive an old fix at startup.

  The original fix timestamp is retained. Fresh carState must continuously
  confirm Park and zero speed; leaving Park or losing that evidence clears
  the anchor before it can be reused. This is not moving dead reckoning.
  """
  def __init__(self):
    self.anchor = None
    self.parked_since = None
    self.checked = None
    self.held = False

  def update(self, sm, *, max_poll_gap=.5):
    now = time.monotonic()
    car = sm['carState']
    parked = (sm.valid['carState'] and sm.alive['carState']
              and 0 <= now - sm.recv_time['carState'] < .5
              and str(car.gearShifter) == 'park' and car.standstill
              and math.isfinite(car.vEgo) and abs(car.vEgo) < .01)
    continuous = self.checked is not None and 0 <= now - self.checked <= max_poll_gap
    if not parked or not continuous:
      self.anchor = None
      self.parked_since = now if parked else None
    self.checked = now
    position = navigation_position(sm)
    self.held = False
    if position is not None:
      if (parked and self.parked_since is not None and now - self.parked_since >= 1.
          and position.fix_time >= self.parked_since and position.speed < .1):
        self.anchor = NavigationPosition(position.latitude, position.longitude, position.bearing, 0., position.time, position.fix_time)
      else:
        self.anchor = None
      return position
    self.held = parked and self.anchor is not None
    return self.anchor if self.held else None
