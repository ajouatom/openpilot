"""Bounded route ownership shared by the external navigation bridges.

An external TBT session owns navigation even when it has no geometry. Mixing
its instruction with a saved Mapbox route would give the model contradictory
inputs. Mapbox geometry is retained separately for resumption after disconnect.
"""
import math
import time

MAX_ROUTE_POINTS = 4096


def coordinates(points):
  result = []
  for point in points:
    lat = float(point['latitude'] if isinstance(point, dict) else point.latitude)
    lon = float(point['longitude'] if isinstance(point, dict) else point.longitude)
    if not math.isfinite(lat) or not math.isfinite(lon) or abs(lat) > 85.05112878 or abs(lon) > 180:
      return ()
    result.append((lat, lon))
    if len(result) > MAX_ROUTE_POINTS:
      return ()
  return tuple(result)


class RouteSource:
  def __init__(self):
    self.mapbox = ()
    self.legacy = ()
    self.selected = None
    self.external_was_active = False
    self._last_geometry = None

  def select(self, external_active, v2=None, vehicle_navi_active=False):
    previous, self._last_geometry = self._last_geometry, None
    if v2 is not None:
      route = v2.route.polyline if v2.route.present and not v2.off_route else ()
      # Bridge a missing payload only while the sender explicitly confirms the
      # same active route and turn. Never extend an off-route or cleared route.
      if (not v2.off_route and getattr(v2, 'route_advertised', False) and v2.guidance_active and
          v2.session_id and v2.current.present and v2.current.turn_type in (12, 13) and
          0 < v2.current.distance_m <= 50):
        now = time.monotonic()
        key = (v2.session_id, v2.current.turn_type)
        if len(route) >= 2:
          self._last_geometry = (key, now, v2.current.distance_m, tuple(route))
        elif not v2.route.present and previous is not None:
          prior, stamp, distance, points = previous
          if prior == key and 0 <= now - stamp <= .35 and 0 <= distance - v2.current.distance_m <= 6:
            route = points
            self._last_geometry = previous
      choice = ('external', tuple(route))
    elif external_active:
      choice = ('external', self.legacy)
    else:
      # A disconnected sender must provide its route again on reconnect.
      if self.external_was_active:
        self.legacy = ()
      if self.mapbox:
        choice = ('mapbox', self.mapbox)
      elif vehicle_navi_active:
        choice = ('vehicle_navi', ())
      else:
        choice = ('mapbox', ())
    self.external_was_active = external_active or v2 is not None
    if choice == self.selected:
      return None
    self.selected = choice
    return [{'latitude': lat, 'longitude': lon} for lat, lon in choice[1]]
