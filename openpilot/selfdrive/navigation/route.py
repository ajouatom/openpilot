"""Route-relative map pose and progress tracking."""
import math
import numpy as np

MAX_LATITUDE = 85.05112878
# MapCarHeading 2 keeps this much of the route (m behind, ahead of the map centre).
ALIGN_WINDOW = (-30.0, 260.0)
# MapCarHeading 2 turns the route's first this-many metres onto the map heading.
ALIGN_AHEAD = 10.0
# Metres per degree on the renderer's sphere (EARTH_CIRCUMFERENCE / 360).
METERS_PER_DEGREE = 40075016.68557849 / 360.0
# Below this speed (m/s) a GPS heading is unreliable and the map keeps the route pose.
CAR_HEADING_MIN_SPEED = 3.0


def route_coordinates(route) -> np.ndarray:
  """A navRoute message as (longitude, latitude) rows."""
  return np.array([(c.longitude, c.latitude) for c in route.coordinates], dtype=np.float64).reshape((-1, 2))


# Training renders the map on the route rather than at the measured position:
# the ego is projected onto the route, the frame is centered there and headed along the route's tangent.
PROJECTION_WINDOW = (-30.0, 100.0)  # meters around the previous progress to search; a loop cannot capture the ego
HEADING_HALF_WINDOW = 50.0  # meters; the heading is the chord of the route this far behind and ahead


def cumulative_distance(route: np.ndarray) -> np.ndarray:
  """Haversine meters along [(longitude, latitude), ...]."""
  points = np.radians(route)
  (lon1, lat1), (lon2, lat2) = points[:-1].T, points[1:].T
  h = np.sin((lat2 - lat1) / 2) ** 2 + np.cos(lat1) * np.cos(lat2) * np.sin((lon2 - lon1) / 2) ** 2
  return np.r_[0.0, np.cumsum(2 * 6371008.8 * np.arctan2(np.sqrt(h), np.sqrt(1 - h)))]


class RouteTracker:
  """Progress of the ego along a route, in meters, and the map pose at that progress."""

  def __init__(self, route: np.ndarray):
    self.route = np.asarray(route, dtype=np.float64).reshape((-1, 2))
    self.distance = cumulative_distance(self.route) if len(self.route) >= 2 else np.zeros(len(self.route))
    self.progress = -np.inf  # the first fix may land anywhere on the route
    self.center = 0.0

  def _end(self) -> float:
    return float(self.distance[-1]) if len(self.distance) else 0.0

  def point_at(self, distance: float) -> np.ndarray:
    """(longitude, latitude) `distance` metres along the route (clamped to it)."""
    d = float(np.clip(distance, 0.0, self._end()))
    lon = float(np.interp(d, self.distance, self.route[:, 0]))
    lat = float(np.interp(d, self.distance, self.route[:, 1]))
    return np.array([lon, lat], dtype=np.float64)

  def aligned_window(self, center: float, bearing: float) -> np.ndarray:
    """MapCarHeading 2: keep [-30m, +260m] around center and rotate first 10m onto bearing."""
    end = self._end()
    center = float(np.clip(center, 0.0, end))
    start_d = max(0.0, center + ALIGN_WINDOW[0])
    stop_d = min(end, center + ALIGN_WINDOW[1])
    inside_start = int(np.searchsorted(self.distance, start_d, side='right'))
    inside_stop = int(np.searchsorted(self.distance, stop_d, side='left'))
    pts = [self.point_at(start_d)]
    if inside_start < inside_stop:
      pts.extend(self.route[inside_start:inside_stop])
    pts.append(self.point_at(stop_d))
    points = np.asarray(pts, dtype=np.float64)

    origin = self.point_at(center)
    east_scale = METERS_PER_DEGREE * math.cos(math.radians(float(origin[1])))
    if abs(east_scale) < 1e-6:
      return points
    ahead_pt = self.point_at(center + ALIGN_AHEAD)
    ahead_east = float(ahead_pt[0] - origin[0]) * east_scale
    ahead_north = float(ahead_pt[1] - origin[1]) * METERS_PER_DEGREE
    if math.hypot(ahead_east, ahead_north) >= 1.0 and math.isfinite(bearing):
      route_bearing_deg = math.degrees(math.atan2(ahead_east, ahead_north))
      turn = math.radians(bearing - route_bearing_deg)
    else:
      turn = 0.0
    sin_t, cos_t = math.sin(turn), math.cos(turn)
    east = (points[:, 0] - origin[0]) * east_scale
    north = (points[:, 1] - origin[1]) * METERS_PER_DEGREE
    rot_east = east * cos_t + north * sin_t
    rot_north = -east * sin_t + north * cos_t
    return np.column_stack((origin[0] + rot_east / east_scale, origin[1] + rot_north / METERS_PER_DEGREE))

  def project(self, longitude: float, latitude: float) -> float:
    """Advance to the nearest spot on the route within the window ahead of the previous progress."""
    if len(self.route) < 2:
      raise ValueError("Route needs at least two coordinates")
    origin = self.route[0]
    scale = np.array([111320.0 * np.cos(np.radians(origin[1])), 110540.0])
    path, point = (self.route - origin) * scale, (np.array([longitude, latitude]) - origin) * scale
    near = np.flatnonzero((self.distance[1:] >= self.progress + PROJECTION_WINDOW[0]) & (self.distance[:-1] <= self.progress + PROJECTION_WINDOW[1]))
    if not len(near):
      near = np.arange(len(path) - 1)
    a, ab = path[near], path[near + 1] - path[near]
    along = np.clip(((point - a) * ab).sum(axis=1) / np.maximum((ab * ab).sum(axis=1), 1e-12), 0, 1)
    best = int(((a + along[:, None] * ab - point) ** 2).sum(axis=1).argmin())
    segment = near[best]
    self.progress = max(self.progress, self.distance[segment] + along[best] * (self.distance[segment + 1] - self.distance[segment]))
    return self.progress

  def pose(self, progress: float) -> tuple[float, float, float]:
    """(longitude, latitude, bearing) on the route at a progress, headed along the +-50m chord."""
    ends = np.clip([progress - HEADING_HALF_WINDOW, progress, progress + HEADING_HALF_WINDOW], 0, self.distance[-1])
    (lon0, lon, lon1), (lat0, lat, lat1) = (np.interp(ends, self.distance, self.route[:, axis]) for axis in (0, 1))
    bearing = np.degrees(np.arctan2((lon1 - lon0) * np.cos(np.radians(lat0)), lat1 - lat0)) % 360
    return float(lon), float(lat), float(bearing)

  def snap(self, longitude: float, latitude: float) -> tuple[float, float, float]:
    return self.pose(self.project(longitude, latitude))

  def update_pose(self, longitude: float, latitude: float, advance: float = 0., max_distance: float = 50.) -> tuple[float, float, float] | None:
    """Commit progress only when the resulting map pose passes the distance gate."""
    previous = self.progress
    previous_center = self.center
    try:
      progress = self.project(longitude, latitude)
      pose = self.pose(progress + advance)
      lon, lat, _ = pose
      distance = np.hypot((lon - longitude) * 111320 * np.cos(np.radians(lat)), (lat - latitude) * 110540)
      if not np.isfinite(distance) or distance > max_distance:
        self.progress = previous
        self.center = previous_center
        return None
      self.center = float(np.clip(progress + advance, 0.0, self._end()))
      return pose
    except Exception:
      self.progress = previous
      self.center = previous_center
      raise


def car_pose(
    route_pose: tuple[float, float, float],
    longitude: float,
    latitude: float,
    bearing: float,
    speed: float,
    advance: float,
) -> tuple[float, float, float]:
  """MapCarHeading 1/2: route-projected position with the car's own heading when moving."""
  if (not math.isfinite(speed) or speed < CAR_HEADING_MIN_SPEED
      or not all(math.isfinite(v) for v in (longitude, latitude, bearing, advance))):
    return route_pose
  return (float(route_pose[0]), float(route_pose[1]), float(bearing % 360.0))
