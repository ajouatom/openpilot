//! Route-relative map pose and progress (carrot `route.py`): the map is
//! rendered on the route, centred on the ego's projection and headed along
//! the route's +-50 m chord, as the training renderer did.
pub const MAX_LATITUDE: f64 = 85.051_128_78;
pub const MAX_ROUTE_POINTS: usize = 4096;
const WINDOW: (f64, f64) = (-30., 100.);
const HEADING_HALF_WINDOW: f64 = 50.;
/// `MapCarHeading` 2 keeps this much of the route (m behind, ahead of the map centre).
pub const ALIGN_WINDOW: (f64, f64) = (-30., 260.);
/// `MapCarHeading` 2 turns the route's first this-many metres onto the map heading.
pub const ALIGN_AHEAD: f64 = 10.;
/// Metres per degree on the renderer's sphere (`renderer::EARTH_CIRCUMFERENCE` / 360).
const METERS_PER_DEGREE: f64 = 40_075_016.685_578_49 / 360.;

fn longitude_delta(degrees: f64) -> f64 {
    if degrees > 180. {
        degrees - 360.
    } else if degrees < -180. {
        degrees + 360.
    } else {
        degrees
    }
}

fn in_bounds(lon: f64, lat: f64) -> bool {
    (-180.0..=180.0).contains(&lon) && (-MAX_LATITUDE..=MAX_LATITUDE).contains(&lat)
}

/// 2..=`MAX_ROUTE_POINTS` in-bounds points that are not all one place.
pub fn usable_route(route: &[[f64; 2]]) -> bool {
    (2..=MAX_ROUTE_POINTS).contains(&route.len())
        && route.iter().all(|p| in_bounds(p[0], p[1]))
        && route
            .iter()
            .any(|p| p[1] != route[0][1] || longitude_delta(p[0] - route[0][0]) != 0.)
}

pub fn cumulative_distance(route: &[[f64; 2]]) -> Vec<f64> {
    let mut out = vec![0.; route.len()];
    for i in 1..route.len() {
        let lat1 = route[i - 1][1].to_radians();
        let lat2 = route[i][1].to_radians();
        let delta = longitude_delta(route[i][0] - route[i - 1][0]).to_radians();
        let h = ((lat2 - lat1) / 2.).sin().powi(2)
            + lat1.cos() * lat2.cos() * (delta / 2.).sin().powi(2);
        let h = h.clamp(0., 1.);
        out[i] = out[i - 1] + 2. * 6_371_008.8 * h.sqrt().atan2((1. - h).sqrt());
    }
    out
}

pub struct RouteTracker {
    route: Vec<[f64; 2]>,
    distance: Vec<f64>,
    progress: f64,
    center: f64,
}

impl RouteTracker {
    /// `route`: (longitude, latitude) rows, at least two.
    pub fn new(route: Vec<[f64; 2]>) -> Option<Self> {
        if !usable_route(&route) {
            return None;
        }
        let distance = cumulative_distance(&route);
        let end = *distance.last()?;
        // A zero-length window has no interior slice or usable heading.
        if !end.is_finite() || end <= 0. {
            return None;
        }
        Some(Self {
            distance,
            route,
            progress: f64::NEG_INFINITY,
            center: 0.,
        })
    }

    pub fn route(&self) -> &[[f64; 2]] {
        &self.route
    }

    fn project(&self, longitude: f64, latitude: f64, segments: std::ops::Range<usize>) -> f64 {
        let origin = self.route[0];
        let scale = [111_320. * origin[1].to_radians().cos(), 110_540.];
        let to = |p: [f64; 2]| {
            [
                longitude_delta(p[0] - origin[0]) * scale[0],
                (p[1] - origin[1]) * scale[1],
            ]
        };
        let point = to([longitude, latitude]);
        let mut best = (f64::INFINITY, segments.start, 0.);
        for i in segments {
            let (a, b) = (to(self.route[i]), to(self.route[i + 1]));
            let ab = [b[0] - a[0], b[1] - a[1]];
            let along = (((point[0] - a[0]) * ab[0] + (point[1] - a[1]) * ab[1])
                / (ab[0] * ab[0] + ab[1] * ab[1]).max(1e-12))
            .clamp(0., 1.);
            let d = (a[0] + along * ab[0] - point[0]).powi(2)
                + (a[1] + along * ab[1] - point[1]).powi(2);
            if d < best.0 {
                best = (d, i, along);
            }
        }
        let (_, segment, along) = best;
        let reached =
            self.distance[segment] + along * (self.distance[segment + 1] - self.distance[segment]);
        self.progress.max(reached)
    }

    fn end(&self) -> f64 {
        *self.distance.last().expect("two points")
    }

    /// (longitude, latitude) `distance` metres along the route (clamped to it).
    fn point_at(&self, distance: f64) -> [f64; 2] {
        let distance = distance.clamp(0., self.end());
        let right = self.distance.partition_point(|&v| v <= distance);
        if right == self.route.len() {
            return self.route[right - 1];
        }
        if right == 0 {
            return self.route[0];
        }
        let left = right - 1;
        let fraction =
            (distance - self.distance[left]) / (self.distance[right] - self.distance[left]);
        let [lon, lat] = self.route[left];
        let delta = longitude_delta(self.route[right][0] - lon);
        [
            longitude_delta(lon + fraction * delta),
            lat + fraction * (self.route[right][1] - lat),
        ]
    }

    /// Route distance (m) of the map centre of the last committed pose.
    pub fn center(&self) -> f64 {
        self.center
    }

    /// Route length, m.
    pub fn length(&self) -> f64 {
        self.end()
    }

    /// The last committed progress, m (-inf before the first pose).
    pub fn progress(&self) -> f64 {
        self.progress
    }

    /// carrot route.py `project` on a new tracker: the route distance of the
    /// route point nearest to (longitude, latitude), over the whole route.
    pub fn locate(&self, longitude: f64, latitude: f64) -> f64 {
        self.project(longitude, latitude, 0..self.route.len() - 1)
    }

    /// `MapCarHeading` 2: the route from `ALIGN_WINDOW.0` to `ALIGN_WINDOW.1` m
    /// around `center`, turned about the map centre so its first `ALIGN_AHEAD` m
    /// head along `bearing` (the map heading). Replays of 117 held-out drives
    /// (N16's own map encoder, navigation zeroed): nav turns at 4 s 3.60 m with
    /// the whole route on the map -> 3.44 m with only this window -> 3.36 m also
    /// turned. The full route drew stretches the car will not drive near the
    /// junction, and with the car's heading the route near the car pointed off
    /// the road ahead by the GPS heading error.
    pub fn aligned_window(&self, center: f64, bearing: f64) -> Vec<[f64; 2]> {
        let end = self.end();
        let center = center.clamp(0., end);
        let (from, to) = (
            (center + ALIGN_WINDOW.0).max(0.),
            (center + ALIGN_WINDOW.1).min(end),
        );
        let inside = self.distance.partition_point(|&d| d <= from)
            ..self.distance.partition_point(|&d| d < to);
        let mut points = Vec::with_capacity(inside.len() + 2);
        points.push(self.point_at(from));
        points.extend_from_slice(&self.route[inside]);
        points.push(self.point_at(to));
        let origin = self.point_at(center);
        let east_scale = METERS_PER_DEGREE * origin[1].to_radians().cos();
        let local = |p: [f64; 2]| {
            [
                longitude_delta(p[0] - origin[0]) * east_scale,
                (p[1] - origin[1]) * METERS_PER_DEGREE,
            ]
        };
        let ahead = local(self.point_at(center + ALIGN_AHEAD));
        let turn = if ahead[0].hypot(ahead[1]) >= 1. && bearing.is_finite() {
            (bearing - ahead[0].atan2(ahead[1]).to_degrees()).to_radians()
        } else {
            0.
        };
        let (sin, cos) = turn.sin_cos();
        points
            .into_iter()
            .map(|p| {
                let [east, north] = local(p);
                let (east, north) = (east * cos + north * sin, -east * sin + north * cos);
                [
                    longitude_delta(origin[0] + east / east_scale),
                    origin[1] + north / METERS_PER_DEGREE,
                ]
            })
            .collect()
    }

    /// (longitude, latitude, bearing) on the route at `progress`.
    pub fn pose(&self, progress: f64) -> (f64, f64, f64) {
        let [behind, center, ahead] = [
            progress - HEADING_HALF_WINDOW,
            progress,
            progress + HEADING_HALF_WINDOW,
        ]
        .map(|distance| self.point_at(distance));
        let east = longitude_delta(ahead[0] - behind[0]) * behind[1].to_radians().cos();
        let bearing = east
            .atan2(ahead[1] - behind[1])
            .to_degrees()
            .rem_euclid(360.);
        (center[0], center[1], bearing)
    }

    /// Commit progress only when the pose stays within `max_distance` m of the fix.
    pub fn update_pose(
        &mut self,
        longitude: f64,
        latitude: f64,
        advance: f64,
        max_distance: f64,
    ) -> Option<(f64, f64, f64)> {
        self.pose_within(longitude, latitude, advance, max_distance, true)
    }

    /// carrot route.py `update_pose`: as `update_pose`, but a miss in the
    /// window around the progress is not reacquired further along (the whole
    /// route is searched only while nothing lies in that window).
    pub fn update_pose_nearby(
        &mut self,
        longitude: f64,
        latitude: f64,
        advance: f64,
        max_distance: f64,
    ) -> Option<(f64, f64, f64)> {
        self.pose_within(longitude, latitude, advance, max_distance, false)
    }

    fn pose_within(
        &mut self,
        longitude: f64,
        latitude: f64,
        advance: f64,
        max_distance: f64,
        reacquire: bool,
    ) -> Option<(f64, f64, f64)> {
        if !in_bounds(longitude, latitude) || !advance.is_finite() || !max_distance.is_finite() {
            return None;
        }
        let end = self.route.len() - 1;
        let start = self.distance[1..].partition_point(|d| *d < self.progress + WINDOW.0);
        let stop = self.distance[..end].partition_point(|d| *d <= self.progress + WINDOW.1);
        let nearby = start..stop;
        let fallback = if reacquire {
            start..end
        } else if nearby.is_empty() {
            0..end
        } else {
            0..0
        };
        // Prefer the local road at crossings. Reacquire further along the same route
        // after a gap, applying the same 50 m caller limit to both candidates.
        for segments in [nearby, fallback] {
            if segments.is_empty() {
                continue;
            }
            let progress = self.project(longitude, latitude, segments);
            let pose = self.pose(progress + advance);
            let lon = longitude_delta(pose.0 - longitude);
            let east = lon * 111_320. * pose.1.to_radians().cos();
            let distance = east.hypot((pose.1 - latitude) * 110_540.);
            if distance <= max_distance {
                self.progress = progress;
                self.center = (progress + advance).clamp(0., self.end());
                return Some(pose);
            }
        }
        None
    }
}

/// Below this speed (m/s) a GPS heading is unreliable and the map keeps the route pose.
pub const CAR_HEADING_MIN_SPEED: f64 = 3.0;

/// The map pose for the model with `MapCarHeading`: the route projection (with
/// its `advance`), headed along the car's own heading instead of the route's
/// +-50 m chord. The chord turns the map toward a turn up to 50 m before the car
/// does, so the roads stop matching the camera on the approach; with the car's
/// heading N16 without desire followed turns 3.61 -> 3.27 m at 4 s (1058 frames).
/// The position stays on the route: drawn at the car's own fix, a route 4-20 m
/// to the side (the route over an overpass while the car stays in the lane
/// beside it, 2026-11-29 00000cf5 segment 120) pulled N16 toward it, lane after
/// lane, and the driver held the wheel against it.
/// Falls back to `route_pose` while slow or without a heading.
pub fn car_pose(
    route_pose: (f64, f64, f64),
    longitude: f64,
    latitude: f64,
    bearing: f64,
    speed: f64,
    advance: f64,
) -> (f64, f64, f64) {
    if speed < CAR_HEADING_MIN_SPEED
        || ![longitude, latitude, bearing, speed, advance]
            .iter()
            .all(|v| v.is_finite())
    {
        return route_pose;
    }
    (route_pose.0, route_pose.1, bearing.rem_euclid(360.))
}

/// Which `navRoute` the map follows.
///
/// carrot-nav's carrot_man stamps every navRoute with a `carrotRouteId` that
/// changes only when the selected route is replaced, and mapsd.py follows
/// that id. Our carrot_man is carrot-wip's: it never sets the id (always 0)
/// and interleaves the navd route (empty every ~5 s without a Mapbox route)
/// with the external navigation's route (~1 Hz, with gaps up to ~20 s).
/// Without an id the geometry is the identity and an empty route is ignored;
/// the fresh-instruction gate and the 50 m on-route check already turn the
/// map black when guidance ends or the car leaves the route.
#[derive(Default)]
pub struct RouteSelection {
    id: u64,
    stamped: bool,
    has_route: bool,
}

impl RouteSelection {
    /// The route to switch to, if this message replaces the current one.
    pub fn update(
        &mut self,
        carrot_route_id: u64,
        route: &[[f64; 2]],
    ) -> Option<(u64, Vec<[f64; 2]>)> {
        let stamped = carrot_route_id != 0;
        if !stamped && (self.stamped || route.is_empty()) {
            return None;
        }
        let has_route = usable_route(route);
        let id = if stamped {
            carrot_route_id
        } else if has_route {
            geometry_id(route)
        } else {
            0
        };
        // A stamped route can be cleared and subsequently restored under the
        // same id. A zero-id empty heartbeat, handled above, is not a clear.
        if stamped == self.stamped && id == self.id && has_route == self.has_route {
            return None;
        }
        self.id = id;
        self.stamped = stamped;
        self.has_route = has_route;
        let selected = if has_route {
            route.to_vec()
        } else {
            Vec::new()
        };
        Some((id, selected))
    }
}

/// A nonzero identity of a route geometry.
fn geometry_id(route: &[[f64; 2]]) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    for point in route {
        point[0].to_bits().hash(&mut hasher);
        point[1].to_bits().hash(&mut hasher);
    }
    hasher.finish() | 1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_car_heading_replaces_the_route_chord_once_moving() {
        let route = (127.0, 37.0, 90.0);
        let (lon, lat, bearing) = car_pose(route, 127.001, 37.001, 370.0, 8.0, 0.0);
        assert_eq!((lon, lat), (127.0, 37.0), "the position stays on the route");
        assert_eq!(bearing, 10.0);
    }

    #[test]
    fn slow_or_headless_fixes_keep_the_route_pose() {
        let route = (127.0, 37.0, 90.0);
        assert_eq!(car_pose(route, 127.001, 37.001, 10.0, 1.0, 0.0), route);
        assert_eq!(car_pose(route, 127.001, 37.001, f64::NAN, 8.0, 0.0), route);
        assert_eq!(car_pose(route, 127.001, 37.001, 10.0, f64::NAN, 0.0), route);
    }

    #[test]
    fn unstamped_routes_follow_geometry_and_ignore_empty_heartbeats() {
        let a = [[127.0, 37.0], [127.0, 37.01]];
        let b = [[127.0, 37.0], [127.01, 37.0]];
        let mut selection = RouteSelection::default();
        let (id_a, route) = selection.update(0, &a).unwrap();
        assert!(id_a != 0 && route == a);
        assert!(selection.update(0, &a).is_none(), "same geometry");
        assert!(selection.update(0, &[]).is_none(), "navd's empty route");
        assert!(selection.update(0, &a).is_none());
        let (id_b, _) = selection.update(0, &b).unwrap();
        assert_ne!(id_a, id_b);
    }

    #[test]
    fn stamped_routes_follow_the_id_as_carrot_nav() {
        let a = [[127.0, 37.0], [127.0, 37.01]];
        let mut selection = RouteSelection::default();
        assert_eq!(selection.update(7, &a).unwrap().0, 7);
        assert!(selection.update(7, &a).is_none());
        // A new id replaces the route, an empty one too (carrot-nav clears).
        assert!(selection.update(8, &[]).unwrap().1.is_empty());
        // Once stamped, unstamped messages do not take over.
        assert!(selection.update(0, &a).is_none());
    }

    #[test]
    fn a_stamped_route_can_clear_and_recover_with_the_same_id() {
        let a = [[127., 37.], [127., 37.01]];
        let mut selection = RouteSelection::default();
        assert_eq!(selection.update(7, &a).unwrap().1, a);
        assert!(selection.update(7, &[]).unwrap().1.is_empty());
        assert!(selection.update(7, &[]).is_none());
        assert!(selection.update(0, &a).is_none());
        assert_eq!(selection.update(7, &a).unwrap().1, a);
        assert!(selection.update(7, &[a[0], a[0]]).unwrap().1.is_empty());
        assert_eq!(selection.update(7, &a).unwrap().1, a);
    }

    #[test]
    fn invalid_or_stationary_geometry_has_no_alignment_window() {
        assert!(RouteTracker::new(vec![[127., 37.]; 3]).is_none());
        assert!(RouteTracker::new(vec![[180., 1.], [-180., 1.]]).is_none());
        for bad in [[127., 90.], [127., f64::NAN], [181., 38.]] {
            assert!(RouteTracker::new(vec![[127., 37.], bad]).is_none());
        }
        let route = vec![[127., 37.], [127., 37.], [127., 37.01]];
        let tracker = RouteTracker::new(route).unwrap();
        assert!(tracker.aligned_window(0., 0.).len() >= 2);
    }

    #[test]
    fn the_short_way_across_the_dateline_keeps_the_vehicle_on_the_route() {
        let route = vec![[179.999, 0.], [-179.999, 0.]];
        let mut tracker = RouteTracker::new(route).unwrap();
        let (lon, _, bearing) = tracker.update_pose(-180., 0., 0., 50.).unwrap();
        assert!((lon.abs() - 180.).abs() < 1e-8);
        assert!((bearing - 90.).abs() < 1e-6);
        let window = tracker.aligned_window(tracker.center(), bearing);
        assert!(window.iter().all(|p| p[0].abs() > 179.99));
        assert!(tracker.update_pose(-179.9995, 0., 0., 50.).is_some());
        assert!(tracker.update_pose(0., 0., 0., 50.).is_none());
    }

    #[test]
    fn reacquires_after_a_gap_on_the_same_route() {
        let route = (0..100)
            .map(|i| [127., 37. + f64::from(i) * 0.0001])
            .collect();
        let mut tracker = RouteTracker::new(route).unwrap();
        tracker.update_pose(127., 37.001, 0., 50.).unwrap();
        assert!(tracker.update_pose(128., 37.004, 0., 50.).is_none());
        let (_, lat, _) = tracker.update_pose(127., 37.004, 0., 50.).unwrap();
        assert!((lat - 37.004).abs() < 1e-6);
    }

    #[test]
    fn nearby_updates_do_not_reacquire_further_along() {
        let route = (0..100)
            .map(|i| [127., 37. + f64::from(i) * 0.0001])
            .collect();
        let mut tracker = RouteTracker::new(route).unwrap();
        tracker.update_pose_nearby(127., 37.001, 0., 50.).unwrap();
        assert!(tracker.update_pose_nearby(127., 37.004, 0., 50.).is_none());
        assert!(tracker.update_pose(127., 37.004, 0., 50.).is_some());
    }

    /// Distance (m) of a route point from (lon0, lat0) and its bearing (deg).
    fn polar(p: [f64; 2], lon0: f64, lat0: f64) -> (f64, f64) {
        let east = (p[0] - lon0) * METERS_PER_DEGREE * lat0.to_radians().cos();
        let north = (p[1] - lat0) * METERS_PER_DEGREE;
        (
            east.hypot(north),
            east.atan2(north).to_degrees().rem_euclid(360.),
        )
    }

    #[test]
    fn aligned_window_keeps_30_m_behind_to_260_m_ahead() {
        // A 2 km northbound route; the map centre 1 km along it.
        let route = (0..=200)
            .map(|i| [127., 37. + f64::from(i) * 0.0001])
            .collect();
        let mut tracker = RouteTracker::new(route).unwrap();
        tracker.update_pose(127., 37.009, 0., 50.).unwrap();
        let center = tracker.center();
        assert!((center - 0.009 * 110_574.).abs() < 20.);
        let window = tracker.aligned_window(center, 0.);
        let origin = tracker.point_at(center);
        let (first, first_bearing) = polar(window[0], origin[0], origin[1]);
        let (last, last_bearing) = polar(*window.last().unwrap(), origin[0], origin[1]);
        assert!(
            (first - 30.).abs() < 1. && (first_bearing - 180.).abs() < 1.,
            "{first} {first_bearing}"
        );
        assert!(
            (last - 260.).abs() < 2. && last_bearing.min(360. - last_bearing) < 1.,
            "{last} {last_bearing}"
        );
    }

    #[test]
    fn aligned_window_turns_the_near_route_onto_the_map_heading() {
        // Route heading 30 deg (north-east) then turning east; the car heads 20 deg.
        let mut route = Vec::new();
        for i in 0..=40 {
            let d = f64::from(i) * 5.;
            route.push([
                127. + d * 0.5 / (METERS_PER_DEGREE * 37f64.to_radians().cos()),
                37. + d * 0.866 / METERS_PER_DEGREE,
            ]);
        }
        let corner = *route.last().unwrap();
        for i in 1..=20 {
            route.push([
                corner[0] + f64::from(i) * 5. / (METERS_PER_DEGREE * 37f64.to_radians().cos()),
                corner[1],
            ]);
        }
        let mut tracker = RouteTracker::new(route).unwrap();
        tracker.update_pose(127., 37., 0., 50.).unwrap();
        let center = tracker.center();
        let window = tracker.aligned_window(center, 20.);
        let origin = tracker.point_at(center);
        let near = window
            .iter()
            .map(|p| polar(*p, origin[0], origin[1]))
            .find(|(d, _)| *d > 20.)
            .unwrap();
        assert!(
            (near.1 - 20.).abs() < 0.5,
            "near route now heads with the car: {near:?}"
        );
        // The turn keeps its shape: the leg after the corner is 90 deg right of the first.
        let n = window.len();
        let (a, b) = (window[n - 3], window[n - 1]);
        let leg = (b[0] - a[0]) * 37f64.to_radians().cos();
        let leg_bearing = leg.atan2(b[1] - a[1]).to_degrees().rem_euclid(360.);
        assert!((leg_bearing - 80.).abs() < 1., "{leg_bearing}");
        // Without a heading the route is left as it is (as headed along itself).
        let (plain, own) = (
            tracker.aligned_window(center, f64::NAN),
            tracker.aligned_window(center, 30.),
        );
        assert!(plain
            .iter()
            .zip(&own)
            .all(|(a, b)| (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6));
    }

    #[test]
    fn tracks_progress_along_a_northbound_route() {
        let mut tracker = RouteTracker::new(vec![[127.0, 37.0], [127.0, 37.01]]).unwrap();
        let (lon, lat, bearing) = tracker.update_pose(127.0001, 37.005, 0., 50.).unwrap();
        assert!((lon - 127.0).abs() < 1e-9 && (lat - 37.005).abs() < 1e-5);
        assert!(bearing < 1. || bearing > 359.);
        // A fix far off the route is rejected and does not move progress.
        assert!(tracker.update_pose(128.0, 37.005, 0., 50.).is_none());
    }
}
