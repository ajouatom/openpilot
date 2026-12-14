use crate::{
    geometry::{path_after_distance, relative_xy, Point},
    geos::Geos,
    Error,
};
use openpilot_navd::geometry::{limit_route_points, Coordinate};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, Serialize)]
pub struct RouteState {
    pub points: Vec<Point>,
    pub start_index: i64,
    pub active: bool,
    pub navd_active: bool,
    pub last_active_carrot: i64,
    pub session_id: String,
    pub sequence: i64,
    pub owned: bool,
}

#[derive(Debug, Deserialize)]
pub struct RouteUpdate {
    pub session_id: String,
    pub sequence: i64,
    pub present: bool,
    pub polyline: Vec<Point>,
    pub force: bool,
    pub onroad: bool,
}

/// Borrow the selected polyline until a route publication is actually needed.
pub(crate) struct RouteRef<'a> {
    pub session_id: &'a str,
    pub sequence: i64,
    pub points: &'a [Point],
    pub onroad: bool,
}

#[derive(Debug, Deserialize)]
pub struct RouteInput {
    pub onroad: bool,
    pub active_carrot: i64,
    pub position: Point,
    pub heading_deg: f64,
    pub road_limit: f64,
    pub deceleration: f64,
    pub v_ego: f64,
}

#[derive(Debug, Serialize)]
pub struct RouteOutput {
    pub points: Vec<Point>,
    pub distances: Vec<f64>,
    pub speed: f64,
}

impl RouteState {
    pub fn send_routes(
        &mut self,
        coordinates: &[Coordinate],
        from_navd: bool,
    ) -> Result<Vec<Coordinate>, Error> {
        let coordinates = limit_route_points(coordinates, 4096)?;
        if from_navd {
            self.points = coordinates
                .iter()
                .map(|c| (c.longitude, c.latitude))
                .collect();
            self.start_index = 0;
            self.active = !coordinates.is_empty();
            self.navd_active = self.active;
        }
        Ok(coordinates)
    }

    pub fn update(
        &mut self,
        update: Option<RouteUpdate>,
        force: bool,
    ) -> Result<Option<Vec<Coordinate>>, Error> {
        let borrowed = update.as_ref().map(|u| RouteRef {
            session_id: &u.session_id,
            sequence: u.sequence,
            points: if u.present { &u.polyline } else { &[] },
            onroad: u.onroad,
        });
        self.update_borrowed(borrowed, force)
    }

    pub(crate) fn update_borrowed(
        &mut self,
        update: Option<RouteRef<'_>>,
        force: bool,
    ) -> Result<Option<Vec<Coordinate>>, Error> {
        let points: &[Point] = match update {
            None => {
                if self.session_id.is_empty() {
                    return Ok(None);
                }
                self.session_id.clear();
                self.sequence = -1;
                if force {
                    self.owned = false;
                    return Ok(None);
                }
                if !self.owned {
                    return Ok(None);
                }
                &[]
            }
            Some(update) => {
                let new_session = update.session_id != self.session_id.as_str();
                if !force && !new_session && update.sequence == self.sequence {
                    let available = !update.points.is_empty();
                    if !available || self.active || !update.onroad {
                        return Ok(None);
                    }
                }
                self.session_id.clear();
                self.session_id.push_str(update.session_id);
                self.sequence = update.sequence;
                let points = update.points;
                if points.is_empty() && force {
                    self.owned = false;
                    return Ok(None);
                }
                if points.is_empty() && !self.owned {
                    return Ok(None);
                }
                points
            }
        };
        let coords: Vec<_> = points.iter().map(|p| Coordinate::new(p.0, p.1)).collect();
        self.points = points.iter().map(|p| (p.1, p.0)).collect();
        self.start_index = 0;
        self.active = !points.is_empty();
        self.owned = self.active;
        self.navd_active = self.active;
        Ok(Some(self.send_routes(&coords, false)?))
    }

    /// The route point `distance` m past the car's projection and the route's
    /// bearing there (north 0, east 90); None past the route's end.
    pub fn ahead(&self, position: Point, distance: f64) -> Option<(Point, f64)> {
        if !self.active || self.points.len() < 2 || !distance.is_finite() {
            return None;
        }
        let path = path_after_distance(self.start_index, &self.points, position, distance.max(1.));
        let total: f64 = path
            .points
            .windows(2)
            .map(|w| crate::geometry::haversine(w[0], w[1]))
            .sum();
        if total + 1. < distance {
            return None;
        }
        let end = *path.points.last()?;
        let from = path
            .points
            .iter()
            .rev()
            .find(|p| crate::geometry::haversine(**p, end) > 2.)?;
        let bearing = ((end.0 - from.0) * from.1.to_radians().cos())
            .atan2(end.1 - from.1)
            .to_degrees()
            .rem_euclid(360.);
        Some((end, bearing))
    }

    pub fn preview(
        &mut self,
        input: RouteInput,
        geos: Option<&Geos>,
    ) -> Result<RouteOutput, Error> {
        if !input.onroad
            || !self.active
            || geos.is_none()
            || (input.active_carrot <= 1 && !self.navd_active)
        {
            if self.active {
                self.points.clear();
                self.active = false;
            }
            self.last_active_carrot = input.active_carrot;
            return Ok(RouteOutput {
                points: Vec::new(),
                distances: Vec::new(),
                speed: 300.,
            });
        }
        let geos = geos.ok_or(Error::Geometry)?;
        let path = path_after_distance(self.start_index, &self.points, input.position, 300.);
        self.start_index = path.start_index;
        let Some(reference) = path.closest else {
            return Ok(RouteOutput {
                points: Vec::new(),
                distances: Vec::new(),
                speed: 300.,
            });
        };
        let relative = relative_xy(&path.points, reference, input.heading_deg);
        let (points, distances) = geos.sample(&relative)?;
        let speed = curve_speed(&relative, input.v_ego, input.deceleration);
        Ok(RouteOutput {
            points,
            distances,
            speed,
        })
    }
}

/// Route curve speed (km/h, 300 = none) for the route ahead, in the car's
/// frame (metres). carrot took the curvature of three points 40 m apart and a
/// fixed table: on the polyline's corners and digitisation it jumped, and at
/// intersection turns it allowed about 35 km/h more than drivers took (NAS
/// drives 2026-11-28: radius under 40 m, drivers 21 km/h, carrot +34.7, this
/// -1.2 to +1.5 km/h), while gentle highway curves of 500-600 m radius fell
/// to about 108 km/h. Here the route is resampled every STEP m, its heading
/// smoothed with a SIGMA m Gaussian (a polyline corner becomes the arc a car
/// takes), and each point allows sqrt(LATERAL / curvature), approached after
/// RESPONSE_S at the configured deceleration.
pub(crate) fn curve_speed(path: &[Point], v_ego: f64, deceleration: f64) -> f64 {
    const STEP: f64 = 2.;
    const SIGMA: f64 = 6.;
    const SIGMA_MAX: f64 = 60.;
    const SPACING_SHARE: f64 = 0.25;
    const SPREAD_MAX_TURN: f64 = 40.;
    // Right-hand traffic: a left junction turn crosses the opposing lanes, so
    // the same 90 deg route vertex is driven wider than a right turn. With 6 m
    // every left turn was capped at 13.4 km/h (route 00000d1d segment 4: 12
    // km/h at 0.7 m/s2 in a 15 m radius). Over 110 left turns in NAS drives to
    // 2026-12-14, with the vision cap, 8 m asks 1.4 m/s2 (p90 2.5), drivers
    // 1.3 (p90 2.6); 10 m passed 3 m/s2 in 11 of them. Right turns keep SIGMA.
    const LEFT_JUNCTION_SIGMA: f64 = 8.;
    const LATERAL: f64 = 1.8;
    // The planner only brakes once this cap falls below the speed, so it trails
    // the ramp: at 00000cf5 segment 190 the car reached the right turn at
    // 37 km/h with a 30 km/h cap and was slowest at the exit. 2 s, not 1.
    const RESPONSE_S: f64 = 2.;
    const NONE: f64 = 300.;
    let Some(start) = (0..path.len()).min_by(|a, b| {
        path[*a]
            .0
            .hypot(path[*a].1)
            .total_cmp(&path[*b].0.hypot(path[*b].1))
    }) else {
        return NONE;
    };
    let path = &path[start..];
    let mut along = vec![0.];
    for pair in path.windows(2) {
        let last = *along.last().unwrap_or(&0.);
        along.push(last + (pair[1].0 - pair[0].0).hypot(pair[1].1 - pair[0].1));
    }
    let total = *along.last().unwrap_or(&0.);
    if !total.is_finite() || total < 4. * STEP {
        return NONE;
    }
    let count = (total / STEP) as usize + 1;
    let mut samples = Vec::with_capacity(count);
    let mut segment = 0;
    for i in 0..count {
        let s = i as f64 * STEP;
        while segment + 2 < along.len() && along[segment + 1] < s {
            segment += 1;
        }
        let span = (along[segment + 1] - along[segment]).max(1e-9);
        let f = ((s - along[segment]) / span).clamp(0., 1.);
        let (a, b) = (path[segment], path[segment + 1]);
        samples.push((a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1)));
    }
    let mut heading = Vec::with_capacity(samples.len() - 1);
    for pair in samples.windows(2) {
        let mut angle = (pair[1].1 - pair[0].1).atan2(pair[1].0 - pair[0].0);
        if let Some(previous) = heading.last() {
            while angle - previous > std::f64::consts::PI {
                angle -= 2. * std::f64::consts::PI;
            }
            while angle - previous < -std::f64::consts::PI {
                angle += 2. * std::f64::consts::PI;
            }
        }
        heading.push(angle);
    }
    // Spread each corner over its polyline: a route vertex between long
    // segments stands for a long gentle curve, not a kink. TMAP's polyline
    // has vertices 130-530 m apart on open roads: a 28 deg vertex on the ramp
    // from 중부대로 to 성남이천로 (00000cf5 segment 8, driven at a 365 m
    // radius) became a 31 m corner and a 24 km/h limit with a fixed 6 m
    // sigma. Each vertex now smooths over SPACING_SHARE of its shorter
    // segment (6..60 m); the car's projection and the 300 m cut end are not
    // real vertices, so their truncated segments are not counted. A vertex
    // turning more than SPREAD_MAX_TURN is a junction turn and keeps its fixed
    // sigma.
    let n = path.len();
    let sigmas: Vec<f64> = (0..n)
        .map(|v| {
            if v == 0 || v + 1 >= n {
                return SIGMA_MAX;
            }
            let prev = along[v] - along[v - 1];
            let next = along[v + 1] - along[v];
            // A junction turn stays a corner however long its segments are.
            let heading_in = (path[v].1 - path[v - 1].1).atan2(path[v].0 - path[v - 1].0);
            let heading_out = (path[v + 1].1 - path[v].1).atan2(path[v + 1].0 - path[v].0);
            let turn = (heading_out - heading_in)
                .sin()
                .atan2((heading_out - heading_in).cos());
            if turn.abs() > SPREAD_MAX_TURN.to_radians() {
                // y points right, so a left turn is negative.
                return if turn < 0. {
                    LEFT_JUNCTION_SIGMA
                } else {
                    SIGMA
                };
            }
            let spacing = match (v == 1, v + 2 == n) {
                (true, true) => prev.max(next),
                (true, false) => next,
                (false, true) => prev,
                (false, false) => prev.min(next),
            };
            (SPACING_SHARE * spacing).clamp(SIGMA, SIGMA_MAX)
        })
        .collect();
    let sigma_at = |s: f64| -> f64 {
        let nearest = (1..n.saturating_sub(1))
            .min_by(|a, b| (along[*a] - s).abs().total_cmp(&(along[*b] - s).abs()));
        nearest.map_or(SIGMA, |v| sigmas[v])
    };
    let last = heading.len() as isize - 1;
    let smooth: Vec<f64> = (0..heading.len() as isize)
        .map(|i| {
            let sigma = sigma_at((i as f64 + 0.5) * STEP);
            let radius = (3. * sigma / STEP) as isize;
            let (mut sum, mut norm) = (0., 0.);
            for k in -radius..=radius {
                let w = (-0.5 * (k as f64 * STEP / sigma).powi(2)).exp();
                sum += w * heading[(i + k).clamp(0, last) as usize];
                norm += w;
            }
            sum / norm
        })
        .collect();
    let mut best = f64::INFINITY;
    for i in 0..smooth.len() {
        let (a, b) = (i.saturating_sub(1), (i + 1).min(smooth.len() - 1));
        let curvature = if b > a {
            ((smooth[b] - smooth[a]) / ((b - a) as f64 * STEP)).abs()
        } else {
            0.
        };
        let curve_ms = (LATERAL / curvature.max(1e-6)).sqrt();
        let room = (i as f64 * STEP - v_ego.max(0.) * RESPONSE_S).max(0.);
        best = best.min((curve_ms * curve_ms + 2. * deceleration.max(0.1) * room).sqrt());
    }
    NONE.min(best * 3.6)
}

#[cfg(test)]
mod curve_speed_tests {
    use super::curve_speed;

    fn straight_then(turn_at: f64, radius: f64, angle_deg: f64) -> Vec<(f64, f64)> {
        let mut path: Vec<(f64, f64)> =
            (0..=(turn_at as i32)).map(|x| (f64::from(x), 0.)).collect();
        let steps = (radius * angle_deg.to_radians()).ceil().max(1.) as i32;
        for i in 1..=steps {
            let a = angle_deg.to_radians() * f64::from(i) / f64::from(steps);
            path.push((turn_at + radius * a.sin(), -radius * (1. - a.cos())));
        }
        let end = *path.last().unwrap();
        let heading = -angle_deg.to_radians();
        for d in 1..=200 {
            path.push((
                end.0 + f64::from(d) * heading.cos(),
                end.1 + f64::from(d) * heading.sin(),
            ));
        }
        path
    }

    #[test]
    fn a_junction_turn_stays_sharp_between_long_segments() {
        // One 90 deg vertex 6 m ahead, 200 m of straight after it: the long
        // segment must not spread the junction turn.
        let path = [(0., 0.), (6., 0.), (6., 200.)];
        let limit = super::curve_speed(&path, 30. / 3.6, 1.);
        assert!(limit < 30., "junction turn: {limit:.0} km/h");
    }

    #[test]
    fn a_left_junction_turn_is_driven_wider_than_a_right_one() {
        // y points right. At the corner itself: before the MapTurnSpeedFactor.
        let left = curve_speed(&[(0., 0.), (6., 0.), (6., -200.)], 0., 1.);
        let right = curve_speed(&[(0., 0.), (6., 0.), (6., 200.)], 0., 1.);
        assert!((17.5..19.5).contains(&left), "left {left:.1} km/h");
        assert!((15.5..17.5).contains(&right), "right {right:.1} km/h");
    }

    #[test]
    fn a_sparse_route_vertex_is_a_gentle_curve_not_a_kink() {
        // 00000cf5 segment 8: vertices 487, 131 and 286 m apart turning 27.6
        // and 25.4 deg (a ramp driven at a 365 m radius); the car 100 m before
        // the first one at 50 km/h. The fixed 6 m sigma allowed 24 km/h.
        let mut path = vec![(0., 0.), (100., 0.)];
        let mut heading: f64 = 0.;
        for (length, turn) in [(131., 27.6), (286., 25.4), (233., 0.)] {
            heading += f64::to_radians(turn);
            let last = *path.last().unwrap();
            path.push((
                last.0 + length * heading.cos(),
                last.1 + length * heading.sin(),
            ));
        }
        let limit = super::curve_speed(&path, 50. / 3.6, 1.);
        assert!(limit > 55., "gentle ramp: {limit:.0} km/h");
    }

    #[test]
    fn a_straight_route_sets_no_limit() {
        let path: Vec<(f64, f64)> = (-20..=300).map(|x| (f64::from(x), 0.)).collect();
        assert!(curve_speed(&path, 20., 1.2) >= 299.);
    }

    #[test]
    fn a_gentle_highway_curve_keeps_highway_speed() {
        // radius 560 m from 20 m ahead: carrot's table gave ~108 km/h here
        let speed = curve_speed(&straight_then(20., 560., 25.), 30.5, 1.2);
        assert!((110. ..120.).contains(&speed), "{speed}");
    }

    #[test]
    fn a_sharp_corner_ahead_slows_an_approach() {
        // a polyline corner (radius 0) 30 m ahead, at 40 km/h
        let corner = straight_then(30., 0.01, 90.);
        let speed = curve_speed(&corner, 40. / 3.6, 1.2);
        assert!((15. ..35.).contains(&speed), "{speed}");
        // further away it allows more
        let far = curve_speed(&straight_then(120., 0.01, 90.), 40. / 3.6, 1.2);
        assert!(far > 50., "{far}");
    }

    #[test]
    fn too_little_route_sets_no_limit() {
        assert!(curve_speed(&[(0., 0.), (3., 0.)], 10., 1.2) >= 299.);
        assert!(curve_speed(&[], 10., 1.2) >= 299.);
    }
}

#[cfg(test)]
mod route_update_tests {
    use super::{Error, RouteRef, RouteState};

    #[test]
    fn unchanged_route_is_skipped_until_requested_again_or_cleared() -> Result<(), Error> {
        let mut state = RouteState::default();
        let points = [(37., 127.), (37.001, 127.001)];
        let update = || {
            Some(RouteRef {
                session_id: "nav",
                sequence: 1,
                points: &points,
                onroad: true,
            })
        };
        assert!(state.update_borrowed(update(), false)?.is_some());
        assert_eq!(state.points, [(127., 37.), (127.001, 37.001)]);
        assert!(state.update_borrowed(update(), false)?.is_none());
        assert!(state.update_borrowed(update(), true)?.is_some());
        state.active = false;
        assert!(state.update_borrowed(update(), false)?.is_some());
        let cleared = state.update_borrowed(None, false)?.expect("clear route");
        assert!(cleared.is_empty() && !state.active && !state.owned);
        assert!(state.update_borrowed(None, false)?.is_none());
        Ok(())
    }
}
