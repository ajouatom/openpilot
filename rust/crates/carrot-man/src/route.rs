use crate::{
    geometry::{path_after_distance, relative_xy, Point},
    geos::Geos,
    route_source::{LatLon, RouteSource, MAX_ROUTE_POINTS},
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
    /// Which route navRoute carries (carrot RouteSource).
    pub source: RouteSource,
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
    /// MapTurnSpeedFactor and AutoCurveSpeedLowerLimit (route_speed.rs).
    pub factor: f64,
    pub lower_limit: f64,
}

#[derive(Debug, Serialize)]
pub struct RouteOutput {
    pub points: Vec<Point>,
    pub distances: Vec<f64>,
    pub speed: f64,
}

impl RouteState {
    /// carrot_man `_select_navigation_route`: the navRoute due now and its
    /// carrotRouteId. A new selection is also the route the curve speed
    /// follows.
    pub fn select(
        &mut self,
        now: f64,
        id_now: u64,
        external_active: bool,
        v2: Option<&[LatLon]>,
        vehicle_navi_active: bool,
    ) -> Result<Option<(Vec<Coordinate>, u64)>, Error> {
        let Some(changed) =
            self.source
                .publish(now, id_now, external_active, v2, vehicle_navi_active)
        else {
            return Ok(None);
        };
        let route = self.source.route();
        if changed {
            self.points = route.iter().map(|p| (p.1, p.0)).collect();
            self.start_index = 0;
            self.active = !route.is_empty();
            self.navd_active = self.active;
        }
        let coordinates: Vec<_> = route.iter().map(|p| Coordinate::new(p.0, p.1)).collect();
        Ok(Some((
            limit_route_points(&coordinates, MAX_ROUTE_POINTS)?,
            self.source.id,
        )))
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
        if !input.onroad || !self.active || (input.active_carrot <= 1 && !self.navd_active) {
            // RouteSource owns the route: a pause offroad keeps it (carrot_man).
            self.last_active_carrot = input.active_carrot;
            return Ok(RouteOutput {
                points: Vec::new(),
                distances: Vec::new(),
                speed: 300.,
            });
        }
        let path = path_after_distance(self.start_index, &self.points, input.position, 300.);
        self.start_index = path.start_index;
        let Some(reference) = path.closest else {
            return Ok(RouteOutput {
                points: Vec::new(),
                distances: Vec::new(),
                speed: 300.,
            });
        };
        // carrot_man.carrot_navi_route: the speed needs no GEOS (display only).
        let speed = crate::route_speed::route_speed(
            &self.points,
            usize::try_from(self.start_index).unwrap_or(0),
            reference,
            (input.v_ego, input.deceleration, input.road_limit),
            (input.factor, input.lower_limit),
        );
        let (points, distances) = match geos {
            Some(geos) => geos.sample(&relative_xy(&path.points, reference, input.heading_deg))?,
            None => (Vec::new(), Vec::new()),
        };
        Ok(RouteOutput {
            points,
            distances,
            speed,
        })
    }
}

#[cfg(test)]
mod route_select_tests {
    use super::{Error, RouteInput, RouteState};

    /// test_carrot_navi_route_bridge.py: the selection is the curve route,
    /// and a pause offroad keeps it.
    #[test]
    fn a_selection_is_the_curve_route_and_offroad_keeps_it() -> Result<(), Error> {
        let mut state = RouteState::default();
        let v2 = [(37.5, 127.1), (37.6, 127.2)];
        let (sent, id) = state
            .select(0., 7, true, Some(&v2), false)?
            .expect("new selection");
        assert_eq!((sent.len(), id), (2, 7));
        assert_eq!(state.points, [(127.1, 37.5), (127.2, 37.6)]);
        assert!(state.active && state.navd_active);
        assert!(state.select(0.05, 8, true, Some(&v2), false)?.is_none());
        let input = RouteInput {
            onroad: false,
            active_carrot: 2,
            position: (127.1, 37.5),
            heading_deg: 0.,
            road_limit: 0.,
            deceleration: 1.,
            v_ego: 0.,
            factor: 1.,
            lower_limit: 0.,
        };
        assert_eq!(state.preview(input, None)?.speed, 300.);
        assert_eq!(state.points, [(127.1, 37.5), (127.2, 37.6)]);
        Ok(())
    }
}
