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
        if !input.onroad || !self.active || (input.active_carrot <= 1 && !self.navd_active) {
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
