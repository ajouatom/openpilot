//! carrot `navigation/source.py` `RouteSource` with carrot_man
//! `_select_navigation_route`: one owner of the published navRoute.
//!
//! An external navigation (carrotNavi, legacy TMAP) owns the route even
//! without geometry, so a saved Mapbox route never mixes with its guidance;
//! the Mapbox route resumes once it disconnects. A new selection gets a new
//! carrotRouteId, and the same route goes out again every 2 s under that id
//! for map, model and UI clients that start late.

use crate::sources::Control;
use serde::Serialize;

/// navigation/source.py MAX_ROUTE_POINTS.
pub const MAX_ROUTE_POINTS: usize = 4096;
/// carrot_man nav_route_next.
const RESEND_S: f64 = 2.;

/// (latitude, longitude), as source.py keeps a route.
pub type LatLon = (f64, f64);

/// source.py `coordinates`: the route, or none at all when a point is not
/// finite or outside Web Mercator, or past 4096 points.
pub fn coordinates(points: impl IntoIterator<Item = LatLon>) -> Vec<LatLon> {
    let mut route = Vec::new();
    for (lat, lon) in points {
        if !lat.is_finite()
            || !lon.is_finite()
            || lat.abs() > 85.051_128_78
            || lon.abs() > 180.
            || route.len() == MAX_ROUTE_POINTS
        {
            return Vec::new();
        }
        route.push((lat, lon));
    }
    route
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
enum Owner {
    External,
    Mapbox,
    VehicleNavi,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct RouteSource {
    /// navd's (Mapbox) route, kept to resume after an external navigation.
    pub mapbox: Vec<LatLon>,
    /// The legacy TMAP route (7709 binary, or `vrtx`/`route` on 7706).
    pub legacy: Vec<LatLon>,
    selected: Option<(Owner, Vec<LatLon>)>,
    external_was_active: bool,
    #[serde(skip)]
    last_line: Option<LastLine>,
    /// carrotRouteId of the selection (carrot_man nav_route_id).
    pub id: u64,
    next_send: f64,
}

/// carrotNavi's last route line shortly before a left or right turn.
#[derive(Clone, Debug)]
struct LastLine {
    session: String,
    turn_type: i64,
    distance_m: f64,
    at: f64,
    points: Vec<LatLon>,
}

impl RouteSource {
    /// source.py `select`, `_last_geometry`: the route line to go on with when
    /// one carrotNavi message lacks it in the last 50 m before a turn. Only
    /// while the app itself says that the route goes on, for the same turn,
    /// at most 0.35 s and 6 m; an ended route or a reroute is never extended.
    pub fn missing_line(
        &mut self,
        now: f64,
        control: Option<(&str, &Control)>,
    ) -> Option<Vec<LatLon>> {
        let previous = self.last_line.take();
        let (session, c) = control?;
        let (turn_type, distance_m) = (c.current.turn_type, c.current.distance_m);
        if c.off_route
            || c.route_advertised != Some(true)
            || !c.current.present
            || !matches!(turn_type, 12 | 13)
            || distance_m <= 0.
            || distance_m > 50.
        {
            return None;
        }
        if c.route_present {
            if c.route_points.len() >= 2 {
                self.last_line = Some(LastLine {
                    session: session.to_owned(),
                    turn_type,
                    distance_m,
                    at: now,
                    points: c.route_points.clone(),
                });
            }
            return None;
        }
        let last = previous.filter(|p| {
            p.session == session
                && p.turn_type == turn_type
                && (0. ..=0.35).contains(&(now - p.at))
                && (0. ..=6.).contains(&(p.distance_m - distance_m))
        })?;
        let points = last.points.clone();
        self.last_line = Some(last);
        Some(points)
    }

    /// source.py `select`: whether the owner or its route changed. `v2` is
    /// the connected carrotNavi's route, empty without one or off route.
    pub fn select(
        &mut self,
        external_active: bool,
        v2: Option<&[LatLon]>,
        vehicle_navi_active: bool,
    ) -> bool {
        let was_active = std::mem::replace(
            &mut self.external_was_active,
            external_active || v2.is_some(),
        );
        let (owner, route) = match v2 {
            Some(route) => (Owner::External, route),
            None if external_active => (Owner::External, self.legacy.as_slice()),
            None => {
                // A disconnected sender must provide its route again on reconnect.
                if was_active {
                    self.legacy.clear();
                }
                if !self.mapbox.is_empty() {
                    (Owner::Mapbox, self.mapbox.as_slice())
                } else if vehicle_navi_active {
                    (Owner::VehicleNavi, &[][..])
                } else {
                    (Owner::Mapbox, &[][..])
                }
            }
        };
        if self
            .selected
            .as_ref()
            .is_some_and(|s| s.0 == owner && s.1 == route)
        {
            return false;
        }
        self.selected = Some((owner, route.to_vec()));
        true
    }

    /// The selected route (empty before the first selection).
    pub fn route(&self) -> &[LatLon] {
        self.selected.as_ref().map_or(&[][..], |s| s.1.as_slice())
    }

    /// carrot_man `_select_navigation_route`: Some(new selection) when
    /// navRoute is due, at once for a new selection (`id_now` becomes its
    /// route id), else every 2 s under the same id.
    pub fn publish(
        &mut self,
        now: f64,
        id_now: u64,
        external_active: bool,
        v2: Option<&[LatLon]>,
        vehicle_navi_active: bool,
    ) -> Option<bool> {
        let changed = self.select(external_active, v2, vehicle_navi_active);
        if changed {
            self.id = id_now;
        } else if now < self.next_send {
            return None;
        }
        self.next_send = now + RESEND_S;
        Some(changed)
    }
}

#[cfg(test)]
mod tests {
    use super::{coordinates, LatLon, RouteSource, MAX_ROUTE_POINTS};

    const MAPBOX: [LatLon; 2] = [(37., 127.), (37.1, 127.1)];
    const LEGACY: [LatLon; 2] = [(38., 128.), (38.1, 128.1)];

    /// test_inputs.py test_source_priority_no_route_mixing_and_disconnect_resumes_saved_mapbox
    #[test]
    fn an_external_route_wins_unmixed_and_a_disconnect_resumes_mapbox() {
        let mut s = RouteSource {
            mapbox: MAPBOX.to_vec(),
            legacy: LEGACY.to_vec(),
            ..RouteSource::default()
        };
        assert!(s.select(false, None, false));
        assert_eq!(s.route()[0].0, 37.);
        assert!(s.select(true, None, false));
        assert_eq!(s.route()[0].0, 38.);
        assert!(!s.select(true, None, false));
        assert!(
            s.select(true, Some(&[]), false),
            "carrotNavi owns it without a route"
        );
        assert!(s.route().is_empty());
        assert!(s.select(false, None, false));
        assert_eq!(s.route()[0].0, 37.);
        assert!(s.legacy.is_empty());
        assert!(s.select(true, None, false));
        assert!(
            s.route().is_empty(),
            "a reconnect cannot revive an old route"
        );
    }

    /// test_inputs.py test_reject_bad_route_coordinates
    #[test]
    fn one_bad_point_or_too_many_rejects_the_whole_route() {
        for bad in [(f64::NAN, 0.), (0., f64::INFINITY), (90., 0.), (0., 181.)] {
            assert!(coordinates([(37., 127.), bad]).is_empty(), "{bad:?}");
        }
        let full = vec![(37., 127.); MAX_ROUTE_POINTS];
        assert_eq!(coordinates(full.iter().copied()).len(), MAX_ROUTE_POINTS);
        assert!(coordinates(full.iter().copied().chain([(37., 127.)])).is_empty());
    }

    /// test_carrot_navi_route_bridge.py: carrotNavi (7714) overrides Mapbox,
    /// a late Mapbox route does not replace it, the heartbeat keeps the route
    /// id, and its tombstone does not mix sources.
    #[test]
    fn carrot_navi_owns_the_route_and_the_heartbeat_keeps_its_id() {
        let v2 = [(37.5, 127.1), (37.6, 127.2)];
        let mut s = RouteSource {
            mapbox: vec![(36., 126.)],
            ..RouteSource::default()
        };
        assert_eq!(s.publish(0., 1, true, Some(&v2), false), Some(true));
        assert_eq!((s.route(), s.id), (&v2[..], 1));
        assert_eq!(s.publish(0.05, 2, true, Some(&v2), false), None);
        s.mapbox = vec![(36.5, 126.5)];
        assert_eq!(s.publish(1.9, 3, true, Some(&v2), false), None);
        assert_eq!(
            s.publish(2., 4, true, Some(&v2), false),
            Some(false),
            "heartbeat"
        );
        assert_eq!(s.id, 1);
        assert_eq!(s.publish(2.05, 5, true, Some(&[]), false), Some(true));
        assert!(s.route().is_empty(), "tombstone");
        assert_eq!(s.publish(2.1, 6, false, None, false), Some(true));
        assert_eq!((s.route(), s.id), (&[(36.5, 126.5)][..], 6));
    }

    /// test_waze_mapbox_navigation.py test_route_geometry_follows_guidance_owner,
    /// and carrot 1cf494712: without a Mapbox route, stock guidance is a new
    /// (empty) route for mapsd to draw its own.
    #[test]
    fn the_route_follows_the_guidance_owner() {
        let mut s = RouteSource {
            mapbox: MAPBOX.to_vec(),
            ..RouteSource::default()
        };
        assert!(s.select(false, None, false));
        assert_eq!(s.route(), &MAPBOX[..]);
        assert!(s.select(true, None, false));
        assert!(
            s.route().is_empty(),
            "a connected Carrot without geometry owns it"
        );
        s.legacy = vec![(38., 128.)];
        assert!(s.select(true, None, false));
        assert_eq!(s.route(), &[(38., 128.)][..]);
        assert!(s.select(false, None, false));
        assert_eq!(s.route(), &MAPBOX[..]);
        s.mapbox.clear();
        assert!(s.select(false, None, false));
        assert!(s.select(false, None, true));
        assert!(!s.select(false, None, true));
        assert!(s.route().is_empty());
        assert!(s.select(false, None, false));
    }
}
