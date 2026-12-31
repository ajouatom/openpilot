#[cfg(test)]
mod app_tests;
pub mod events;
pub mod packet;
mod route_payload;
mod traffic_payload;
use crate::{
    ingress::peers::PeerState,
    navigation::{v2::Payload, NavigationRuntime},
    route::RouteState,
    serv::{CarrotServ, TrafficAction},
    Error,
};
use openpilot_navd::geometry::Coordinate;
pub use route_payload::route_points;

/// What one tick of navigation publishes: a traffic light write, and navRoute
/// with its carrotRouteId when it is due.
type Published = (Option<TrafficAction>, Option<(Vec<Coordinate>, u64)>);

pub struct Owner {
    pub navigation: NavigationRuntime,
    pub serv: CarrotServ,
    pub route: RouteState,
    pub peers: PeerState,
    pub events: events::EventState,
    pub legacy_timestamps: Vec<(String, i64)>,
    pub ip_address: String,
    pub nodelink: Option<crate::nodelink::NodeLinks<std::fs::File>>,
    pub nodelink_retry: f64,
    /// 0 idle, 1 fetching, 2 ready, 3 failed (nodelink::ensure on its own thread).
    pub nodelink_fetch: std::sync::Arc<std::sync::atomic::AtomicU8>,
}

impl Owner {
    pub fn new(settings: crate::serv::settings::Settings) -> Self {
        Self {
            navigation: NavigationRuntime::default(),
            serv: CarrotServ::new(settings),
            route: RouteState::default(),
            peers: PeerState::default(),
            events: events::EventState::default(),
            legacy_timestamps: Vec::new(),
            ip_address: "0.0.0.0".into(),
            nodelink: None,
            nodelink_retry: 0.,
            nodelink_fetch: std::sync::Arc::default(),
        }
    }
    /// One tick from the navigation messages to what the car follows. `v2`:
    /// carrotNavi's new message; `id`: carrotRouteId of a new route.
    pub fn navigate(
        &mut self,
        now: f64,
        id: u64,
        v2: Option<Payload>,
        v2_alive: bool,
        odometer: Option<f64>,
    ) -> Result<Published, Error> {
        if let Some(payload) = v2 {
            self.navigation.accept_v2(payload, now);
        } else if !v2_alive {
            self.navigation.v2_transport_lost(now);
        }
        let projected = self
            .navigation
            .select(now, odometer)
            .map_err(Error::Contract)?;
        let guide = self.navigation.lane_for(&projected, now).and_then(|lane| {
            crate::serv::types::LaneGuide::from_tmap(
                lane.visible,
                lane.count,
                lane.current_lane,
                lane.distance_m,
                &lane.available,
            )
        });
        let unowned = projected.selection.snapshot.is_none();
        let action = self.serv.project(projected);
        if let Some(control) = self.navigation.store.idle_position().filter(|_| unowned) {
            let stamp = control.position_received_mono_s.unwrap_or(0.);
            self.serv.put_navi_fix(control, stamp);
        }
        self.serv.nav.lane_guide = guide;
        // carrot_man _select_navigation_route: a connected carrotNavi (or pin's
        // Naver) sends its own route; legacy TMAP's comes from 7709 or 7706.
        let external_navi = self
            .serv
            .projected
            .as_ref()
            .and_then(|p| p.selection.snapshot.as_ref())
            .filter(|s| s.source != crate::sources::Source::TmapLegacy);
        let missing_line = self.route.source.missing_line(
            now,
            external_navi.map(|s| (s.session_id.as_str(), &s.control)),
        );
        let v2 = missing_line.as_deref().or(external_navi.map(|s| {
            if s.control.route_present && !s.control.off_route {
                s.control.route_points.as_slice()
            } else {
                &[]
            }
        }));
        let external = crate::wire::external_route_connected(&self.serv);
        let stock = self.serv.vehicle_tbt.active || self.serv.vehicle_tbt.guidance.is_some();
        Ok((action, self.route.select(now, id, external, v2, stock)?))
    }

    pub fn stale_rgdata(&mut self, timestamp: i64, session: &str) -> bool {
        if timestamp <= 0 {
            return false;
        }
        if let Some((_, previous)) = self
            .legacy_timestamps
            .iter_mut()
            .find(|(key, _)| key == session)
        {
            if timestamp <= *previous {
                return true;
            }
            *previous = timestamp;
        } else {
            if self.legacy_timestamps.len() >= 16 {
                self.legacy_timestamps.remove(0);
            }
            self.legacy_timestamps.push((session.into(), timestamp));
        }
        false
    }
}
