mod legacy;
mod projection;
pub mod v2;
use crate::sources::{Control, Snapshot, SourceStore};
pub use legacy::{parse_legacy, Auxiliary, LegacyFields, Traffic};
pub use projection::Projected;
use std::collections::BTreeMap;

#[derive(Default)]
pub struct NavigationRuntime {
    route_until: f64,
    pub store: SourceStore,
    legacy_sequence: u64,
    legacy_snapshot: Option<Snapshot>,
    legacy_road_limits: BTreeMap<String, (f64, Option<f64>, u64)>,
    legacy_controls: BTreeMap<String, Control>,
    legacy_pending: Vec<(String, legacy::Auxiliary)>,
    v2_session: String,
    v2_sequence: u64,
    v2_lane: Option<(f64, v2::Lane)>,
    v2_rerouted_at: Option<f64>,
    v2_items: BTreeMap<&'static str, (u64, f64)>,
    projector: projection::Projector,
}

impl NavigationRuntime {
    pub fn accept(&mut self, mut snapshot: Snapshot) -> bool {
        if snapshot.source == crate::sources::Source::NaverV1 && snapshot.control.route_present {
            snapshot.control.status_present = true;
            snapshot.control.status_received_mono_s = snapshot.control.route_received_mono_s;
        }
        let now = snapshot.received_mono_s;
        let c = &snapshot.control;
        let lease = snapshot.source.lease();
        let route = c.route_present || c.remaining_distance_m > 0. || c.remaining_time_s > 0.;
        let receipt = [
            (c.current.present, c.current.received_mono_s),
            (c.next.present, c.next.received_mono_s),
            (route, c.route_received_mono_s),
            (c.destination_present, c.destination_received_mono_s),
            (c.off_route, c.status_received_mono_s),
        ]
        .into_iter()
        .filter_map(|(present, time)| present.then_some(time.unwrap_or(snapshot.owner_receipt())))
        .max_by(f64::total_cmp);
        if !self.store.accept(snapshot, now) {
            return false;
        }
        // Retain only the veto during a short gap or a source handover.
        // A speed-only heartbeat must never renew it.
        if let Some(time) = receipt {
            self.route_until = self.route_until.max(time + lease);
        }
        true
    }

    /// `odometer`: the car's distance travelled (m), which keeps the turn
    /// guidance and route while the car stands still (`sources::hold`).
    pub fn select(&mut self, now: f64, odometer: Option<f64>) -> Result<Projected, &'static str> {
        self.store.guidance_hold.set_odometer(odometer);
        let selection = self.store.select(now)?;
        let mut projected = self.projector.project(selection);
        projected.external_route_active |= now < self.route_until;
        Ok(projected)
    }
}
