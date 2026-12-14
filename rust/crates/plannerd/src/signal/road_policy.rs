//! Suspension requires explicit, current route metadata; absent categories do not count.
//! When carrotNavi cannot say, the fresh stock HDA road class (carState.naviMotorway) decides.
use super::transport::Service;
#[derive(Debug, Default)]
pub struct RoadPolicy<'a> {
    pub service: Service,
    pub schema_version: u16,
    pub connected: bool,
    pub session_id: &'a str,
    pub navigation_present: bool,
    pub off_route: bool,
    pub lane_present: bool,
    pub road_category_valid: bool,
    pub road_category: u8,
    pub received_mono_ns: u64,
    /// carState: its service state, canValid and naviMotorway.
    pub car_state: Service,
    pub can_valid: bool,
    pub hda_motorway: bool,
}
impl RoadPolicy<'_> {
    /// carrot `navi_motorway`: Some only when carrotNavi can say (connected,
    /// on route, a fresh lane item with a road category).
    pub fn navi_motorway(&self, now: f64) -> Option<bool> {
        (self.service.fresh(now, 2.)
            && self.schema_version == 1
            && self.connected
            && !self.session_id.is_empty()
            && !(self.navigation_present && self.off_route)
            && self.lane_present
            && self.road_category_valid
            && self.received_mono_ns > 0
            && (0. ..=10.).contains(&(now - self.received_mono_ns as f64 / 1e9)))
        .then(|| matches!(self.road_category, 0 | 1))
    }
    /// carrot `signal_detection_suspended`.
    pub fn suspended(&self, now: f64) -> bool {
        self.navi_motorway(now).unwrap_or_else(|| {
            self.car_state.fresh(now, 0.35) && self.can_valid && self.hda_motorway
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn explicit_fresh_category_required_and_route_departure_cancels() {
        let mut policy = RoadPolicy {
            service: Service {
                seen: true,
                alive: true,
                valid: true,
                receive_time: 20.,
            },
            schema_version: 1,
            connected: true,
            session_id: "route",
            lane_present: true,
            road_category_valid: true,
            received_mono_ns: 19_000_000_000,
            ..RoadPolicy::default()
        };
        assert!(policy.suspended(20.));
        policy.road_category_valid = false;
        assert!(!policy.suspended(20.));
        policy.road_category_valid = true;
        policy.off_route = true;
        assert!(policy.suspended(20.));
        policy.navigation_present = true;
        assert!(!policy.suspended(20.));
        policy.off_route = false;
        assert!(!policy.suspended(22.01));
    }

    const FRESH: Service = Service {
        seen: true,
        alive: true,
        valid: true,
        receive_time: 100.,
    };

    /// `SM` of selfdrive/carrot/tests/test_signal_road_policy.py at t = 100.
    fn policy(category: u8, hda: bool) -> RoadPolicy<'static> {
        RoadPolicy {
            service: FRESH,
            schema_version: 1,
            connected: true,
            session_id: "test",
            navigation_present: true,
            lane_present: true,
            road_category_valid: true,
            road_category: category,
            received_mono_ns: 100_000_000_000,
            car_state: FRESH,
            can_valid: true,
            hda_motorway: hda,
            ..RoadPolicy::default()
        }
    }

    #[test]
    fn explicit_road_class() {
        for (category, expected) in [(0, true), (1, true), (2, false), (8, false), (12, false)] {
            assert_eq!(policy(category, false).suspended(100.), expected);
        }
    }

    #[test]
    fn hda_motorway_only_when_carrot_navi_cannot_say() {
        let unseen = |hda| {
            let mut policy = policy(0, hda);
            policy.service.seen = false;
            policy.suspended(100.)
        };
        assert!(unseen(true));
        assert!(!unseen(false));
        let mut stale = policy(0, true);
        stale.service.receive_time = 97.;
        assert!(stale.suspended(100.));
        // carrotNavi says "not a motorway": the HDA class does not override it
        assert!(!policy(8, true).suspended(100.));
        assert!(policy(0, false).suspended(100.));
    }

    #[test]
    fn unknown_carrot_navi_data_never_means_motorway_by_itself() {
        let edits: [fn(&mut RoadPolicy<'static>); 12] = [
            |p| p.service.seen = false,
            |p| p.service.valid = false,
            |p| p.service.alive = false,
            |p| p.connected = false,
            |p| p.session_id = "",
            |p| p.schema_version = 0,
            |p| p.off_route = true,
            |p| p.lane_present = false,
            |p| p.road_category_valid = false,
            |p| p.service.receive_time = 97.,
            |p| p.received_mono_ns = 89_000_000_000,
            |p| p.received_mono_ns = 0,
        ];
        for edit in edits {
            let mut policy = policy(0, false);
            edit(&mut policy);
            assert_eq!(policy.navi_motorway(100.), None);
            assert!(!policy.suspended(100.));
        }
        for future in [101., 100.5] {
            let mut policy = policy(0, false);
            policy.service.receive_time = future;
            assert!(!policy.suspended(100.), "message from the future");
        }
        let mut policy = policy(0, false);
        policy.received_mono_ns = 101_000_000_000;
        assert!(!policy.suspended(100.), "lane item from the future");
    }

    #[test]
    fn stock_road_fallback_requires_fresh_valid_car_state() {
        let fallback = |edit: fn(&mut RoadPolicy<'static>)| {
            let mut policy = policy(0, true);
            policy.connected = false;
            policy.car_state.receive_time = 99.9;
            edit(&mut policy);
            policy.suspended(100.)
        };
        assert!(fallback(|_| {}));
        assert!(!fallback(|p| p.car_state.receive_time = 99.0), "stale");
        assert!(!fallback(|p| p.car_state.receive_time = 101.0), "future");
        assert!(!fallback(|p| p.car_state.valid = false));
        assert!(!fallback(|p| p.car_state.alive = false));
        assert!(!fallback(|p| p.car_state.seen = false));
        assert!(!fallback(|p| p.can_valid = false));
    }
}
