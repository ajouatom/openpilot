//! carrot_serv ATC targets: the adaptive speed on controlled-access roads,
//! its approach latch, the road class it is chosen on, and the freeway fork
//! left that stays on the main line.
use super::CarState;
use crate::sources::{Snapshot, Source};
use serde::Serialize;

/// Keep at least this share of the approach speed through the maneuver.
pub const ADAPTIVE_KEEP_RATIO: f64 = 0.8;
/// Never target below this on controlled-access roads (km/h).
pub const ADAPTIVE_MIN_KPH: f64 = 50.;
/// The floor also scales with the main road's limit before the maneuver:
/// 110 -> 66, 100 -> 60, 90 -> 54, <= 83 -> 50 km/h.
pub const ADAPTIVE_MAIN_LIMIT_RATIO: f64 = 0.6;
/// The approach speed is frozen inside this distance (m), before ATC brakes.
pub const APPROACH_LATCH_DIST_M: f64 = 400.;
/// A junction this far (m) before the TBT point belongs to it.
pub const EXIT_TAPER_TBT_MAX_GAP_M: f64 = 200.;

/// max(ADAPTIVE_MIN_KPH, 0.6 x main limit, 0.8 x approach).
pub fn adaptive_speed(approach_kph: f64, main_limit_kph: f64) -> f64 {
    let floor = ADAPTIVE_MIN_KPH.max(ADAPTIVE_MAIN_LIMIT_RATIO * main_limit_kph);
    floor.max(ADAPTIVE_KEEP_RATIO * approach_kph)
}

/// carrot_serv atc_highway: with a navigation app, only its explicit and
/// fresh road class 0-1 (carrotNavi `navi_motorway`, a legacy roadcate); an
/// app that went quiet still owns ATC; without one, the stock HDA class.
pub fn highway(owner: Option<&Snapshot>, route_connected: bool, car: Option<&CarState>) -> bool {
    match owner {
        Some(s) => {
            s.control.road_category_valid
                && matches!(s.control.road_category, Some(0 | 1))
                && !(s.source == Source::CarrotNaviV2 && s.control.off_route)
        }
        None if route_connected => false,
        None => car.is_some_and(|c| c.can_valid && c.vehicle_navi_controlled_access_road),
    }
}

/// `_atc_approach_speed`: the speed the car carried into the maneuver and
/// the main road's limit, frozen once ATC braking may have begun so the
/// target does not chase the car's own deceleration (acceleration, e.g. out
/// of a tollgate, still raises it).
#[derive(Clone, Debug, Default, Serialize)]
pub struct Approach(Option<(i64, f64, f64, f64)>);

impl Approach {
    /// (approach km/h, main road limit km/h); `latch` false (the next
    /// maneuver) gives the current values and keeps no state.
    pub fn update(
        &mut self,
        turn_info: i64,
        distance: f64,
        v_ego_kph: f64,
        road: f64,
        latch: bool,
    ) -> (f64, f64) {
        if !latch {
            return (v_ego_kph, road);
        }
        match &mut self.0 {
            Some(p) if p.0 == turn_info && distance > 0. && distance <= p.1 + 50. => {
                p.1 = distance;
                p.2 = if distance > APPROACH_LATCH_DIST_M {
                    v_ego_kph
                } else {
                    p.2.max(v_ego_kph)
                };
                p.3 = p.3.max(road);
                (p.2, p.3)
            }
            p => {
                *p = Some((turn_info, distance, v_ego_kph, road));
                (v_ego_kph, road)
            }
        }
    }
}

/// `_atc_keep_left_mainline`: a freeway fork left while stock navigation puts
/// the diverging road on the right, near this TBT point, keeps the route on
/// the main line (000003c7: 105 -> 85 km/h for nothing). Only on the main
/// line itself (a split on an IC/JC ramp keeps its slowdown, 000003d0), and
/// latched for the guidance so an unknown side near the gore keeps it.
#[derive(Clone, Debug, Default, Serialize)]
pub struct KeepMainline(Option<(i64, f64, bool)>);

impl KeepMainline {
    pub fn update(
        &mut self,
        car: &CarState,
        turn_info: i64,
        distance: f64,
        on_mainline: bool,
    ) -> bool {
        let latch = match &mut self.0 {
            Some(l) if l.0 == turn_info && distance > 0. && distance <= l.1 + 50. => l,
            l => l.insert((turn_info, distance, false)),
        };
        latch.1 = distance;
        if turn_info != 3 || !on_mainline || !car.can_valid {
            latch.2 = false;
            return false;
        }
        let (jtype, jside) = (
            car.vehicle_navi_junction_type,
            car.vehicle_navi_junction_side,
        );
        if jtype == 1 && jside == 1 {
            latch.2 = false;
        } else if !latch.2
            && jtype == 1
            && jside == 2
            && !car.vehicle_navi_curve_is_ramp
            && (0. ..=EXIT_TAPER_TBT_MAX_GAP_M)
                .contains(&(distance - car.vehicle_navi_junction_distance))
        {
            latch.2 = true;
        }
        latch.2
    }
}

#[cfg(test)]
mod tests {
    use super::{highway, CarState};
    use crate::sources::{Control, Lifecycle, Snapshot, Source};

    fn snapshot(source: Source, category: Option<i64>, valid: bool) -> Snapshot {
        Snapshot {
            source,
            session_id: "s".into(),
            sequence: 1,
            lifecycle: Lifecycle::Guiding,
            received_mono_s: 0.,
            activation_epoch: 0,
            control: Control {
                road_category: category,
                road_category_valid: valid,
                ..Control::default()
            },
            owner_received_mono_s: None,
            original_json: None,
        }
    }

    /// test_legacy_atc_requires_explicit_recent_road_category and
    /// signal_road_policy.navi_motorway
    #[test]
    fn only_an_explicit_road_class_is_a_highway() {
        for (category, valid, expected) in [
            (Some(0), true, true),
            (Some(1), true, true),
            (Some(5), true, false),
            (None, false, false),
            (Some(0), false, false),
        ] {
            for source in [Source::TmapLegacy, Source::CarrotNaviV2] {
                let s = snapshot(source, category, valid);
                assert_eq!(
                    highway(Some(&s), true, None),
                    expected,
                    "{category:?} {valid}"
                );
            }
        }
        let mut off_route = snapshot(Source::CarrotNaviV2, Some(0), true);
        off_route.control.off_route = true;
        assert!(!highway(Some(&off_route), true, None));
        let stock = CarState {
            can_valid: true,
            vehicle_navi_controlled_access_road: true,
            ..CarState::default()
        };
        assert!(highway(None, false, Some(&stock)));
        assert!(
            !highway(None, true, Some(&stock)),
            "a quiet app still owns it"
        );
        assert!(!highway(None, false, None));
    }
}
