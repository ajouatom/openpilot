//! carrot_serv ATC targets: the adaptive speed on controlled-access roads,
//! its approach latch, the road class it is chosen on, and the freeway fork
//! left that stays on the main line.
use super::CarState;
use crate::sources::{Selection, Source};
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
/// Stock/CarPlay slight left (0x47, 0x0D) and right (0x42, 0x51, 0x2C) are
/// no 90 deg corners: at least this (km/h, up to the road limit).
pub const SLIGHT_TURN_MIN_KPH: f64 = 40.;
pub const SLIGHT_TURN_DISPLAY_TYPES: [u8; 5] = [0x47, 0x42, 0x51, 0x2C, 0x0D];
/// A confirmed exit taper reaches the ramp speed this much earlier (s).
pub const RAMP_TAPER_LEAD_S: f64 = 2.;
/// City turns by the junction angle mapsd measures: sharp keeps the turn
/// speed, moderate eases toward 40 km/h, shallow barely slows.
const TURN_SHARP_DEG: f64 = 70.;
const TURN_MODERATE_DEG: f64 = 30.;
const TURN_SHALLOW_DEG: f64 = 15.;
const TURN_MODERATE_KPH: f64 = 40.;

/// carrot_serv `atc_city_turn_speed` (angle None = unknown).
pub fn city_turn_speed(
    angle: Option<f64>,
    turn_speed: f64,
    road_speed: f64,
    approach_kph: f64,
) -> f64 {
    let Some(angle) = angle.filter(|a| *a < TURN_SHARP_DEG) else {
        return turn_speed;
    };
    let target = if angle >= TURN_MODERATE_DEG {
        super::turn::interpolate(
            angle,
            &[TURN_MODERATE_DEG, TURN_SHARP_DEG],
            &[TURN_MODERATE_KPH, turn_speed],
        )
    } else {
        let near = TURN_MODERATE_KPH.max(ADAPTIVE_KEEP_RATIO * approach_kph);
        super::turn::interpolate(
            angle,
            &[TURN_SHALLOW_DEG, TURN_MODERATE_DEG],
            &[near, TURN_MODERATE_KPH],
        )
    };
    let target = if road_speed > 0. {
        target.min(road_speed)
    } else {
        target
    };
    turn_speed.max(target)
}

/// carrot_serv `_atc_confirmed_exit_taper`: the armed ramp profile, the
/// junction on the fork's side within 200 m of the TBT point and before the
/// curve, and the car in the exit lane (or next to it).
pub fn confirmed_exit_taper(
    car: &CarState,
    curve_enabled: bool,
    turn_info: i64,
    tbt_distance: f64,
) -> bool {
    if !car.can_valid
        || !matches!(turn_info, 3 | 4)
        || !car.vehicle_navi_curve_is_ramp
        || !curve_enabled
        || car.vehicle_navi_junction_type != 1
        || i64::from(car.vehicle_navi_junction_side) != turn_info - 2
    {
        return false;
    }
    let taper = car.vehicle_navi_junction_distance;
    if !((0. ..=EXIT_TAPER_TBT_MAX_GAP_M).contains(&(tbt_distance - taper))
        && 0. <= taper
        && taper < car.vehicle_navi_curve_distance)
    {
        return false;
    }
    let lane = i64::from(car.vehicle_navi_current_lane);
    let count = i64::from(car.vehicle_navi_lane_count);
    let exit = i64::from(car.vehicle_navi_junction_lane);
    if !(1 <= lane && lane <= count && count < 15) {
        return false;
    }
    if turn_info == 3 {
        lane <= 2 && exit == 1
    } else {
        (exit == count || exit == count + 1) && exit - lane <= 1
    }
}

/// max(ADAPTIVE_MIN_KPH, 0.6 x main limit, 0.8 x approach).
pub fn adaptive_speed(approach_kph: f64, main_limit_kph: f64) -> f64 {
    let floor = ADAPTIVE_MIN_KPH.max(ADAPTIVE_MAIN_LIMIT_RATIO * main_limit_kph);
    floor.max(ADAPTIVE_KEEP_RATIO * approach_kph)
}

/// carrot_serv atc_highway: with a navigation app, only its explicit and
/// fresh road class 0-1 (carrotNavi `navi_motorway`: its last message at most
/// 2 s old, connected and with a session, not just within the 10 s lease; a
/// legacy roadcate); an app that went quiet still owns ATC; without one, the
/// stock HDA class.
pub fn highway(owner: Option<&Selection>, route_connected: bool, car: Option<&CarState>) -> bool {
    match owner.and_then(|o| o.snapshot.as_ref().map(|s| (s, o))) {
        Some((s, o)) => {
            // accept_v2 records connected=false, an empty sessionId and a
            // dead carrotNavi service as a transport loss of the session.
            s.control.road_category_valid
                && matches!(s.control.road_category, Some(0 | 1))
                && !(s.source == Source::CarrotNaviV2
                    && (s.control.off_route
                        || o.transport_loss_age_s.is_some()
                        || o.owner_age_s.is_none_or(|age| age > 2.)))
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
    use super::{city_turn_speed, confirmed_exit_taper, highway, CarState};

    /// test_atc_city_turn_speed_follows_junction_angle
    #[test]
    fn a_city_turn_follows_its_junction_angle() {
        for (angle, road, approach, expected) in [
            (None, 60., 60., 25.),
            (Some(90.), 60., 60., 25.),
            (Some(70.), 60., 60., 25.),
            (Some(50.), 60., 60., 32.5),
            (Some(30.), 60., 60., 40.),
            (Some(22.5), 60., 60., 44.),
            (Some(10.), 60., 60., 48.),
            (Some(10.), 30., 60., 30.),
            (Some(10.), 60., 40., 40.),
        ] {
            let speed = city_turn_speed(angle, 25., road, approach);
            assert!((speed - expected).abs() < 1e-9, "{angle:?}: {speed}");
        }
    }

    /// test_armed_ramp_speed_anticipates_only_the_confirmed_exit_taper
    #[test]
    fn only_a_confirmed_exit_taper_advances_the_ramp_speed() {
        for (turn, side, lane, taper, expected) in [
            (4, 2, 4, 130., true),
            (3, 1, 1, 130., true),
            (4, 1, 4, 130., false),
            (4, 2, 2, 130., false),
            (4, 2, 4, 10., false),
        ] {
            let car = CarState {
                can_valid: true,
                vehicle_navi_curve_is_ramp: true,
                vehicle_navi_curve_distance: 415.,
                vehicle_navi_junction_type: 1,
                vehicle_navi_junction_side: side,
                vehicle_navi_junction_distance: taper,
                vehicle_navi_junction_lane: if side == 2 { 5 } else { 1 },
                vehicle_navi_current_lane: lane,
                vehicle_navi_lane_count: 4,
                ..CarState::default()
            };
            assert_eq!(
                confirmed_exit_taper(&car, true, turn, 285.),
                expected,
                "{turn} {side} {lane} {taper}"
            );
            assert!(!confirmed_exit_taper(&car, false, turn, 285.));
        }
    }
    use crate::sources::{Control, Lifecycle, Selection, Snapshot, Source};

    fn selection(snapshot: Snapshot) -> Selection {
        Selection {
            snapshot: Some(snapshot),
            reason: "activated",
            owner_age_s: Some(0.),
            safety_age_s: None,
            road_category_age_s: None,
            projection_revision: 0,
            transport_loss_age_s: None,
            secondary_safety_age_s: None,
        }
    }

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
                    highway(Some(&selection(s)), true, None),
                    expected,
                    "{category:?} {valid}"
                );
            }
        }
        let mut off_route = snapshot(Source::CarrotNaviV2, Some(0), true);
        off_route.control.off_route = true;
        assert!(!highway(Some(&selection(off_route)), true, None));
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

    /// test_legacy_atc_requires_explicit_recent_road_category: a legacy
    /// `"roadcate": null` reads 8 for ATC (`_i(None, 8)`) but 0 for the bump.
    #[test]
    fn a_legacy_null_road_class_is_no_highway() {
        for (packet, category, expected) in [
            (r#"{"nRoadLimitSpeed": 100, "roadcate": 1}"#, Some(1), true),
            (
                r#"{"nRoadLimitSpeed": 100, "roadcate": null}"#,
                Some(0),
                false,
            ),
            (r#"{"nRoadLimitSpeed": 100}"#, None, false),
        ] {
            let data: serde_json::Value = serde_json::from_str(packet).unwrap();
            let mut s = snapshot(Source::TmapLegacy, None, false);
            s.control = crate::navigation::parse_legacy(&data, 0.).unwrap().control;
            assert_eq!(s.control.road_category, category, "{packet}");
            assert_eq!(
                highway(Some(&selection(s)), true, None),
                expected,
                "{packet}"
            );
        }
    }

    /// signal_road_policy.navi_motorway: carrotNavi's road class counts only
    /// while its last message is at most 2 s old, connected and with a
    /// session; the 10 s owner lease keeps the snapshot, not the highway.
    #[test]
    fn only_a_live_carrot_navi_road_class_is_a_highway() {
        use crate::navigation::{v2::Payload, NavigationRuntime};
        let highway_at = |nav: &mut NavigationRuntime, now: f64| {
            highway(Some(&nav.select(now, None).unwrap().selection), true, None)
        };
        let mut live = Payload {
            schema_version: 1,
            connected: true,
            session_id: "s".into(),
            ..Payload::default()
        };
        live.navigation_status.meta.present = true;
        live.navigation_status.guidance_active = true;
        live.lane_current.meta.present = true;
        live.lane_current.road_category_valid = true;
        let mut disconnected = live.clone();
        disconnected.connected = false;
        let mut no_session = live.clone();
        no_session.session_id.clear();
        let mut nav = NavigationRuntime::default();
        assert!(nav.accept_v2(live.clone(), 10.));
        assert!(highway_at(&mut nav, 12.), "fresh");
        assert!(!highway_at(&mut nav, 12.1), "quiet for over 2 s");
        for (now, lost) in [(13., disconnected), (14., no_session)] {
            assert!(nav.accept_v2(live.clone(), now));
            assert!(highway_at(&mut nav, now), "{now}");
            assert!(!nav.accept_v2(lost, now + 0.5));
            assert!(!highway_at(&mut nav, now + 0.5), "{now}");
        }
        assert!(nav.accept_v2(live, 15.));
        assert!(nav.v2_transport_lost(15.5));
        assert!(!highway_at(&mut nav, 15.5), "carrotNavi gone");
    }
}
