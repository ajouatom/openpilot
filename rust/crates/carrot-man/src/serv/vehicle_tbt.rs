//! carrot_serv `_apply_vehicle_navi_tbt`: with VehicleNaviRouteDrive on and
//! no external navigation, Mapbox route or destination guidance, the stock
//! navigation's turn guidance (CAN 0x2A3 / ADASIS, decoded by card into
//! carState.vehicleNaviTurn*) drives ATC and navInstructionCarrot.
use super::{CarState, CarrotServ};

/// 0x2A3 display types that cancel a held turn (route cancelled, rerouted,
/// compass, arrived, ...).
const CANCEL_DISPLAY_TYPES: [u8; 5] = [0x00, 0x02, 0x03, 0x08, 0x09];
/// Stock/CarPlay highway off-ramp exits.
const OFF_RAMP_DISPLAY_TYPES: [u8; 5] = [0xA4, 0x11, 0x51, 0x93, 0x95];
/// A close city turn is held this far past its point (m) ...
const HOLD_PAST_M: f64 = -35.;
/// ... for at most this long (s).
const HOLD_S: f64 = 8.;

#[derive(Clone, Debug)]
struct Hold {
    turn_info: i64,
    display_type: u8,
    dist_m: f64,
    expires: f64,
}

/// Straight or roundabout guidance without ATC (navInstructionCarrot only).
#[derive(Clone, Debug)]
pub struct Guidance {
    pub kind: &'static str,
    pub modifier: &'static str,
    pub distance: f64,
    pub label: &'static str,
}

#[derive(Clone, Debug, Default)]
pub struct VehicleTbt {
    /// Stock TBT drives xTurnInfo now (carrotMan vehicleNaviAtcActive).
    pub active: bool,
    pub display_type: u8,
    hold: Option<Hold>,
    pub guidance: Option<Guidance>,
}

/// An off-ramp exit display (0x2C only for a right turn or fork).
pub fn off_ramp(display_type: u8, turn_info: i64) -> bool {
    OFF_RAMP_DISPLAY_TYPES.contains(&display_type)
        || (display_type == 0x2C && matches!(turn_info, 2 | 4))
}

fn pick(lang: &str, ko: &'static str, en: &'static str, zh: &'static str) -> &'static str {
    match lang {
        "ko" => ko,
        "zh" => zh,
        _ => en,
    }
}

/// `_vehicle_navi_tbt_label`: szTBTMainText for a stock maneuver.
pub fn label(display_type: u8, turn_info: i64, lang: &str) -> &'static str {
    if matches!(display_type, 0x47 | 0x0D) && turn_info == 1 {
        return pick(lang, "좌측 방향", "Slight left", "向左前方");
    }
    if off_ramp(display_type, turn_info) {
        return pick(lang, "우측 출구", "Right exit", "右侧出口");
    }
    if display_type == 0xA1 {
        return pick(lang, "고속도로 진입", "Highway entry", "进入高速");
    }
    match turn_info {
        1 => pick(lang, "좌회전", "Left turn", "左转"),
        2 => pick(lang, "우회전", "Right turn", "右转"),
        3 => pick(lang, "좌측 분기", "Left fork", "左侧分岔"),
        4 => pick(lang, "우측 분기", "Right fork", "右侧分岔"),
        6 => pick(lang, "톨게이트", "Tollgate", "收费站"),
        7 => pick(lang, "유턴", "U-turn", "掉头"),
        8 => pick(lang, "목적지", "Destination", "目的地"),
        _ => "",
    }
}

/// `_vehicle_navi_tbt_maneuver`: (type, modifier) for navInstructionCarrot.
pub fn maneuver(display_type: u8, turn_info: i64) -> Option<(&'static str, &'static str)> {
    if matches!(display_type, 0x47 | 0x0D) && turn_info == 1 {
        return Some(("turn", "slight left"));
    }
    if off_ramp(display_type, turn_info) {
        return Some(("off ramp", "right"));
    }
    if display_type == 0xA1 {
        return Some(("on ramp", "right"));
    }
    Some(match turn_info {
        1 => ("turn", "left"),
        2 => ("turn", "right"),
        3 => ("fork", "left"),
        4 => ("fork", "right"),
        6 => ("notification", "straight"),
        7 => ("turn", "uturn"),
        8 => ("arrive", "straight"),
        _ => return None,
    })
}

/// ROUNDABOUT_GUIDANCE: (modifier, label, also in STOCK_ROUNDABOUT_GUIDANCE).
fn roundabout(display_type: u8, lang: &str) -> Option<(&'static str, &'static str, bool)> {
    Some(match display_type {
        0x43 => (
            "right",
            pick(lang, "회전교차로 출구", "Roundabout exit", "环岛出口"),
            true,
        ),
        0x60 | 0x69 => (
            "",
            pick(lang, "회전교차로 진입", "Enter roundabout", "进入环岛"),
            true,
        ),
        0x44 => (
            "right",
            pick(
                lang,
                "회전교차로 우측 연결로",
                "Roundabout right bypass",
                "环岛右侧连接道",
            ),
            false,
        ),
        0x45 => (
            "left",
            pick(
                lang,
                "회전교차로 좌측 방향 출구",
                "Roundabout exit to the left",
                "环岛左侧出口",
            ),
            false,
        ),
        0x66 => (
            "",
            pick(
                lang,
                "회전교차로 통과",
                "Continue through roundabout",
                "通过环岛",
            ),
            false,
        ),
        _ => return None,
    })
}

impl CarrotServ {
    /// `_apply_vehicle_navi_tbt`. Hyundai/Kia 0x2A3 often switches to the next
    /// far maneuver 0-20 m before the junction, so a close city turn (1, 2)
    /// is held to -35 m or 8 s unless the route is cancelled, rerouted or a
    /// stock roundabout comes near; CarPlay's 0 m stuck distance never re-arms
    /// the hold. Called after the navd (Mapbox) instruction is applied.
    pub(super) fn apply_vehicle_tbt(
        &mut self,
        car: Option<&CarState>,
        delta: f64,
        now: f64,
        mapbox_active: bool,
    ) {
        self.vehicle_tbt.guidance = None;
        let car = match car {
            Some(car)
                if self.settings.vehicle_navi_route_drive
                    && !self.speed.external_active
                    && !mapbox_active
                    && self.nav.turn_info < 0
                    && self.nav.goal_distance <= 0. =>
            {
                car
            }
            _ => {
                self.vehicle_tbt.hold = None;
                self.vehicle_tbt.display_type = 0;
                if self.vehicle_tbt.active {
                    if !self.speed.external_active && self.nav.turn_info < 0 {
                        self.nav.main_text.clear();
                    }
                    self.vehicle_tbt.active = false;
                }
                return;
            }
        };
        let turn_info = car.vehicle_navi_turn_info;
        let turn_dist = car.vehicle_navi_turn_distance;
        let display_type = car.vehicle_navi_turn_display_type;
        // ADASIS owns its bounded intersection hold and route-reset lifecycle.
        let horizon = car.vehicle_navi_turn_source == 2;
        if horizon {
            self.vehicle_tbt.hold = None;
        }
        let lang = self.settings.language.clone();
        let mut hold = self.vehicle_tbt.hold.take();
        if let Some(h) = hold.as_mut() {
            let roundabout_near = turn_info == 10
                && roundabout(display_type, &lang).is_some_and(|r| r.2)
                && turn_dist <= 60.;
            let advanced = !CANCEL_DISPLAY_TYPES.contains(&display_type)
                && (turn_info != h.turn_info || turn_dist > 45_f64.max(h.dist_m + 40.));
            if advanced && !roundabout_near {
                h.dist_m -= delta.max(0.);
                if h.dist_m > HOLD_PAST_M && now < h.expires {
                    self.set_stock_turn(h.turn_info, h.dist_m, h.display_type, &lang);
                    self.vehicle_tbt.hold = hold;
                    return;
                }
            }
        }
        let horizon_close =
            horizon && matches!(turn_info, 1 | 2) && HOLD_PAST_M < turn_dist && turn_dist < 0.;
        if (1..=8).contains(&turn_info) && (turn_dist >= 0. || horizon_close) {
            self.set_stock_turn(turn_info, turn_dist, display_type, &lang);
            if !horizon && matches!(turn_info, 1 | 2) && turn_dist <= 35. {
                self.vehicle_tbt.hold = Some(match hold {
                    // CAN stuck at 0 m (CarPlay, 000003a2 seg 36): keep counting down.
                    Some(mut h)
                        if turn_dist <= 0.
                            && h.turn_info == turn_info
                            && h.display_type == display_type =>
                    {
                        h.dist_m = h.dist_m.min(0.) - delta.max(0.);
                        h
                    }
                    _ => Hold {
                        turn_info,
                        display_type,
                        dist_m: turn_dist,
                        expires: now + HOLD_S,
                    },
                });
            }
        } else {
            if self.vehicle_tbt.active {
                self.nav.main_text.clear();
                self.vehicle_tbt.active = false;
            }
            self.vehicle_tbt.display_type = 0;
            self.vehicle_tbt.guidance = if turn_info == 9 && turn_dist >= 0. {
                Some(Guidance {
                    kind: "continue",
                    modifier: "straight",
                    distance: turn_dist,
                    label: "",
                })
            } else if turn_info == 10 && turn_dist >= 0. {
                roundabout(display_type, &lang).map(|(modifier, label, _)| Guidance {
                    kind: "roundabout",
                    modifier,
                    distance: turn_dist,
                    label,
                })
            } else {
                None
            };
        }
    }

    fn set_stock_turn(&mut self, turn_info: i64, distance: f64, display_type: u8, lang: &str) {
        self.nav.turn_info = turn_info;
        self.nav.x_turn_distance = distance;
        self.vehicle_tbt.display_type = display_type;
        self.nav.main_text = label(display_type, turn_info, lang).into();
        self.main_text_python_json = None;
        self.vehicle_tbt.active = true;
    }

    /// carrot_serv `_atc_ramp_fork_speed`: the speed at a freeway fork that
    /// still reaches the exit ramp's curve target, from the stock 0x098 ramp
    /// profile (or a stock route's own curve past the fork), else mapsd's
    /// Mapbox ramp curves. Kept for the maneuver once known. The armed
    /// profile's curves may lie before the TBT point (0000035d s139).
    pub(super) fn ramp_fork_speed(
        &mut self,
        car: &CarState,
        turn_info: i64,
        distance: f64,
        approach: f64,
        highway: bool,
    ) -> Option<f64> {
        let s = &self.settings;
        let (end, decel) = (s.vehicle_curve_control_end, s.deceleration);
        let at_fork = |curve: f64, target: f64| {
            super::speed::current_speed((curve - distance).max(0.), (target, end), decel)
        };
        let curve_dist = car.vehicle_navi_curve_distance.max(0.);
        let curve_speed = car.vehicle_navi_curve_speed;
        let ramp = car.vehicle_navi_curve_is_ramp;
        let path8 = (!highway || car.vehicle_navi_curve_route_active)
            && !ramp
            && curve_speed > 0.
            && curve_dist > distance;
        let tbt = self.vehicle_tbt.active && distance > 0.;
        let speed = if tbt && (ramp || path8) && self.vehicle_curve_enabled(car) {
            let target = s
                .curve_lower_limit
                .max(curve_speed * s.vehicle_curve_speed_factor);
            Some(approach.max(target).min(at_fork(curve_dist, target)))
        } else if tbt && !self.map_ramp.curves.is_empty() {
            let curves = &self.map_ramp.curves;
            let lowest = curves.iter().map(|c| c.1).fold(f64::INFINITY, f64::min);
            let reach = curves
                .iter()
                .map(|&(d, t)| at_fork(d, t))
                .fold(f64::INFINITY, f64::min);
            Some(approach.max(lowest).min(reach))
        } else {
            None
        };
        let latch = match &mut self.ramp_fork {
            Some(l) if l.0 == turn_info && distance > 0. && distance <= l.1 + 50. => l,
            l => l.insert((turn_info, distance, None)),
        };
        latch.1 = distance;
        if speed.is_some() {
            latch.2 = speed;
        }
        latch.2
    }
}

#[cfg(test)]
mod tests {
    use super::{label, maneuver, CarState, CarrotServ};
    use crate::serv::settings::Settings;

    fn serv() -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":1,"school_control":false,"camera_control_mode":1,"safety_factor":1.,"deceleration":1.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":25.,"auto_turn_map_change":0,"auto_turn_control":2,"auto_turn_end":6.,"curve_lower_limit":30.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"ko"})).unwrap();
        settings.vehicle_navi_route_drive = true;
        CarrotServ::new(settings)
    }

    fn stock(turn_info: i64, distance: f64, display_type: u8) -> CarState {
        CarState {
            vehicle_navi_turn_info: turn_info,
            vehicle_navi_turn_distance: distance,
            vehicle_navi_turn_display_type: display_type,
            ..CarState::default()
        }
    }

    /// The navd block resets xTurnInfo every tick before the stock TBT.
    fn apply(s: &mut CarrotServ, car: &CarState, delta: f64, now: f64) {
        s.nav.turn_info = -1;
        s.apply_vehicle_tbt(Some(car), delta, now, false);
    }

    /// carrot_serv test_carrot_serv_vehicle_navi_atc_gating_and_priority
    #[test]
    fn stock_tbt_sets_the_turn_only_when_allowed() {
        let mut s = serv();
        s.settings.vehicle_navi_route_drive = false;
        apply(&mut s, &stock(4, 220., 0xA4), 0., 0.);
        assert_eq!((s.nav.turn_info, s.nav.main_text.as_str()), (-1, ""));
        s.settings.vehicle_navi_route_drive = true;
        apply(&mut s, &stock(4, 220., 0xA4), 0., 0.);
        assert_eq!(
            (
                s.nav.turn_info,
                s.nav.x_turn_distance,
                s.nav.main_text.as_str()
            ),
            (4, 220., "우측 출구")
        );
        assert!(s.vehicle_tbt.active);
        apply(&mut s, &stock(7, 35., 0x48), 0., 0.);
        assert_eq!((s.nav.turn_info, s.nav.main_text.as_str()), (7, "유턴"));
        // a navd (Mapbox) turn, an external navigation or a destination keep theirs
        s.nav.turn_info = 1;
        s.apply_vehicle_tbt(Some(&stock(7, 35., 0x48)), 0., 0., false);
        assert_eq!(s.nav.turn_info, 1);
        assert!(!s.vehicle_tbt.active);
        s.speed.external_active = true;
        s.nav.turn_info = -1;
        s.nav.main_text = "External Tmap".into();
        s.apply_vehicle_tbt(Some(&stock(7, 35., 0x48)), 0., 0., false);
        assert_eq!(
            (s.nav.turn_info, s.nav.main_text.as_str()),
            (-1, "External Tmap")
        );
        s.speed.external_active = false;
        s.apply_vehicle_tbt(Some(&stock(2, 120., 0x43)), 0., 0., true);
        assert!(!s.vehicle_tbt.active, "Mapbox guidance first");
        // clearing the TBT clears its text
        s.nav.main_text.clear();
        apply(&mut s, &stock(2, 120., 0x43), 0., 0.);
        assert_eq!(s.nav.main_text, "우회전");
        apply(&mut s, &stock(-1, 0., 0x08), 0., 0.);
        assert_eq!(s.nav.main_text, "");
        assert!(!s.vehicle_tbt.active);
    }

    #[test]
    fn a_close_city_turn_is_held_through_the_junction() {
        let mut s = serv();
        apply(&mut s, &stock(2, 15., 0x43), 1., 0.);
        assert_eq!((s.nav.turn_info, s.nav.x_turn_distance), (2, 15.));
        // 0x2A3 jumps early to the next maneuver (U-turn 900 m): keep the turn
        apply(&mut s, &stock(7, 900., 0x48), 10., 0.1);
        assert_eq!(
            (
                s.nav.turn_info,
                s.nav.x_turn_distance,
                s.nav.main_text.as_str()
            ),
            (2, 5., "우회전")
        );
        apply(&mut s, &stock(7, 900., 0x48), 15., 0.2);
        assert_eq!((s.nav.turn_info, s.nav.x_turn_distance), (2, -10.));
        // past -35 m: the next maneuver
        apply(&mut s, &stock(7, 900., 0x48), 30., 0.3);
        assert_eq!(
            (
                s.nav.turn_info,
                s.nav.x_turn_distance,
                s.nav.main_text.as_str()
            ),
            (7, 900., "유턴")
        );
        // a reroute (0x09) cancels a hold at once
        apply(&mut s, &stock(1, 10., 0x46), 1., 1.);
        apply(&mut s, &stock(-1, 0., 0x09), 2., 1.1);
        assert_eq!(s.nav.turn_info, -1);
        assert!(s.vehicle_tbt.hold.is_none());
        // CAN stuck at 0 m for 50 m must not re-arm the hold
        apply(&mut s, &stock(2, 5., 0x43), 1., 2.);
        for i in 0..10 {
            apply(&mut s, &stock(2, 0., 0x43), 5., 2.1 + f64::from(i) * 0.1);
            assert_eq!(s.nav.turn_info, 2);
        }
        apply(&mut s, &stock(7, 175., 0x48), 1., 3.2);
        assert_eq!((s.nav.turn_info, s.nav.x_turn_distance), (7, 175.));
        assert!(s.vehicle_tbt.hold.is_none());
        // the hold expires after 8 s
        apply(&mut s, &stock(2, 20., 0x43), 0., 10.);
        apply(&mut s, &stock(7, 900., 0x48), 0., 18.1);
        assert_eq!(s.nav.turn_info, 7);
    }

    /// test_roundabout_guidance_does_not_enable_atc and the 0x41 CarPlay straight
    #[test]
    fn straight_and_roundabout_guidance_publish_without_atc() {
        for (code, modifier) in [
            (0x44, "right"),
            (0x45, "left"),
            (0x66, ""),
            (0x43, "right"),
            (0x60, ""),
            (0x69, ""),
        ] {
            let mut s = serv();
            if matches!(code, 0x43 | 0x60 | 0x69) {
                apply(&mut s, &stock(2, 15., 0x43), 0., 0.);
                assert!(s.vehicle_tbt.active);
            }
            apply(&mut s, &stock(10, 12., code), 0., 0.1);
            assert_eq!(s.nav.turn_info, -1, "{code:#x}");
            assert!(!s.vehicle_tbt.active);
            let g = s.vehicle_tbt.guidance.clone().expect("roundabout guidance");
            assert_eq!(
                (g.kind, g.modifier, g.distance),
                ("roundabout", modifier, 12.)
            );
            assert!(!g.label.is_empty());
            apply(&mut s, &stock(-1, 0., 0), 0., 0.2);
            assert!(s.vehicle_tbt.guidance.is_none());
        }
        let mut s = serv();
        apply(&mut s, &stock(9, 1200., 0x41), 0., 0.);
        assert_eq!(s.nav.turn_info, -1);
        let g = s.vehicle_tbt.guidance.clone().expect("straight guidance");
        assert_eq!(
            (g.kind, g.modifier, g.distance),
            ("continue", "straight", 1200.)
        );
    }

    #[test]
    fn labels_and_maneuvers_follow_the_display_type() {
        assert_eq!(maneuver(0x46, 1), Some(("turn", "left")));
        assert_eq!(maneuver(0x43, 2), Some(("turn", "right")));
        assert_eq!(maneuver(0xA4, 4), Some(("off ramp", "right")));
        assert_eq!(maneuver(0x41, 3), Some(("fork", "left")));
        assert_eq!(maneuver(0x93, 4), Some(("off ramp", "right")));
        assert_eq!(maneuver(0x47, 1), Some(("turn", "slight left")));
        assert_eq!(maneuver(0xA1, 4), Some(("on ramp", "right")));
        assert_eq!(maneuver(0x10, 5), None);
        for exit in [0x51, 0x2C] {
            assert_eq!(label(exit, 2, "en"), "Right exit");
            assert_eq!(maneuver(exit, 2), Some(("off ramp", "right")));
        }
        assert_eq!(label(0x2C, 1, "ko"), "좌회전");
        assert_eq!(label(0x48, 7, "zh"), "掉头");
    }
}
