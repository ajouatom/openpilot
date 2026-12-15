use super::{CarState, CarrotServ, TurnResult};

pub fn turn_mapping(kind: i64, instruction: bool) -> (&'static str, &'static str, i64) {
    match kind {
        12 => ("turn", "left", 1),
        16 => ("turn", "sharp left", 1),
        13 => ("turn", "right", 2),
        19 => ("turn", "sharp right", 2),
        1000 if instruction => ("turn", "slight left", 1),
        1001 if instruction => ("turn", "slight right", 2),
        1002 if instruction => ("fork", "slight left", 3),
        1003 if instruction => ("fork", "slight right", 4),
        1006 if instruction => ("off ramp", "left", 3),
        1007 if instruction => ("off ramp", "right", 4),
        102 | 105 | 112 | 115 => ("off ramp", "slight left", 3),
        101 | 104 | 111 | 114 => ("off ramp", "slight right", 4),
        7 | 44 | 17 | 75 | 76 | 118 => ("fork", "left", 3),
        6 | 43 | 73 | 74 | 123 | 124 | 117 => ("fork", "right", 4),
        131 | 132 => ("rotary", "slight right", 5),
        140 | 141 => ("rotary", "slight left", 5),
        133 => ("rotary", "right", 5),
        134 | 135 => ("rotary", "sharp right", 5),
        136..=138 => ("rotary", "sharp left", 5),
        139 => ("rotary", "left", 5),
        142 => ("rotary", "straight", 5),
        14 => ("turn", "uturn", if instruction { 5 } else { 7 }),
        201 => ("arrive", "straight", if instruction { 5 } else { 8 }),
        51..=55 => ("notification", "straight", 0),
        153 | 154 | 249 => ("", "", 6),
        _ => ("invalid", "", -1),
    }
}
pub(super) fn interpolate(x: f64, bp: &[f64], values: &[f64]) -> f64 {
    if x <= bp[0] {
        return values[0];
    }
    for i in 1..bp.len() {
        if x < bp[i] {
            return values[i - 1]
                + (x - bp[i - 1]) / (bp[i] - bp[i - 1]) * (values[i] - values[i - 1]);
        }
    }
    values[values.len() - 1]
}
/// carrot_serv: a U-turn or the destination slows to this (km/h) ...
const STOP_KPH: f64 = 1.;
/// ... this far (m) before it.
const STOP_DIST_M: f64 = 5.;

/// Seconds of travel per lane to cross before a turn when AtcLaneChangeTime is
/// unset (the setting defaults to 8 s: room to wait for a gap in traffic).
pub const LANE_CHANGE_S: f64 = 5.;
/// The farthest an ATC lane change starts before its turn or fork.
pub const LANE_START_MAX: f64 = 1000.;
/// A fork's lane changes finish this many seconds (at the road limit) before it.
const FORK_FINISH_S: f64 = 2.;

/// Where a turn's ATC lane changes start. carrot starts them 160-350 m before
/// a turn by road limit whatever the road's width; on a road of `lanes` lanes
/// (node-link, AtcLaneCount) each lane beyond two adds LANE_CHANGE_S of travel
/// at the road limit (4 lanes at 50 km/h: 200 -> 339 m).
/// Where a turn's ATC lane changes start from TMAP's lane guidance: `changes`
/// lane changes to the nearest route lane, each LANE_CHANGE_S of travel at the
/// road limit, finished by `turn_start` (where the turn desire begins); never
/// before carrot's `fork_start`, at most LANE_START_MAX. `per_lane` s each.
pub fn guided_start(
    fork_start: f64,
    changes: u8,
    road_limit: f64,
    turn_start: f64,
    per_lane: f64,
) -> f64 {
    if changes == 0 {
        return fork_start;
    }
    (f64::from(changes) * road_limit.max(30.) / 3.6 * per_lane + turn_start)
        .clamp(fork_start, LANE_START_MAX.max(fork_start))
}

/// Over 30 turns on 10 drives (2026-11/12) the car's heading change began
/// about 11 m before TMAP's turn point on a left turn and about 6 m after it on
/// a right turn (half the turn done +2 m and -8 m). The turn phase, the turn
/// speed and its end are placed by this point, so a right turn's came early and
/// a left turn's late.
pub const LEFT_TURN_EARLY_M: f64 = 10.;
pub const RIGHT_TURN_LATE_M: f64 = 7.;

/// TMAP's distance to the turn, moved to where the car turns (AtcTurnPointShift).
pub fn shifted_turn_distance(turn_info: i64, distance: f64) -> f64 {
    match turn_info {
        1 => distance - LEFT_TURN_EARLY_M,
        2 => distance + RIGHT_TURN_LATE_M,
        _ => distance,
    }
}

pub fn lane_start(fork_start: f64, lanes: Option<u8>, road_limit: f64, per_lane: f64) -> f64 {
    match lanes {
        Some(n) if n >= 3 => (fork_start + f64::from(n - 2) * road_limit.max(30.) / 3.6 * per_lane)
            .clamp(fork_start, LANE_START_MAX.max(fork_start)),
        _ => fork_start,
    }
}

impl CarrotServ {
    pub fn update_tbt(&mut self) {
        self.nav.turn_info = turn_mapping(self.nav.turn_type, false).2;
        self.nav.next_turn_info = turn_mapping(self.nav.next_turn_type, false).2;
        if self.nav.turn_distance > 0. && self.nav.turn_info > 0 {
            self.nav.x_turn_distance = self.nav.turn_distance;
        }
        if self.nav.next_turn_distance > 0. && self.nav.next_turn_info > 0 {
            self.nav.x_next_turn_distance = self.nav.next_turn_distance + self.nav.turn_distance;
        }
    }
    pub fn auto_turn(
        &mut self,
        turn: (i64, f64),
        car: Option<&CarState>,
        check: bool,
    ) -> TurnResult {
        let (turn_info, distance) = turn;
        let fallback = CarState::default();
        let cs = car.unwrap_or(&fallback);
        let v_ego_kph = car.map_or(0., |c| c.v_ego * 3.6);
        let road_speed = self.nav.road_limit;
        let (highway, controlled_access) = self.speed.atc_road;
        let controlled_access = controlled_access || highway;
        let stock = self.vehicle_tbt.active;
        // VehicleNaviAtcSeparateSettings: stock guidance has its own ATC values.
        // AutoTurnControlHighwaySpeed is no registered key in carrot: always 0.
        let use_stock = stock && self.settings.vehicle_navi_atc_separate;
        let (mut turn_speed, turn_end, map_change, highway_speed) = if use_stock {
            (
                self.settings.vehicle_navi_atc_turn_speed,
                self.settings.vehicle_navi_atc_turn_end,
                i64::from(self.settings.vehicle_navi_atc_map_change),
                self.settings.vehicle_navi_atc_highway_speed,
            )
        } else {
            (
                self.settings.auto_turn_speed,
                self.settings.auto_turn_end,
                self.settings.auto_turn_map_change,
                0.,
            )
        };
        let mut fork_speed = road_speed;
        let display_type = self.vehicle_tbt.display_type;
        let ramp_fork = if controlled_access && matches!(turn_info, 1..=4) && check {
            let (approach, _) = self
                .speed
                .atc_approach
                .update(turn_info, distance, v_ego_kph, road_speed, true);
            self.ramp_fork_speed(cs, turn_info, distance, approach, highway)
        } else {
            None
        };
        // carrot_serv update_auto_turn: on a controlled-access road a turn or a
        // fork keeps most of its approach speed; a ramp's 40 km/h sign no
        // longer sets the fork target (68-79 -> 40-50 km/h at nearly straight
        // forks: 00000380, 0000039c, 000003a2). The ramp's own curve, when
        // known, sets it instead.
        if let Some(speed) = ramp_fork {
            turn_speed = speed;
            fork_speed = speed;
        } else if highway && highway_speed > 0. {
            turn_speed = highway_speed;
            fork_speed = highway_speed;
        } else if controlled_access && matches!(turn_info, 1..=4) {
            let (approach, main_limit) = self
                .speed
                .atc_approach
                .update(turn_info, distance, v_ego_kph, road_speed, check);
            let adaptive = super::atc::adaptive_speed(approach, main_limit);
            // A stock off-ramp exit is never raised back to the main line's limit.
            turn_speed = if stock && super::vehicle_tbt::off_ramp(display_type, turn_info) {
                adaptive
            } else {
                road_speed.max(adaptive)
            };
            fork_speed = turn_speed;
        } else if matches!(turn_info, 1 | 2) && stock {
            let configured = turn_speed;
            if super::atc::SLIGHT_TURN_DISPLAY_TYPES.contains(&display_type) {
                turn_speed = turn_speed.max(road_speed.min(super::atc::SLIGHT_TURN_MIN_KPH));
            }
            if check {
                let (approach, _) = self
                    .speed
                    .atc_approach
                    .update(turn_info, distance, v_ego_kph, road_speed, true);
                let angle = self.turn_angle.update(
                    self.speed.tick_now,
                    turn_info,
                    distance,
                    super::map_status::read_turn_status,
                );
                if angle.is_some() {
                    turn_speed = turn_speed.max(super::atc::city_turn_speed(
                        angle, configured, road_speed, approach,
                    ));
                }
            }
        }
        let fork_start = interpolate(self.nav.road_limit, &[30., 50., 100.], &[160., 200., 350.]);
        let turn_start = interpolate(
            num_traits::ToPrimitive::to_f64(&self.nav.next_road_width).unwrap_or(0.),
            &[5., 10.],
            &[43., 60.],
        );
        let lanes = if check && self.settings.atc_lane_count {
            self.nav.atc_lanes.map(|(here, _)| here)
        } else {
            None
        };
        let changes = if check && self.settings.atc_lane_count {
            self.nav
                .lane_guide
                .as_ref()
                .and_then(|guide| guide.changes_for(distance))
        } else {
            None
        };
        if check {
            self.nav.atc_lane_changes = changes;
        }
        // Turn phase and turn speed from where the car turns rather than
        // TMAP's turn point (TMAP's lane guidance above keeps its own distance).
        let distance = if self.settings.atc_turn_point_shift {
            shifted_turn_distance(turn_info, distance)
        } else {
            distance
        };
        // TMAP's lane guidance knows the car's lane; the node-link only the
        // lane count, so it assumes the far side.
        let per_lane = if self.settings.atc_lane_change_time > 0. {
            self.settings.atc_lane_change_time
        } else {
            LANE_CHANGE_S
        };
        let lane_changes_start = |finish: f64| match changes {
            Some(k) => guided_start(fork_start, k, self.nav.road_limit, finish, per_lane),
            None => lane_start(fork_start, lanes, self.nav.road_limit, per_lane),
        };
        let turn_lane_start = lane_changes_start(turn_start);
        // A fork (a highway exit from lane 1, say) used carrot's fixed 160-350 m
        // whatever the lanes to cross: three changes at 100 km/h in 350 m.
        let fork_lane_start =
            lane_changes_start(self.nav.road_limit.max(30.) / 3.6 * FORK_FINISH_S);
        // UseHiPass: no forced slowdown at a tollgate.
        let tollgate_speed = if self.settings.use_hipass {
            0.
        } else {
            road_speed
        };
        let (kind, speed, end, start) = match turn_info {
            1 => (
                "turn left",
                turn_speed,
                turn_end * turn_speed / 3.6,
                turn_lane_start,
            ),
            2 => (
                "turn right",
                turn_speed,
                turn_end * turn_speed / 3.6,
                turn_lane_start,
            ),
            5 => (
                "straight",
                turn_speed,
                turn_end * turn_speed / 3.6,
                turn_start,
            ),
            3 => (
                "fork left",
                fork_speed,
                turn_end * fork_speed / 3.6,
                fork_lane_start,
            ),
            4 => (
                "fork right",
                fork_speed,
                turn_end * fork_speed / 3.6,
                fork_lane_start,
            ),
            6 => (
                "straight",
                tollgate_speed,
                turn_end * tollgate_speed / 3.6,
                fork_start,
            ),
            // U-turn and destination: down to STOP_KPH, STOP_DIST_M before it.
            7 | 8 => ("straight", STOP_KPH, STOP_DIST_M, 1000.),
            _ => ("none", 0., 0., 1000.),
        };
        let mut kind = kind.to_owned();
        if distance > start {
            kind.push_str(" prepare");
            if check {
                self.speed.atc_activate_count = (self.speed.atc_activate_count - 1).min(0);
            }
        } else {
            if check {
                self.speed.atc_activate_count = (self.speed.atc_activate_count + 1).max(0);
            }
            if matches!(kind.as_str(), "turn left" | "turn right") && distance > turn_start {
                kind = if kind == "turn left" {
                    "atc left"
                } else {
                    "atc right"
                }
                .into();
            }
        }
        if map_change > 0 && check {
            match self.speed.atc_activate_count {
                2 => {
                    self.command.command_index += 100;
                    self.command.command = "DISPLAY".into();
                    self.command.argument = "MAP".into();
                    self.command.command_text = true;
                    self.command.argument_text = true;
                    self.command.command_hashable = true;
                }
                -50 => {
                    self.command.command_index += 100;
                    self.command.command = "DISPLAY".into();
                    self.command.argument = "ROAD".into();
                    self.command.command_text = true;
                    self.command.argument_text = true;
                    self.command.command_hashable = true;
                }
                _ => {}
            }
        }
        let mut paused = false;
        if check {
            let armed = distance >= 0.
                && distance < start
                && matches!(kind.as_str(), "fork left" | "fork right");
            paused = self.speed.fork_cancel.update(
                self.speed.tick_now,
                armed,
                kind == "fork left",
                cs.steering_pressed,
                cs.steering_torque,
            );
            if paused {
                kind.push_str(" canceled");
            }
        }
        let keep_mainline = check
            && self
                .speed
                .keep_mainline
                .update(cs, turn_info, distance, highway);
        // A cancelled fork and a fork left that stays on the main line do not slow.
        let desired = if speed > 0. && distance > 0. && !paused && !keep_mainline {
            let mut approach = distance - end;
            // The TBT point lies past where the exit lane opens: on a confirmed
            // approach to the taper, allow for the speed controller's response.
            if check
                && ramp_fork.is_some()
                && super::atc::confirmed_exit_taper(
                    cs,
                    self.vehicle_curve_enabled(cs),
                    turn_info,
                    distance,
                )
            {
                approach -= (v_ego_kph / 3.6).max(0.) * super::atc::RAMP_TAPER_LEAD_S;
            }
            250_f64.min(super::speed::current_speed(
                approach,
                (speed, 2.),
                self.settings.deceleration,
            ))
        } else {
            250.
        };
        TurnResult {
            desired,
            kind,
            speed,
            distance: end,
        }
    }
}

#[cfg(test)]
mod lane_start_tests {
    use super::lane_start;

    #[test]
    fn wide_roads_start_the_lane_changes_earlier() {
        assert_eq!(lane_start(200., None, 50., 5.), 200.);
        assert_eq!(lane_start(200., Some(2), 50., 5.), 200.);
        assert!((lane_start(200., Some(4), 50., 5.) - 338.9).abs() < 0.1);
        assert_eq!(lane_start(350., Some(8), 100., 8.), 1000.);
        assert_eq!(lane_start(200., Some(3), 0., 5.), 200. + 30. / 3.6 * 5.);
    }
}

#[cfg(test)]
mod uturn_arrive_tests {
    use crate::serv::{settings::Settings, CarState, CarrotServ};

    fn serv() -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":0,"school_control":false,"camera_control_mode":0,"safety_factor":0.,"deceleration":1.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":20.,"auto_turn_map_change":0,"auto_turn_control":2,"auto_turn_end":3.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
        settings.atc_lane_count = false;
        let mut serv = CarrotServ::new(settings);
        serv.nav.road_limit = 50.;
        serv
    }

    #[test]
    fn a_fork_from_lane_1_prepares_by_the_lanes_to_cross() {
        use crate::serv::types::LaneGuide;
        let mut s = serv();
        s.settings.atc_lane_count = true;
        s.settings.atc_lane_change_time = 8.;
        s.nav.road_limit = 100.;
        // lane 1 of 3, the exit lane is lane 3: two changes, start 500 m before.
        s.nav.lane_guide = LaneGuide::from_tmap(true, 3, 1, 600, &[0, 0, 16]);
        assert_eq!(
            s.auto_turn((4, 600.), None, true).kind,
            "fork right prepare"
        );
        s.nav.lane_guide = LaneGuide::from_tmap(true, 3, 1, 480, &[0, 0, 16]);
        assert_eq!(
            s.auto_turn((4, 480.), None, true).kind,
            "fork right",
            "carrot's fixed 350 m would still wait here"
        );
        // Already in the exit lane: carrot's distance.
        s.nav.lane_guide = LaneGuide::from_tmap(true, 3, 3, 480, &[0, 0, 16]);
        assert_eq!(
            s.auto_turn((4, 480.), None, true).kind,
            "fork right prepare"
        );
    }

    /// carrot_serv test_carrot_serv_vehicle_navi_atc_gating_and_priority: a
    /// U-turn is "straight" with the stop speed (no left-turn steering), and the
    /// destination slows the same way.
    #[test]
    fn a_uturn_or_the_destination_slows_to_the_stop_speed() {
        let mut s = serv();
        let car = CarState {
            v_ego: 50. / 3.6,
            ..CarState::default()
        };
        for turn_info in [7, 8] {
            let near = s.auto_turn((turn_info, 35.), Some(&car), true);
            assert_eq!(near.kind, "straight");
            assert!(near.desired < 45., "{}", near.desired);
            assert_eq!((near.speed, near.distance), (1., 5.));
            let far = s.auto_turn((turn_info, 1200.), Some(&car), true);
            assert_eq!(far.kind, "straight prepare");
        }
    }

    /// test_canceled_fork_releases_atc_deceleration (000003bc s33)
    #[test]
    fn a_cancelled_fork_releases_its_slowdown() {
        let mut s = serv();
        s.nav.road_limit = 40.;
        s.settings.auto_turn_end = 5.;
        s.settings.deceleration = 1.5;
        let mut car = CarState {
            v_ego: 60. / 3.6,
            ..CarState::default()
        };
        let before = s.auto_turn((4, 80.), Some(&car), true);
        assert_eq!(before.kind, "fork right");
        assert!(before.desired < 60.);
        // steering left, away from the fork right: cancelled at once
        car.steering_pressed = true;
        car.steering_torque = 1.5;
        let after = s.auto_turn((4, 75.), Some(&car), true);
        assert_eq!(after.kind, "fork right canceled");
        assert_eq!(after.desired, 250.);
        // held to the fork, released once it is no longer ahead
        car.steering_pressed = false;
        assert_eq!(
            s.auto_turn((4, 40.), Some(&car), true).kind,
            "fork right canceled"
        );
        assert_eq!(s.auto_turn((4, -1.), Some(&car), true).kind, "fork right");
    }

    /// test_use_hipass_skips_tollgate_atc_deceleration_and_preserves_legacy_when_off
    #[test]
    fn use_hipass_skips_the_tollgate_slowdown() {
        let mut s = serv();
        s.nav.road_limit = 40.;
        s.settings.auto_turn_end = 5.;
        s.settings.deceleration = 1.5;
        let car = CarState {
            v_ego: 70. / 3.6,
            ..CarState::default()
        };
        let off = s.auto_turn((6, 60.), Some(&car), true);
        assert_eq!(
            (off.kind.as_str(), off.speed, off.desired),
            ("straight", 40., 40.)
        );
        s.settings.use_hipass = true;
        let on = s.auto_turn((6, 60.), Some(&car), true);
        assert_eq!(
            (on.kind.as_str(), on.speed, on.desired),
            ("straight", 0., 250.)
        );
        s.speed.atc_road = (true, true);
        assert!(
            s.auto_turn((4, 120.), Some(&car), true).speed > 0.,
            "forks unaffected"
        );
    }

    /// test_adaptive_highway_fork_speed_keeps_approach_speed
    #[test]
    fn a_controlled_access_fork_keeps_most_of_its_approach_speed() {
        for (approach, road, expected) in [
            (79., 40., 63.2),
            (68., 40., 54.4),
            (76., 40., 60.8),
            (55., 40., 50.),
            (104., 100., 100.),
        ] {
            let mut s = serv();
            s.nav.road_limit = road;
            s.speed.atc_road = (false, true);
            let at = |kph: f64| CarState {
                v_ego: kph / 3.6,
                ..CarState::default()
            };
            s.auto_turn((4, 600.), Some(&at(approach)), true);
            let speed = s.auto_turn((4, 380.), Some(&at(approach)), true).speed;
            assert!((speed - expected).abs() < 1e-6, "{approach}: {speed}");
            // frozen inside 400 m: the car's own braking does not lower it
            let braking = s.auto_turn((4, 120.), Some(&at(45.)), true).speed;
            assert!((braking - expected).abs() < 1e-6, "{approach}: {braking}");
            // a new maneuver measures again
            let next = s.auto_turn((3, 900.), Some(&at(45.)), true).speed;
            assert!((next - road.max(50.)).abs() < 1e-6, "{next}");
        }
    }

    /// test_adaptive_fork_floor_is_higher_on_expressways
    #[test]
    fn the_adaptive_floor_follows_the_main_road_limit() {
        for (main_limit, approach, expected) in [
            (110., 70., 66.),
            (100., 70., 60.),
            (80., 70., 56.),
            (100., 100., 80.),
            (80., 80., 64.),
        ] {
            let mut s = serv();
            s.speed.atc_road = (false, true);
            s.nav.road_limit = main_limit;
            let at = |kph: f64| CarState {
                v_ego: kph / 3.6,
                ..CarState::default()
            };
            s.auto_turn((4, 700.), Some(&at(approach)), true);
            // the ramp's sign appears as the car reaches the fork
            s.nav.road_limit = 40.;
            let speed = s.auto_turn((4, 300.), Some(&at(approach)), true).speed;
            assert!((speed - expected).abs() < 1e-6, "{main_limit}: {speed}");
            let near = s.auto_turn((4, 80.), Some(&at(45.)), true).speed;
            assert!((near - expected).abs() < 1e-6, "{main_limit}: {near}");
        }
    }

    /// test_freeway_fork_left_staying_on_mainline_does_not_slow (000003c7,
    /// 000003d0): a freeway fork left whose diverging road is on the right.
    #[test]
    fn a_fork_left_that_stays_on_the_main_line_does_not_slow() {
        for (turn, side, taper, ramp, mainline, slows) in [
            (3, 2, 249., false, true, false),
            (3, 1, 249., false, true, true),
            (3, 2, 249., true, true, true),
            (3, 2, 20., false, true, true),
            (3, 2, 249., false, false, true),
            (4, 2, 249., false, true, true),
            (4, 1, 249., false, true, true),
        ] {
            let mut s = serv();
            s.settings.auto_turn_end = 5.;
            s.speed.atc_road = (mainline, true);
            let mut car = CarState {
                v_ego: 103. / 3.6,
                can_valid: true,
                vehicle_navi_curve_road_allowed: true,
                vehicle_navi_controlled_access_road: mainline,
                vehicle_navi_junction_type: 1,
                vehicle_navi_junction_side: side,
                vehicle_navi_junction_distance: taper,
                vehicle_navi_curve_is_ramp: ramp,
                ..CarState::default()
            };
            let first = s.auto_turn((turn, 408.), Some(&car), true);
            assert!(first.kind.contains("fork"));
            assert_eq!(
                first.desired < 250.,
                slows,
                "{turn} {side} {taper} {ramp} {mainline}"
            );
            // the latch survives the junction side going unknown near the gore
            car.vehicle_navi_junction_side = 0;
            car.vehicle_navi_junction_distance = 500.;
            let near = s.auto_turn((turn, 60.), Some(&car), true);
            assert_eq!(near.desired < 250., slows, "{turn} {side} near");
        }
    }

    /// test_stock_atc_highway_speed_follows_road_class_and_settings
    #[test]
    fn the_stock_highway_speed_needs_separate_settings_and_a_highway() {
        for (separate, highway, stock_speed, expected) in [
            (true, true, 70., 70.),
            (true, true, 0., 57.6),
            (true, false, 70., 15.),
            (false, true, 70., 57.6),
            (false, false, 70., 30.),
        ] {
            let mut s = serv();
            s.nav.road_limit = 30.;
            s.settings.auto_turn_speed = 30.;
            s.settings.vehicle_navi_atc_separate = separate;
            s.settings.vehicle_navi_atc_turn_speed = 15.;
            s.settings.vehicle_navi_atc_highway_speed = stock_speed;
            s.vehicle_tbt.active = true;
            s.vehicle_tbt.display_type = 0x43;
            s.speed.atc_road = (highway, highway);
            let car = CarState {
                v_ego: 72. / 3.6,
                ..CarState::default()
            };
            let speed = s.auto_turn((2, 20.), Some(&car), true).speed;
            assert!(
                (speed - expected).abs() < 1e-6,
                "{separate} {highway}: {speed}"
            );
        }
    }

    /// test_city_turns_keep_configured_speed_and_slight_turns_are_eased
    #[test]
    fn stock_slight_turns_ease_to_40_and_off_ramps_stay_below_the_main_limit() {
        let mut s = serv();
        s.settings.auto_turn_speed = 25.;
        s.nav.road_limit = 60.;
        let at = |kph: f64| CarState {
            v_ego: kph / 3.6,
            ..CarState::default()
        };
        assert_eq!(s.auto_turn((2, 100.), Some(&at(50.)), true).speed, 25.);
        s.vehicle_tbt.active = true;
        s.vehicle_tbt.display_type = 0x47;
        assert_eq!(s.auto_turn((1, 100.), Some(&at(50.)), true).speed, 40.);
        for exit in [0x51, 0x2C, 0x42] {
            s.vehicle_tbt.display_type = exit;
            assert_eq!(s.auto_turn((2, 100.), Some(&at(55.)), true).speed, 40.);
        }
        s.vehicle_tbt.display_type = 0x47;
        s.nav.road_limit = 30.;
        assert_eq!(
            s.auto_turn((1, 100.), Some(&at(50.)), true).speed,
            30.,
            "never above the limit"
        );
        // test_stock_off_ramp_exit_uses_adaptive_speed_below_mainline_limit
        for (display_type, expected) in [
            (0x11, 84.),
            (0xA4, 84.),
            (0x51, 84.),
            (0x93, 84.),
            (0x95, 84.),
            (0x2C, 84.),
            (0x42, 100.),
        ] {
            let mut s = serv();
            s.vehicle_tbt.active = true;
            s.vehicle_tbt.display_type = display_type;
            s.speed.atc_road = (true, true);
            s.nav.road_limit = 100.;
            s.auto_turn((4, 600.), Some(&at(105.)), true);
            let speed = s.auto_turn((4, 300.), Some(&at(105.)), true).speed;
            assert!(
                (speed - expected).abs() < 1e-6,
                "{display_type:#x}: {speed}"
            );
            s.nav.road_limit = 40.;
            let near = s.auto_turn((4, 150.), Some(&at(80.)), true).speed;
            assert!((near - 84.).abs() < 1e-6, "{display_type:#x}: {near}");
        }
    }

    /// test_freeway_fork_speed_follows_ramp_curve,
    /// test_freeway_fork_uses_armed_ramp_curves_before_the_tbt_point
    #[test]
    fn a_freeway_fork_follows_its_ramp_curve() {
        let ramp = |distance: f64, speed: f64| CarState {
            v_ego: 95. / 3.6,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_route_state: 0,
            vehicle_navi_curve_is_ramp: true,
            vehicle_navi_curve_distance: distance,
            vehicle_navi_curve_speed: speed,
            vehicle_navi_curve_curvature: -0.01,
            ..CarState::default()
        };
        let fresh = || {
            let mut s = serv();
            s.nav.road_limit = 100.;
            s.vehicle_tbt.active = true;
            s.speed.atc_road = (true, true);
            s.settings.curve_lower_limit = 30.;
            s
        };
        let mut s = fresh();
        // a gentle ramp: 70 km/h curve 600 m past the fork keeps the approach
        s.auto_turn((4, 450.), Some(&ramp(900., 70.)), true);
        let gentle = s.auto_turn((4, 300.), Some(&ramp(900., 70.)), true).speed;
        assert!((gentle - 95.).abs() < 1e-6, "{gentle}");
        // a 40 km/h loop 120 m past the fork
        let loop_speed = s.auto_turn((4, 300.), Some(&ramp(420., 40.)), true).speed;
        let expected = crate::serv::speed::current_speed(120., (40., 3.), 1.);
        assert!((loop_speed - expected).abs() < 1e-6 && loop_speed > 40. && loop_speed < 65.);
        // the profile dropping out keeps the curve-based target
        let mut gone = ramp(420., 40.);
        gone.vehicle_navi_curve_is_ramp = false;
        gone.v_ego = 80. / 3.6;
        assert!((s.auto_turn((4, 250.), Some(&gone), true).speed - expected).abs() < 1e-6);
        // 0000035d s139: armed 84 km/h curve 180 m ahead, TBT 430 m to the gore
        let mut armed = fresh();
        let mut early = ramp(180., 84.);
        early.v_ego = 93. / 3.6;
        assert!((armed.auto_turn((4, 430.), Some(&early), true).speed - 84.).abs() < 1e-6);
        // ramp curve control off: no ramp fork speed (adaptive instead)
        let mut off = fresh();
        off.settings.vehicle_ramp_curve_control = false;
        off.auto_turn((4, 450.), Some(&ramp(900., 70.)), true);
        assert!((off.auto_turn((4, 300.), Some(&ramp(900., 70.)), true).speed - 100.).abs() < 1e-6);
    }

    /// test_freeway_fork_uses_map_ramp_curves_when_stock_has_none
    #[test]
    fn a_fork_without_stock_curves_follows_the_map_ramp_curves() {
        use crate::serv::map_status::curve_speed_for_radius;
        let car = CarState {
            v_ego: 95. / 3.6,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_route_state: 3,
            ..CarState::default()
        };
        let loop_speed =
            crate::serv::speed::current_speed(120., (curve_speed_for_radius(60.), 3.), 1.);
        // a gentle ramp (300 m radius 400 m past the fork) keeps the approach;
        // a 60 m loop 120 m past the fork slows the fork to meet it
        for (curve, radius, expected) in [(700., 300., 95.), (420., 60., loop_speed)] {
            let mut s = serv();
            s.nav.road_limit = 100.;
            s.vehicle_tbt.active = true;
            s.speed.atc_road = (true, true);
            s.map_ramp.update(100., 26., false, Some((30., 1.)), || {
                Some(serde_json::json!({"mono": 100., "curves": [[curve, radius]]}))
            });
            let speed = s.auto_turn((4, 300.), Some(&car), true).speed;
            assert!((speed - expected).abs() < 1e-9, "{radius}: {speed}");
        }
        assert!(loop_speed > 40. && loop_speed < 95.);
    }

    /// test_ic_link_fork_accelerating_from_tollgate_uses_upcoming_curve
    /// (000003b9 s2): the approach follows the car out of a tollgate, and the
    /// IC link's own (path 8) curve past the fork sets the fork speed.
    #[test]
    fn an_ic_link_fork_follows_the_link_curve_past_it() {
        let mut s = serv();
        s.nav.road_limit = 40.;
        s.settings.auto_turn_end = 5.;
        s.settings.curve_lower_limit = 30.;
        s.settings.vehicle_curve_control = true;
        s.vehicle_tbt.active = true;
        s.speed.atc_road = (false, true);
        let link = |kph: f64, distance: f64, speed: f64| CarState {
            v_ego: kph / 3.6,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_route_state: 0,
            vehicle_navi_curve_distance: distance,
            vehicle_navi_curve_speed: speed,
            vehicle_navi_curve_curvature: -0.01,
            ..CarState::default()
        };
        // out of the tollgate at 43 km/h, a gentle curve before the fork:
        // accelerating to 65 km/h raises the approach (0.8 x 65 = 52)
        s.auto_turn((3, 292.), Some(&link(43., 157., 95.)), true);
        let out = s.auto_turn((3, 200.), Some(&link(65., 157., 95.)), true);
        assert!((out.speed - 52.).abs() < 1e-9, "{}", out.speed);
        // the link's 50 km/h curve 200 m past the fork: no braking to 50
        let far = s.auto_turn((3, 184.), Some(&link(68., 381., 50.)), true);
        assert_eq!(far.kind, "fork left prepare");
        assert!(
            (far.speed - 68.).abs() < 1e-9 && far.desired >= 68.,
            "{far:?}"
        );
        let near = s.auto_turn((3, 20.), Some(&link(68., 220., 50.)), true);
        assert_eq!(near.kind, "fork left");
        assert!(
            (near.speed - 68.).abs() < 1e-9 && near.desired >= 68.,
            "{near:?}"
        );
        // a sharp 40 km/h curve only 60 m past the fork still slows the fork
        s.speed.atc_approach = Default::default();
        s.ramp_fork = None;
        let tight = s.auto_turn((3, 184.), Some(&link(68., 244., 40.)), true);
        let expected = crate::serv::speed::current_speed(60., (40., 3.), 1.);
        assert!((tight.speed - expected).abs() < 1e-9 && tight.speed > 40. && tight.speed < 60.);
    }

    /// test_stock_active_route_uses_path8_curve_for_highway_fork_and_carplay_0x42_slight_right
    /// (3c7 s12): on a stock route (routeState 1) its own path-8 curve 165 m
    /// past a highway fork sets the fork speed; off the route it does not.
    #[test]
    fn a_stock_route_curve_past_a_highway_fork_sets_the_fork_speed() {
        for (route_active, expected) in [
            (true, crate::serv::speed::current_speed(165., (47., 3.), 1.)),
            (false, 100.),
        ] {
            let mut s = serv();
            s.nav.road_limit = 100.;
            s.settings.auto_turn_speed = 30.;
            s.settings.curve_lower_limit = 30.;
            s.settings.vehicle_curve_control = true;
            s.vehicle_tbt.active = true;
            s.speed.atc_road = (true, true);
            let car = CarState {
                v_ego: 100. / 3.6,
                vehicle_navi_curve_road_allowed: true,
                vehicle_navi_curve_route_active: route_active,
                vehicle_navi_curve_route_state: if route_active { 1 } else { 0 },
                vehicle_navi_curve_distance: 462.,
                vehicle_navi_curve_speed: 47.,
                vehicle_navi_curve_curvature: -0.01,
                ..CarState::default()
            };
            let speed = s.auto_turn((4, 297.), Some(&car), true).speed;
            assert!((speed - expected).abs() < 1e-9, "{route_active}: {speed}");
        }
    }

    /// test_armed_ramp_speed_anticipates_only_the_confirmed_exit_taper: only a
    /// confirmed exit taper reaches the ramp speed 2 s earlier.
    #[test]
    fn only_a_confirmed_exit_taper_slows_earlier() {
        for (turn, side, lane, taper, advance) in [
            (4, 2, 4, 130., true),
            (3, 1, 1, 130., true),
            (4, 1, 4, 130., false),
            (4, 2, 2, 130., false),
            (4, 2, 4, 10., false),
        ] {
            let mut s = serv();
            s.settings.auto_turn_end = 5.;
            s.settings.deceleration = 1.5;
            s.vehicle_tbt.active = true;
            s.speed.atc_road = (true, true);
            let car = CarState {
                v_ego: 96. / 3.6,
                can_valid: true,
                vehicle_navi_controlled_access_road: true,
                vehicle_navi_curve_road_allowed: true,
                vehicle_navi_junction_type: 1,
                vehicle_navi_junction_side: side,
                vehicle_navi_junction_distance: taper,
                vehicle_navi_junction_lane: if side == 2 { 5 } else { 1 },
                vehicle_navi_current_lane: lane,
                vehicle_navi_lane_count: 4,
                vehicle_navi_curve_is_ramp: true,
                vehicle_navi_curve_route_state: 0,
                vehicle_navi_curve_speed: 47.,
                vehicle_navi_curve_distance: 415.,
                vehicle_navi_curve_curvature: 0.007,
                ..CarState::default()
            };
            let r = s.auto_turn((turn, 285.), Some(&car), true);
            let baseline = crate::serv::speed::current_speed(285. - r.distance, (r.speed, 2.), 1.5);
            if advance {
                assert!(
                    r.speed <= r.desired && r.desired < baseline,
                    "{turn} {side}: {r:?}"
                );
            } else {
                assert!(
                    (r.desired - baseline).abs() < 1e-9,
                    "{turn} {side} {lane} {taper}"
                );
            }
        }
    }

    #[test]
    fn the_turn_phase_follows_where_the_car_turns() {
        let mut s = serv();
        s.settings.atc_turn_point_shift = true;
        // turn desire from 43 m (a narrow next road): a left turn 50 m from
        // TMAP's point is 40 m from where the car turns
        assert_eq!(s.auto_turn((1, 50.), None, false).kind, "turn left");
        // a right turn 40 m from TMAP's point is 47 m from where the car turns
        assert_eq!(s.auto_turn((2, 40.), None, false).kind, "atc right");
        s.settings.atc_turn_point_shift = false;
        assert_eq!(s.auto_turn((1, 50.), None, false).kind, "atc left");
        assert_eq!(s.auto_turn((2, 40.), None, false).kind, "turn right");
        assert_eq!(
            crate::serv::turn::shifted_turn_distance(3, 100.),
            100.,
            "forks keep TMAP's point"
        );
    }
}

#[cfg(test)]
mod guided_start_tests {
    use super::guided_start;
    use crate::serv::types::LaneGuide;

    #[test]
    fn tmap_lanes_set_how_early_the_lane_changes_start() {
        // lane 1 of 4, a right turn from lane 4: three changes at 50 km/h
        let guide = LaneGuide::from_tmap(true, 4, 1, 300, &[0, 0, 0, 16]).unwrap();
        assert_eq!(guide.changes_for(320.), Some(3));
        let start = guided_start(200., 3, 50., 50., 5.);
        assert!((start - 258.3).abs() < 0.1, "{start}");
        let start = guided_start(200., 3, 50., 50., 8.);
        assert!((start - 383.3).abs() < 0.1, "8 s a lane: {start}");
        assert_eq!(
            guided_start(200., 1, 50., 50., 5.),
            200.,
            "one change fits carrot's window"
        );
        assert_eq!(guided_start(200., 0, 50., 50., 8.), 200.);
        assert_eq!(guided_start(350., 6, 100., 60., 8.), 1000.);
    }

    #[test]
    fn a_highway_exit_from_lane_1_starts_by_the_lanes_to_cross() {
        // 100 km/h, lane 1 of 3, exit on the right: two changes, 8 s each,
        // finished 2 s (56 m) before the fork: 500 m instead of carrot's 350 m.
        let start = guided_start(350., 2, 100., 100. / 3.6 * 2., 8.);
        assert!((start - 500.).abs() < 0.1, "{start}");
        // three changes: 722 m
        let start = guided_start(350., 3, 100., 100. / 3.6 * 2., 8.);
        assert!((start - 722.2).abs() < 0.1, "{start}");
    }

    #[test]
    fn guidance_for_another_point_or_without_the_lane_is_not_used() {
        let guide = LaneGuide::from_tmap(true, 4, 2, 150, &[8, 8, 0, 0]).unwrap();
        assert_eq!(guide.changes_for(140.), Some(0), "already in a route lane");
        assert_eq!(guide.changes_for(400.), None, "another point");
        assert!(LaneGuide::from_tmap(true, 4, -1, 150, &[8, 8, 0, 0]).is_none());
        assert!(LaneGuide::from_tmap(false, 4, 2, 150, &[8, 8, 0, 0]).is_none());
        assert!(LaneGuide::from_tmap(true, 4, 2, 150, &[0, 0, 0, 0]).is_none());
    }
}
