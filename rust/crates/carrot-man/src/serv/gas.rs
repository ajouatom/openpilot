use super::{CarState, CarrotServ};

/// carrot_serv BUMP_GAS_FLOOR_RESUME_MAX_KPH: a bump hidden by a kept gas
/// floor comes back after the pedal is released only at or below this speed.
const BUMP_RESUME_MAX_KPH: f64 = 60.;
/// Near a junction turn a kept gas floor is at most this much above the cap
/// (1.3 = 1.7 times the cap's lateral acceleration, about 3 m/s2).
const TURN_GAS_RATIO: f64 = 1.3;
/// Distance to the turn point from which that holds.
const TURN_GAS_DIST_M: f64 = 150.;

impl CarrotServ {
    /// Before a junction turn the cap keeps falling, so the floor of one press
    /// hid the whole slowdown (00000068, 12-21: pedal released 199 m before a
    /// right turn, 55 km/h held to 31 m before it; the driver pressed SET- four
    /// times). Once the pedal is released, wherever that was, the floor there
    /// follows the cap down and stays down for the rest of that cap.
    fn hold_gas_floor_to_turn(&mut self, car: &CarState, desired: f64, source: &str) {
        let turn_cap = matches!(source, "vturn" | "atc" | "atc2" | "hda_atc");
        // left, right, U-turn
        let turn = matches!(self.nav.turn_info, 1 | 2 | 7)
            && self.nav.x_turn_distance > 0.
            && self.nav.x_turn_distance <= TURN_GAS_DIST_M;
        if turn_cap && turn && !car.gas_pressed {
            self.speed.gas_override = self.speed.gas_override.min(desired * TURN_GAS_RATIO);
        }
    }

    /// carrot_serv `_apply_navigation_speed_overrides`: the gas floor, then
    /// what a floor kept after the pedal is released may not hide.
    /// - A bump behind a turn target. Old navigation alerts can survive on
    ///   fast roads, so the bump comes back only at local-road speeds off the
    ///   highway.
    /// - Any other source of `candidates`: the driver overrode one alone.
    ///   Before, a tap over a bump at 50 km/h also hid a camera or a curve at
    ///   40 until the bump was gone.
    ///
    /// While the pedal is held the floor wins over all of them: the driver is
    /// setting the speed.
    pub fn navigation_overrides(
        &mut self,
        car: &CarState,
        (desired, overridden): (f64, &str),
        road_changed: bool,
        now: f64,
        bump_target: (f64, &str),
        candidates: &[(f64, &str)],
    ) -> (f64, String) {
        let (speed, source) = self.gas_floor(car, desired, overridden, road_changed, now);
        let highway = car.navi_motorway
            || car.vehicle_navi_controlled_access_road
            || car.vehicle_navi_curve_road_allowed;
        if source != "gas" || car.gas_pressed {
            return (speed, source);
        }
        let bump = (car.v_ego * 3.6 <= BUMP_RESUME_MAX_KPH && !highway).then_some(bump_target);
        // The rule above alone decides on bumps, whichever map reports them.
        let others = candidates
            .iter()
            .copied()
            .filter(|(_, name)| *name != overridden && !matches!(*name, "bump" | "hda_bump"));
        let mut kept = (speed, "gas");
        for candidate in bump.into_iter().chain(others) {
            if candidate.0 < kept.0 {
                kept = candidate;
            }
        }
        (kept.0, kept.1.into())
    }

    pub fn gas_floor(
        &mut self,
        car: &CarState,
        desired: f64,
        source: &str,
        road_changed: bool,
        now: f64,
    ) -> (f64, String) {
        let rising = car.gas_pressed && !self.speed.event_gas_pressed;
        self.speed.event_gas_pressed = car.gas_pressed;
        let ego_kph = car.v_ego * 3.6;
        if matches!(source, "hda" | "hda_section" | "hda_bump" | "school") {
            let floor_active = source == "hda_bump" || self.settings.camera_control_mode == 2;
            if !floor_active {
                self.speed.gas_override = 0.;
            } else {
                if source != self.speed.last_source
                    || car.v_ego < 0.1
                    || desired > 150.
                    || car.brake_pressed
                    || road_changed
                {
                    self.speed.gas_override = 0.;
                }
                if self.speed.gas_override <= 0. {
                    if rising
                        && !car.brake_pressed
                        && car.v_ego >= 0.1
                        && desired <= 150.
                        && desired < ego_kph
                    {
                        self.speed.gas_override = ego_kph;
                    }
                } else if car.gas_pressed {
                    self.speed.gas_override = ego_kph.max(self.speed.gas_override);
                }
            }
            self.speed.last_source = source.into();
            let overriding = floor_active && desired < self.speed.gas_override;
            if source == "school" {
                if !overriding {
                    self.speed.school_override_since = None;
                } else if let Some(since) = self.speed.school_override_since {
                    if now - since >= 3. {
                        self.speed.school_suppressed = true;
                    }
                } else {
                    self.speed.school_override_since = Some(now);
                }
            } else if !self.speed.school_suppressed {
                self.speed.school_override_since = None;
            }
            return if overriding {
                (self.speed.gas_override, "gas".into())
            } else {
                (desired, source.into())
            };
        }
        if source == "route" {
            // A route has successive bends, not one dismissible event: the
            // pedal is honoured while held, then the route's ceiling resumes.
            self.speed.gas_override = if car.gas_pressed && !car.brake_pressed && car.v_ego >= 0.1 {
                ego_kph
            } else {
                0.
            };
            self.speed.gas_pressed_state = car.gas_pressed;
            self.speed.last_source = source.into();
            return if desired < self.speed.gas_override {
                (self.speed.gas_override, "gas".into())
            } else {
                (desired, source.into())
            };
        }
        if source != self.speed.last_source {
            self.speed.gas_override = 0.;
            self.speed.gas_pressed_state = car.gas_pressed;
        }
        if car.v_ego < 0.1
            || desired > 150.
            || matches!(source, "cam" | "section" | "police")
            || car.brake_pressed
            || road_changed
        {
            self.speed.gas_override = 0.;
        } else if source == "bump" {
            if self.speed.gas_override <= 0. {
                if rising && desired < ego_kph {
                    self.speed.gas_override = ego_kph;
                }
            } else if car.gas_pressed {
                self.speed.gas_override = ego_kph.max(self.speed.gas_override);
            }
        } else if car.gas_pressed && !self.speed.gas_pressed_state {
            self.speed.gas_override = ego_kph.max(self.speed.gas_override);
        } else {
            self.speed.gas_pressed_state = false;
        }
        self.hold_gas_floor_to_turn(car, desired, source);
        self.speed.last_source = source.into();
        if desired < self.speed.gas_override {
            (self.speed.gas_override, "gas".into())
        } else {
            (desired, source.into())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{CarState, CarrotServ};

    /// carrot_serv tests' `_serv(mode)`: VehicleSpeedCameraControlMode `mode`.
    fn serv(mode: i64) -> CarrotServ {
        let settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":0,"school_control":false,"camera_control_mode":mode,"safety_factor":0.,"deceleration":0.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
        CarrotServ::new(settings)
    }

    fn car(kph: f64, gas: bool) -> CarState {
        CarState {
            v_ego: kph / 3.6,
            gas_pressed: gas,
            ..CarState::default()
        }
    }

    fn floor(s: &mut CarrotServ, c: &CarState, desired: f64, source: &str) -> (f64, String) {
        s.gas_floor(c, desired, source, false, 0.)
    }

    fn overrides(
        s: &mut CarrotServ,
        c: &CarState,
        desired: f64,
        source: &str,
        bump: (f64, &str),
    ) -> (f64, String) {
        s.navigation_overrides(
            c,
            (desired, source),
            false,
            0.,
            bump,
            &[(desired, source), bump],
        )
    }

    /// 58 km/h, the pedal pressed once over `source` and released.
    fn pressed(source: &str, turn_info: i64, distance: f64) -> CarrotServ {
        let mut s = serv(1);
        s.nav.turn_info = turn_info;
        s.nav.x_turn_distance = distance;
        floor(&mut s, &car(58., false), 57., source);
        for gas in [true, false] {
            let kept = floor(&mut s, &car(58., gas), 55., source);
            assert_eq!(kept, (58., "gas".into()));
        }
        s
    }

    #[test]
    fn a_kept_floor_follows_the_cap_down_before_a_junction_turn() {
        for source in ["vturn", "atc", "atc2", "hda_atc"] {
            for turn_info in [1, 2, 7] {
                // released well before the turn
                let mut s = pressed(source, turn_info, 199.);
                for (distance, cap, kept) in [
                    (151., 40., 58.),
                    // a small margin over the cap stays the driver's
                    (140., 50., 58.),
                    (60., 40., 52.),
                    (28., 30., 39.),
                    // past the turn point, still in the corner: it does not come back
                    (-3., 20., 39.),
                ] {
                    s.nav.x_turn_distance = distance;
                    let got = floor(&mut s, &car(45., false), cap, source);
                    assert_eq!(got, (kept, "gas".into()), "{source} {distance}");
                }
                // the pedal itself is never limited
                s.nav.x_turn_distance = 20.;
                let got = floor(&mut s, &car(45., true), 25., source);
                assert_eq!(got, (45., "gas".into()));
            }
        }
    }

    #[test]
    fn away_from_a_turn_the_kept_floor_stays() {
        for (source, turn_info, distance) in [
            ("atc", 2, 300.),
            ("atc", 4, 60.),
            ("hda_atc", -1, 60.),
            ("hda_atc", 2, -3.),
            ("bump", 2, 60.),
        ] {
            let mut s = pressed(source, turn_info, distance);
            let got = floor(&mut s, &car(58., false), 30., source);
            assert_eq!(got, (58., "gas".into()), "{source} {turn_info} {distance}");
        }
    }

    /// One tick over `candidates`, the slowest first.
    fn tick(s: &mut CarrotServ, c: &CarState, candidates: &[(f64, &str)]) -> (f64, String) {
        let (desired, source) = candidates[0];
        s.navigation_overrides(
            c,
            (desired, source),
            false,
            0.,
            (250., "hda_bump"),
            candidates,
        )
    }

    #[test]
    fn a_floor_hides_only_the_source_it_was_pressed_over() {
        for (source, other) in [
            ("hda_bump", "hda"),
            ("hda_bump", "cam"),
            ("bump", "section"),
            ("atc", "police"),
            ("vturn", "hda_ramp"),
            ("hda_ramp", "vturn"),
            ("road", "school"),
            ("atc", "atc2"),
            ("vturn", "route"),
        ] {
            let mut s = serv(1);
            let mut c = car(50., false);
            let both = [(30., source), (40., other), (f64::INFINITY, "route")];
            assert_eq!(tick(&mut s, &c, &both), (30., source.into()));
            c.gas_pressed = true;
            // The driver's speed, whatever else is active.
            assert_eq!(tick(&mut s, &c, &both), (50., "gas".into()), "{source}");
            c.gas_pressed = false;
            assert_eq!(tick(&mut s, &c, &both), (40., other.into()), "{source}");
            // It ends, rises over the floor or is alone: the floor is back.
            assert_eq!(
                tick(&mut s, &c, &[(30., source), (60., other)]),
                (50., "gas".into())
            );
            assert_eq!(tick(&mut s, &c, &both[..1]), (50., "gas".into()));
        }
    }

    #[test]
    fn of_several_others_the_slowest_counts_and_bumps_keep_their_own_rule() {
        let mut s = serv(1);
        let mut c = car(70., false);
        let all = [
            (30., "atc"),
            (60., "vturn"),
            (35., "hda_bump"),
            (55., "hda"),
        ];
        tick(&mut s, &c, &all);
        c.gas_pressed = true;
        assert_eq!(tick(&mut s, &c, &all), (70., "gas".into()));
        c.gas_pressed = false;
        // Above 60 km/h a bump stays hidden (BUMP_RESUME_MAX_KPH).
        assert_eq!(tick(&mut s, &c, &all), (55., "hda".into()));
        c.v_ego = 50. / 3.6;
        let bump = (35., "hda_bump");
        assert_eq!(
            s.navigation_overrides(&c, (30., "atc"), false, 0., bump, &all),
            (35., "hda_bump".into())
        );
    }

    #[test]
    fn enforced_cameras_and_the_route_are_as_before() {
        for source in ["cam", "section", "police", "hda", "school"] {
            let mut s = serv(1);
            let mut c = car(80., false);
            let two = [(50., source), (60., "road")];
            tick(&mut s, &c, &two);
            c.gas_pressed = true;
            assert_eq!(tick(&mut s, &c, &two), (50., source.into()));
        }
        let mut s = serv(1);
        let two = [(50., "route"), (60., "road")];
        assert_eq!(tick(&mut s, &car(80., true), &two), (80., "gas".into()));
        assert_eq!(tick(&mut s, &car(80., false), &two), (50., "route".into()));
    }

    /// test_route_gas_override_releases_before_next_turn_target
    #[test]
    fn a_route_floor_lasts_only_while_the_pedal_is_held() {
        let mut s = serv(2);
        s.speed.last_source = "route".into();
        assert_eq!(
            floor(&mut s, &car(65., true), 80., "route"),
            (80., "route".into())
        );
        assert_eq!(
            floor(&mut s, &car(65., true), 50., "route"),
            (65., "gas".into())
        );
        assert_eq!(
            floor(&mut s, &car(62., false), 45., "route"),
            (45., "route".into())
        );
        assert_eq!(s.speed.gas_override, 0.);
    }

    /// test_route_does_not_inherit_latched_road_override
    #[test]
    fn a_route_does_not_inherit_a_road_floor() {
        let mut s = serv(2);
        s.speed.last_source = "road".into();
        s.speed.gas_override = 80.;
        assert_eq!(
            floor(&mut s, &car(60., false), 25., "route"),
            (25., "route".into())
        );
    }

    /// test_active_speed_bump_limits_accelerator_floor_after_pedal_release
    #[test]
    fn a_bump_behind_a_kept_floor_comes_back_after_the_pedal_is_released() {
        for (source, bump_source) in [
            ("hda_bump", "hda_bump"),
            ("bump", "bump"),
            ("hda_atc", "hda_bump"),
            ("atc", "bump"),
        ] {
            let mut s = serv(1);
            let mut c = car(43., false);
            overrides(&mut s, &c, 30., source, (30., bump_source));
            c.gas_pressed = true;
            assert_eq!(
                overrides(&mut s, &c, 30., source, (30., bump_source)),
                (43., "gas".into())
            );
            c.gas_pressed = false;
            let bump = if source == bump_source { 30. } else { 37. };
            assert_eq!(
                overrides(&mut s, &c, 30., source, (bump, bump_source)),
                (bump, bump_source.into()),
                "{source}"
            );
        }
    }

    /// test_accelerator_floor_is_preserved_without_a_lower_bump_target
    #[test]
    fn without_a_lower_bump_the_floor_stays() {
        for bump in [250., 60.] {
            let mut s = serv(2);
            let mut c = car(43., true);
            overrides(&mut s, &c, 30., "hda", (bump, "hda_bump"));
            c.gas_pressed = false;
            assert_eq!(
                overrides(&mut s, &c, 30., "hda", (bump, "hda_bump")),
                (43., "gas".into())
            );
        }
    }

    /// test_bump_arbitration_preserves_a_lower_enforced_camera_target
    #[test]
    fn a_lower_camera_target_is_kept() {
        let mut s = serv(1);
        assert_eq!(
            overrides(&mut s, &car(43., false), 30., "hda", (37., "hda_bump")),
            (30., "hda".into())
        );
    }

    /// test_bump_arbitration_preserves_accelerator_floor_on_fast_roads
    #[test]
    fn on_fast_roads_the_floor_is_kept_after_release() {
        for (kph, road) in [(61., 0), (43., 1), (43., 2), (43., 3)] {
            let mut s = serv(1);
            let mut c = car(kph, true);
            c.navi_motorway = road == 1;
            c.vehicle_navi_controlled_access_road = road == 2;
            c.vehicle_navi_curve_road_allowed = road == 3;
            let ego = c.v_ego * 3.6;
            assert_eq!(
                overrides(&mut s, &c, 30., "hda_bump", (30., "hda_bump")),
                (ego, "gas".into())
            );
            c.gas_pressed = false;
            assert_eq!(
                overrides(&mut s, &c, 30., "hda_bump", (30., "hda_bump")),
                (ego, "gas".into()),
                "{kph} {road}"
            );
        }
    }
}
