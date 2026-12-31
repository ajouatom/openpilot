use super::{CarState, CarrotServ, RearEvent};

pub fn current_speed(distance: f64, target: (f64, f64), deceleration: f64) -> f64 {
    let (safe_kph, safe_time) = target;
    let safe_ms = safe_kph / 3.6;
    let distance = distance - safe_ms * safe_time;
    if distance <= 0. {
        return safe_kph;
    }
    let temp = safe_ms.powi(2) + 2. * deceleration * distance;
    let speed = if temp < 0. { safe_ms } else { temp.sqrt() };
    safe_kph.max(250_f64.min(speed * 3.6))
}

pub fn countdown(distance: f64, previous: (f64, i64), v_ego: f64) -> (i64, f64, bool) {
    if distance <= 0. {
        return (100, 0., false);
    }
    let calculated = num_traits::ToPrimitive::to_i64(
        &(((distance - v_ego).max(1.) / v_ego.max(1.)) + 0.5).trunc(),
    )
    .unwrap_or(i64::MAX);
    let new_target = previous.0 > 0. && distance - previous.0 > 20_f64.max(v_ego * 2.);
    let rearmed = new_target && previous.1 <= 11;
    let left = if new_target {
        calculated
    } else {
        previous.1.min(calculated)
    };
    (if rearmed { 100 } else { left }, distance, rearmed)
}

impl CarrotServ {
    /// carrot_serv `_external_sdi_active`: an external camera, section or
    /// bump that still applies.
    pub fn external_sdi(&self) -> bool {
        let (kind, mode) = (self.nav.speed_type, self.settings.control_mode);
        if !self.speed.external_active || kind < 0 || self.nav.speed_limit <= 0. {
            return false;
        }
        // Waze has its own alert lifetime and does not use the Carrot SDI mode.
        if matches!(kind, 100 | 101) {
            return self.nav.speed_distance >= -250.;
        }
        !(self.off_route || mode <= 0 || (kind == 22 && mode < 2) || (kind == 7 && mode < 3))
            && self.nav.speed_distance > 0.
    }
    /// The external SDI or a rear-camera hold that has not reached its end.
    pub fn external_safety(&self) -> bool {
        if self.external_sdi() {
            return true;
        }
        if !self.speed.external_active || self.settings.control_mode <= 0 || self.off_route {
            return false;
        }
        self.settings.rear_hold_distance > 0.
            && self
                .speed
                .rear_events
                .iter()
                .any(|e| e.target + self.settings.rear_hold_distance > self.speed.total_distance)
    }
    pub fn bump_active(&self, distance: f64) -> bool {
        distance > self.settings.bump_end_distance
    }
    /// carrot_serv `_vehicle_speed_camera_enabled`. A connected app still owns
    /// bumps, sections and school zones; only the spot camera falls back, and
    /// not over an external alert or rear-camera hold.
    pub fn vehicle_camera(&self, car: &CarState) -> bool {
        if self.speed.external_active && (self.external_safety() || car.school_zone_active) {
            return false;
        }
        self.settings.camera_control_mode > 0
            && car.speed_limit > 0.
            && car.speed_limit_distance > 0.
            && !(car.school_zone_active && self.speed.school_suppressed)
            && !(self.settings.camera_control_mode == 3 && car.gas_pressed)
    }
    /// carrot_serv `_update_vehicle_bump_passed`: only with the setting on.
    /// Called every tick, as the detector counts the driven metres.
    pub fn update_bump_passed(&mut self, car: Option<&CarState>, delta: f64) {
        self.speed.bump_passed = false;
        if !self.settings.bump_shake_release {
            // Off, nobody counts the metres: on again, no old bump may match the next one.
            self.speed.bump_shake = Default::default();
            return;
        }
        let Some(car) = car else {
            return;
        };
        let distance = if self.vehicle_bump_enabled() && self.bump_active(car.speed_bump_distance) {
            car.speed_bump_distance
        } else {
            0.
        };
        self.speed.bump_passed = self.speed.bump_shake.update(delta, distance, car.pose);
    }
    /// The stock speed bump may slow the car (its distance aside).
    pub fn vehicle_bump_enabled(&self) -> bool {
        !self.speed.external_active
            && self.settings.vehicle_can_control != 0
            && self.settings.control_mode >= 2
    }
    pub fn vehicle_school(&mut self, car: &CarState) -> bool {
        if !car.school_zone_active {
            self.speed.school_override_since = None;
            self.speed.school_suppressed = false;
            return false;
        }
        !self.speed.external_active
            && self.settings.school_control
            && self.settings.camera_control_mode > 0
            && !self.speed.school_suppressed
            && !(self.settings.camera_control_mode == 3 && car.gas_pressed)
    }
    /// Decode card's section allowance in the same units for display and
    /// candidate selection. card writes SET / factor as a Float32 when SET
    /// binds. Multiplying the promoted value back can yield 117.999998 for
    /// 118. Recover SET only if it has exactly that wire representation.
    pub(super) fn section_target(&self, car: &CarState) -> f64 {
        let factor = self.settings.safety_factor;
        let set = car.v_cruise_cluster;
        if self.settings.section_avg_control
            && factor > 0.
            && set > 0.
            && set < 250.
            && num_traits::ToPrimitive::to_f32(&(set / factor)).map(f64::from)
                == Some(car.vehicle_navi_speed)
        {
            return set;
        }
        car.vehicle_navi_speed * factor
    }

    pub fn vehicle_section(&self, car: &CarState) -> bool {
        !self.speed.external_active
            && self.settings.vehicle_can_control != 0
            && self.settings.camera_control_mode > 0
            && car.vehicle_navi_section_active
            && car.vehicle_navi_speed > 0.
            && !(self.settings.camera_control_mode == 3 && car.gas_pressed)
    }
    /// carrot_serv `_vehicle_navi_curve_available`: a ramp profile handed over
    /// to a recalculating route (state 2) still counts.
    pub fn vehicle_curve_available(car: &CarState) -> bool {
        let route_active = car.vehicle_navi_curve_route_active;
        let route_state = car.vehicle_navi_curve_route_state;
        let handed_off_ramp = route_state == 2 && car.vehicle_navi_curve_is_ramp;
        car.vehicle_navi_curve_road_allowed
            && (route_active || matches!(route_state, 0 | 1) || handed_off_ramp)
            && car.vehicle_navi_curve_speed > 0.
            && car.vehicle_navi_curve_curvature.abs() >= 1e-7
    }
    pub fn vehicle_curve_enabled(&self, car: &CarState) -> bool {
        if self.speed.external_active || !Self::vehicle_curve_available(car) {
            return false;
        }
        // A ramp curve has its own switch: VehicleNaviRampCurveControl alone
        // (default on) allows it with VehicleNaviCurveControl off.
        let ramp = car.vehicle_navi_curve_is_ramp;
        let allowed = if ramp {
            self.settings.vehicle_ramp_curve_control
        } else {
            self.settings.vehicle_curve_control
        };
        if !allowed {
            return false;
        }
        let state = car.vehicle_navi_curve_route_state;
        car.vehicle_navi_curve_route_active
            || (self.settings.vehicle_curve_mpp_control && (state == 0 || (ramp && state == 2)))
    }
    pub fn vehicle_curve_calculated_speed(&self, car: &CarState) -> f64 {
        if self.speed.external_active || !Self::vehicle_curve_available(car) {
            return 0.;
        }
        if car.vehicle_navi_curve_is_ramp && !self.settings.vehicle_ramp_curve_control {
            return 0.;
        }
        let target_speed = self
            .settings
            .curve_lower_limit
            .max(car.vehicle_navi_curve_speed * self.settings.vehicle_curve_speed_factor);
        current_speed(
            car.vehicle_navi_curve_distance,
            (target_speed, self.settings.vehicle_curve_control_end),
            self.settings.deceleration,
        )
    }
    pub fn vehicle_curve_speed(&self, car: &CarState) -> f64 {
        if !self.vehicle_curve_enabled(car) {
            return 250.;
        }
        self.vehicle_curve_calculated_speed(car)
    }
    pub fn vehicle_curve_display(&self, car: Option<&CarState>) -> (f64, bool) {
        let Some(car) = car else {
            return (0., false);
        };
        let speed = self.vehicle_curve_calculated_speed(car).clamp(0., 250.);
        // carrot_serv `_vehicle_navi_curve_display_speed`: nothing at 0 or 250,
        // nor a far preview 20 km/h above both the speed and the set speed.
        let ego = (car.v_ego * 3.6).max(0.);
        let cruise = (car.cruise_speed_cluster * 3.6).max(0.);
        if speed <= 0. || speed >= 250. || (ego > 5. && speed > ego.max(cruise) + 20.) {
            return (0., false);
        }
        (speed, car.vehicle_navi_curve_is_ramp)
    }
    /// carrot_serv `_external_route_active`: external route guidance in
    /// progress, not merely a connected app. Route ownership (Mapbox) stays
    /// with `wire::external_route_connected`.
    pub fn external_route_active(&self) -> bool {
        let owner = self
            .projected
            .as_ref()
            .and_then(|p| p.selection.snapshot.as_ref());
        if let Some(s) = owner.filter(|s| s.source == crate::sources::Source::CarrotNaviV2) {
            let c = &s.control;
            return !c.off_route
                && (c.guidance_active
                    || c.current.present
                    || c.next.present
                    || c.remaining_distance_m > 0.
                    || c.route_points.len() >= 2);
        }
        // Legacy packets: a destination or a turn that has not expired.
        let nav = &self.nav;
        nav.active_count > 0
            && nav.active_sdi_count > 0
            && (nav.goal_distance > 0. || nav.turn_info >= 0 || nav.next_turn_info >= 0)
    }
    pub fn vehicle_junction_display(&self, car: Option<&CarState>) -> (u8, u8, i32) {
        let Some(car) = car else {
            return (0, 0, 0);
        };
        if self.external_route_active() {
            return (0, 0, 0);
        }
        let jtype = car.vehicle_navi_junction_type;
        if !matches!(jtype, 1 | 2) {
            return (0, 0, 0);
        }
        let jside = car.vehicle_navi_junction_side;
        let jdist = num_traits::ToPrimitive::to_i32(&car.vehicle_navi_junction_distance.round())
            .unwrap_or(0)
            .max(0);
        (jtype, jside, jdist)
    }
    pub fn vehicle_display(&self, car: Option<&CarState>) -> (bool, i64, bool) {
        let Some(car) = car else {
            return (false, 0, false);
        };
        let external = self.speed.external_active;
        if self.settings.vehicle_can_control == 0
            || !car.vehicle_navi_active
            || (external && !self.vehicle_camera(car))
        {
            return (false, 0, false);
        }
        // With an app connected, use the camera limit even if vehicleNaviSpeed
        // holds a section allowance.
        let limit = if external {
            car.speed_limit
        } else {
            car.vehicle_navi_speed
        };
        let speed = if car.school_zone_active {
            30.
        } else if limit > 0. {
            let speed = if !external && car.vehicle_navi_section_active {
                self.section_target(car)
            } else {
                limit * self.settings.safety_factor
            }
            .trunc();
            // joongyu01/carrot-wip-dev: an unlocked section overwrites
            // vehicleNaviSpeed with its bank allowance (up to 250 km/h), so
            // the display never exceeds the set speed; 0 = paddle decel.
            let v_cruise = car.v_cruise_cluster.trunc();
            if v_cruise > 0. && car.cruise_enabled {
                speed.min(v_cruise)
            } else {
                speed
            }
        } else if self.bump_active(car.speed_bump_distance) && !self.speed.bump_passed {
            self.settings.bump_speed
        } else {
            0.
        };
        let speed = num_traits::ToPrimitive::to_i64(&speed.trunc()).unwrap_or(0);
        (
            speed > 0,
            speed,
            !external && car.vehicle_navi_section_active,
        )
    }
    pub fn update_external(&mut self) -> bool {
        let active =
            self.navi_active || self.nav.active_count > 0 || self.nav.active_kisa_count > 0;
        let changed = active != self.speed.external_active;
        self.speed.external_active = active;
        if changed {
            self.speed.rear_events.clear();
            self.speed.speed_countdown_distance = 0.;
            self.speed.turn_countdown_distance = 0.;
            self.speed.left_speed_seconds = 100;
            self.speed.left_turn_seconds = 100;
            self.speed.gas_override = 0.;
            self.speed.school_override_since = None;
            self.speed.school_suppressed = false;
            self.speed.bump_hold.clear();
        }
        changed
    }
    pub fn rear_camera(&mut self, car: Option<&CarState>, delta: f64) -> (f64, f64) {
        let hold = self.settings.rear_hold_distance;
        if car.is_none()
            || delta < 0.
            || !self.speed.external_active
            || self.settings.control_mode <= 0
            || hold <= 0.
            || self.off_route
        {
            self.speed.rear_events.clear();
            return (250., 0.);
        }
        self.speed
            .rear_events
            .retain(|e| e.target + hold > self.speed.total_distance);
        if self.nav.active_carrot > 1
            && matches!(self.nav.speed_type, 75 | 76)
            && self.nav.speed_distance > 0.
            && self.nav.speed_distance <= 50.
            && self.nav.speed_limit > 0.
        {
            let target = self.speed.total_distance + self.nav.speed_distance;
            if let Some(event) = self
                .speed
                .rear_events
                .iter_mut()
                .find(|e| (e.target - target).abs() <= 40.)
            {
                event.speed = event.speed.min(self.nav.speed_limit);
            } else {
                self.speed.rear_events.push(RearEvent {
                    target,
                    speed: self.nav.speed_limit,
                });
            }
        }
        self.speed
            .rear_events
            .iter()
            .min_by(|a, b| a.speed.total_cmp(&b.speed))
            .map_or((250., 0.), |e| {
                (
                    e.speed,
                    (e.target + hold - self.speed.total_distance).max(0.),
                )
            })
    }
    /// carrot_serv `_speed_countdown_distance`: with an app connected, its SDI
    /// distance, else the stock camera's when that may slow the car.
    pub fn countdown_distance(&self, car: Option<&CarState>) -> f64 {
        let vehicle =
            car.filter(|c| self.settings.vehicle_can_control != 0 && c.vehicle_navi_active);
        if self.speed.external_active {
            if self.external_sdi() {
                return if self.nav.speed_type == 22 && self.settings.countdown_mode == 1 {
                    0.
                } else {
                    self.nav.speed_distance.max(0.)
                };
            }
            return vehicle
                .filter(|c| self.vehicle_camera(c))
                .map_or(0., |c| c.speed_limit_distance);
        }
        let mut distance = f64::INFINITY;
        if let Some(car) = vehicle {
            if car.speed_limit_distance > 0. {
                distance = car.speed_limit_distance;
            }
            if self.settings.countdown_mode >= 2 && car.speed_bump_distance > 0. {
                distance = distance.min(car.speed_bump_distance);
            }
        }
        if distance.is_infinite() {
            0.
        } else {
            distance
        }
    }
    pub fn countdown_alert(&mut self, left: i64, source: &str, ego_kph: f64) {
        if left > 11 {
            self.speed.left_seconds = 100;
            self.speed.max_left_seconds = 100;
            self.speed.carrot_left_seconds = 100;
            self.speed.sdi_inform = false;
            return;
        }
        self.speed.sdi_inform = matches!(source, "cam" | "hda");
        self.speed.max_left_seconds =
            (num_traits::ToPrimitive::to_i64(&(ego_kph / 10.).trunc()).unwrap_or(0) + 1)
                .clamp(6, 11);
        if left != self.speed.left_seconds {
            if left == self.speed.max_left_seconds && self.speed.sdi_inform {
                self.speed.carrot_left_seconds = 11;
            } else if (1..self.speed.max_left_seconds).contains(&left)
                || (left == 0 && self.speed.left_seconds == 1)
            {
                self.speed.carrot_left_seconds = left;
            }
            self.speed.left_seconds = left;
        }
    }
}

#[cfg(test)]
mod vehicle_curve_tests {
    use super::{CarState, CarrotServ};
    use crate::serv::settings::Settings;

    fn serv(curve_on: bool, mpp: bool, ramp: bool) -> CarrotServ {
        let mut settings: Settings = serde_json::from_value(serde_json::json!({
            "bump_speed": 0., "bump_time": 0., "bump_end_distance": 0.,
            "control_end": 0., "rear_hold_distance": 0., "control_mode": 0,
            "vehicle_can_control": 0, "school_control": false, "camera_control_mode": 0,
            "safety_factor": 1., "deceleration": 1.2, "countdown_mode": 0,
            "turn_speed_mode": 0, "map_turn_factor": 1., "auto_turn_speed": 0.,
            "auto_turn_map_change": 0, "auto_turn_control": 0, "auto_turn_end": 0.,
            "curve_lower_limit": 30., "is_metric": true, "road_limit_offset": 0.,
            "curve_factor": 1., "language": "ko"
        }))
        .unwrap();
        settings.vehicle_curve_control = curve_on;
        settings.vehicle_curve_mpp_control = mpp;
        settings.vehicle_ramp_curve_control = ramp;
        CarrotServ::new(settings)
    }

    fn curve_car(route_active: bool, route_state: u8, is_ramp: bool) -> CarState {
        CarState {
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_route_active: route_active,
            vehicle_navi_curve_route_state: route_state,
            vehicle_navi_curve_speed: 70.,
            vehicle_navi_curve_curvature: 0.005,
            vehicle_navi_curve_distance: 80.,
            vehicle_navi_curve_is_ramp: is_ramp,
            ..CarState::default()
        }
    }

    #[test]
    fn a_section_limited_by_set_round_trips_without_rounding_up_other_limits() {
        let mut serv = serv(false, false, false);
        serv.settings.vehicle_can_control = 1;
        serv.settings.section_avg_control = true;
        serv.settings.safety_factor = 1.07;
        for set in [118., 123., 124., 125., 130.] {
            let raw = num_traits::ToPrimitive::to_f32(&(set / 1.07)).unwrap();
            let mut car = CarState {
                vehicle_navi_active: true,
                vehicle_navi_speed: f64::from(raw),
                vehicle_navi_section_active: true,
                v_cruise_cluster: set,
                cruise_enabled: true,
                ..CarState::default()
            };
            assert_eq!(serv.section_target(&car), set);
            assert_eq!(serv.vehicle_display(Some(&car)).1 as f64, set);
            car.vehicle_navi_speed = f64::from(raw.next_down());
            assert!(serv.section_target(&car) < set);
            assert_eq!(serv.vehicle_display(Some(&car)).1 as f64, set - 1.);
            car.vehicle_navi_speed = 110.;
            assert_eq!(serv.section_target(&car), 110. * 1.07);
        }
    }

    #[test]
    fn the_navi_display_speed_stays_at_or_below_the_set_speed_while_engaged() {
        let mut serv = serv(false, false, false);
        serv.settings.vehicle_can_control = 1;
        let mut car = CarState {
            vehicle_navi_active: true,
            vehicle_navi_speed: 250., // an unlocked section's bank allowance
            vehicle_navi_section_active: true,
            v_cruise_cluster: 100.,
            cruise_enabled: true,
            ..CarState::default()
        };
        assert_eq!(serv.vehicle_display(Some(&car)), (true, 100, true));
        car.cruise_enabled = false; // not engaged: the navigation value as is
        assert_eq!(serv.vehicle_display(Some(&car)), (true, 250, true));
        car.cruise_enabled = true;
        car.v_cruise_cluster = 0.; // paddle decel shows 0: no cap
        assert_eq!(serv.vehicle_display(Some(&car)), (true, 250, true));
        car.v_cruise_cluster = 100.;
        car.vehicle_navi_speed = 80.; // a lower navigation speed wins
        assert_eq!(serv.vehicle_display(Some(&car)), (true, 80, true));
    }

    #[test]
    fn curve_control_respects_master_mpp_ramp_and_external_nav() {
        let car_route = curve_car(true, 1, false);
        assert_eq!(
            serv(false, true, true).vehicle_curve_speed(&car_route),
            250.
        );
        assert!(serv(true, true, true).vehicle_curve_speed(&car_route) < 250.);

        let car_mpp = curve_car(false, 0, false);
        assert!(serv(true, true, true).vehicle_curve_speed(&car_mpp) < 250.);
        assert_eq!(serv(true, false, true).vehicle_curve_speed(&car_mpp), 250.);

        let car_ramp = curve_car(true, 1, true);
        assert!(serv(true, true, true).vehicle_curve_speed(&car_ramp) < 250.);
        assert_eq!(serv(true, true, false).vehicle_curve_speed(&car_ramp), 250.);

        let mut ext = serv(true, true, true);
        ext.speed.external_active = true;
        assert_eq!(ext.vehicle_curve_speed(&car_route), 250.);
    }

    /// carrot_serv test_connected_external_allows_only_stock_camera_without_a_hazard
    #[test]
    fn a_connected_app_allows_only_the_stock_camera_without_a_hazard() {
        for connection in 0..3 {
            let mut car = CarState {
                v_ego: 20.,
                speed_limit: 50.,
                speed_limit_distance: 30.,
                speed_bump_distance: 20.,
                school_zone_active: true,
                vehicle_navi_active: true,
                vehicle_navi_section_active: true,
                vehicle_navi_speed: 50.,
                ..CarState::default()
            };
            let mut s = serv(false, true, true);
            s.settings.camera_control_mode = 1;
            s.settings.vehicle_can_control = 1;
            s.settings.school_control = true;
            s.settings.control_mode = 2;
            s.settings.countdown_mode = 2;
            s.settings.bump_end_distance = 2.;
            s.settings.safety_factor = 1.05;
            match connection {
                0 => s.nav.active_count = 1,
                1 => s.nav.active_kisa_count = 1,
                _ => s.navi_active = true,
            }
            assert!(s.update_external());
            assert!(!s.update_external());
            // a school zone keeps every stock source off while connected
            assert!(!s.vehicle_camera(&car));
            assert!(!s.vehicle_bump_enabled());
            assert!(!s.vehicle_school(&car));
            assert!(!s.vehicle_section(&car));
            assert_eq!(s.vehicle_display(Some(&car)), (false, 0, false));
            assert_eq!(s.countdown_distance(Some(&car)), 0.);
            car.school_zone_active = false;
            car.vehicle_navi_speed = 90.; // a section allowance must not override the spot camera
            assert!(s.vehicle_camera(&car));
            assert_eq!(s.vehicle_display(Some(&car)), (true, 52, false));
            (car.v_cruise_cluster, car.cruise_enabled) = (45., true);
            assert_eq!(s.vehicle_display(Some(&car)), (true, 45, false));
            (car.v_cruise_cluster, car.cruise_enabled) = (0., false);
            car.vehicle_navi_speed = 50.;
            // the closer stock bump stays excluded
            assert_eq!(s.countdown_distance(Some(&car)), 30.);
            car.school_zone_active = true;
            (s.nav.speed_type, s.nav.speed_distance, s.nav.speed_limit) = (22, 13., 25.);
            assert_eq!(s.countdown_distance(Some(&car)), 13.);
            s.settings.countdown_mode = 1;
            assert_eq!(s.countdown_distance(Some(&car)), 0.);
            s.settings.countdown_mode = 2;
            s.speed.left_speed_seconds = 0;
            s.speed.left_turn_seconds = 0;
            s.speed.speed_countdown_distance = 13.;
            s.speed.turn_countdown_distance = 13.;
            s.speed.gas_override = 80.;
            s.speed.school_suppressed = true;
            (s.nav.active_count, s.nav.active_kisa_count, s.navi_active) = (0, 0, false);
            assert!(s.update_external());
            assert_eq!(
                (
                    s.speed.left_speed_seconds,
                    s.speed.left_turn_seconds,
                    s.speed.speed_countdown_distance,
                    s.speed.turn_countdown_distance,
                    s.speed.gas_override
                ),
                (100, 100, 0., 0., 0.)
            );
            assert!(s.vehicle_camera(&car));
            assert!(s.vehicle_bump_enabled() && s.bump_active(car.speed_bump_distance));
            assert!(s.vehicle_school(&car));
            assert!(s.vehicle_section(&car));
            assert_eq!(s.vehicle_display(Some(&car)), (true, 30, true));
            assert_eq!(
                s.countdown_distance(Some(&car)),
                20.,
                "stale external distance ignored"
            );
        }
    }

    /// carrot_serv test_carrot_serv_curve_gates_scaling_and_external_nav_priority
    #[test]
    fn ramp_and_regular_curves_have_their_own_switches() {
        let mut s = serv(false, true, true);
        s.settings.deceleration = 2.;
        s.settings.curve_lower_limit = 30.;
        let mut car = CarState {
            v_ego: 20.,
            vehicle_navi_curve_road_allowed: true,
            vehicle_navi_curve_route_state: 0,
            vehicle_navi_curve_distance: 120.,
            vehicle_navi_curve_speed: 55.,
            vehicle_navi_curve_curvature: 1. / 60.,
            vehicle_navi_junction_type: 1,
            vehicle_navi_junction_side: 2,
            vehicle_navi_junction_distance: 180.,
            ..CarState::default()
        };
        let expected = super::current_speed(120., (55., 3.), 2.);
        // regular curves off, ramp curves on: only the ramp slows
        assert_eq!(s.vehicle_curve_speed(&car), 250.);
        let (display, _) = s.vehicle_curve_display(Some(&car));
        assert!((55. ..250.).contains(&display), "{display}");
        car.vehicle_navi_curve_is_ramp = true;
        assert!((s.vehicle_curve_speed(&car) - expected).abs() < 1e-9);
        s.settings.vehicle_ramp_curve_control = false;
        assert_eq!(s.vehicle_curve_speed(&car), 250.);
        s.settings.vehicle_ramp_curve_control = true;
        // a far preview more than 20 km/h above both the speed (72) and the
        // set speed is not shown
        car.vehicle_navi_curve_distance = 300.;
        let far = super::current_speed(300., (55., 3.), 2.);
        assert!(far > 92. && far < 250., "{far}");
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
        car.cruise_speed_cluster = 120. / 3.6;
        assert_eq!(s.vehicle_curve_display(Some(&car)), (far, true));
        car.cruise_speed_cluster = 0.;
        car.vehicle_navi_curve_distance = 1200.;
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
        car.vehicle_navi_curve_distance = 120.;
        s.settings.vehicle_curve_control = true;
        assert!((s.vehicle_curve_speed(&car) - expected).abs() < 1e-9);
        // ramp switch off, regular on: the regular curve only
        s.settings.vehicle_ramp_curve_control = false;
        assert_eq!(s.vehicle_curve_speed(&car), 250.);
        car.vehicle_navi_curve_is_ramp = false;
        assert!((s.vehicle_curve_speed(&car) - expected).abs() < 1e-9);
        car.vehicle_navi_curve_is_ramp = true;
        s.settings.vehicle_ramp_curve_control = true;
        // a local road blocks both
        car.vehicle_navi_curve_road_allowed = false;
        assert_eq!(s.vehicle_curve_speed(&car), 250.);
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
        car.vehicle_navi_curve_road_allowed = true;
        // a connected app suppresses curves; only its route guidance hides
        // the junction
        s.speed.external_active = true;
        assert_eq!(s.vehicle_curve_speed(&car), 250.);
        assert_eq!(s.vehicle_curve_display(Some(&car)), (0., false));
        assert_eq!(s.vehicle_junction_display(Some(&car)), (1, 2, 180));
        (s.nav.active_count, s.nav.active_sdi_count) = (80, 200);
        s.nav.goal_distance = 3000.;
        assert_eq!(s.vehicle_junction_display(Some(&car)), (0, 0, 0));
    }

    #[test]
    fn a_ramp_handed_to_a_recalculating_route_still_slows_under_mpp() {
        let car = curve_car(false, 2, true);
        assert!(serv(false, true, true).vehicle_curve_speed(&car) < 250.);
        assert_eq!(serv(false, false, true).vehicle_curve_speed(&car), 250.);
        let regular = curve_car(false, 2, false);
        assert_eq!(serv(true, true, true).vehicle_curve_speed(&regular), 250.);
    }

    #[test]
    fn junction_display_hides_only_during_external_route_guidance() {
        let car = CarState {
            vehicle_navi_junction_type: 1,
            vehicle_navi_junction_side: 2,
            vehicle_navi_junction_distance: 149.6,
            ..CarState::default()
        };
        let mut s = serv(true, true, true);
        assert_eq!(s.vehicle_junction_display(Some(&car)), (1, 2, 150));
        s.speed.external_active = true;
        (s.nav.active_count, s.nav.active_sdi_count) = (80, 200);
        assert_eq!(s.vehicle_junction_display(Some(&car)), (1, 2, 150));
        for guide in 0..3 {
            match guide {
                0 => s.nav.goal_distance = 3000.,
                1 => s.nav.turn_info = 1,
                _ => s.nav.next_turn_info = 2,
            }
            assert_eq!(s.vehicle_junction_display(Some(&car)), (0, 0, 0));
            (s.nav.goal_distance, s.nav.turn_info, s.nav.next_turn_info) = (0., -1, -1);
        }
    }
}
