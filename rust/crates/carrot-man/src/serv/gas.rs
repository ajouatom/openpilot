use super::{CarState, CarrotServ};

/// Near a junction turn the gas floor is at most this much above the curve cap
/// (1.3 = 1.7 times the cap's lateral acceleration, about 3 m/s2).
const TURN_GAS_RATIO: f64 = 1.3;
/// Distance to the turn point from which that holds.
const TURN_GAS_DIST_M: f64 = 150.;

impl CarrotServ {
    /// One press of the pedal under a curve cap keeps that speed as the floor
    /// until the cap's source changes or the brake is pressed. Before a junction
    /// turn the cap keeps falling, so the floor hid the whole slowdown and the
    /// driver had to brake (00000cf5: 9 of 15 such floors were within 150 m of a
    /// turn, e.g. 58 km/h held to 28 m before a right turn whose cap was 29).
    /// Once the pedal is released, the floor there follows the cap down and
    /// stays down for the rest of that cap.
    fn hold_gas_floor_to_turn(&mut self, car: &CarState, desired: f64, source: &str) {
        let curve = matches!(source, "route" | "vturn" | "atc" | "atc2");
        // left, right, U-turn
        let turn = matches!(self.nav.turn_info, 1 | 2 | 7)
            && self.nav.x_turn_distance > 0.
            && self.nav.x_turn_distance <= TURN_GAS_DIST_M;
        if curve && turn && !car.gas_pressed {
            self.speed.gas_override = self.speed.gas_override.min(desired * TURN_GAS_RATIO);
        }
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

    fn serv(turn_info: i64, distance: f64) -> CarrotServ {
        let settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":0,"school_control":false,"camera_control_mode":0,"safety_factor":0.,"deceleration":0.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
        let mut s = CarrotServ::new(settings);
        s.nav.turn_info = turn_info;
        s.nav.x_turn_distance = distance;
        s
    }

    fn at(s: &mut CarrotServ, kph: f64, gas: bool, cap: f64) -> (f64, String) {
        let car = CarState {
            v_ego: kph / 3.6,
            gas_pressed: gas,
            ..CarState::default()
        };
        s.gas_floor(&car, cap, "route", false, 0.)
    }

    /// 58 km/h under a route cap: the pedal pressed once, then released.
    fn pressed(turn_info: i64, distance: f64) -> CarrotServ {
        let mut s = serv(turn_info, distance);
        at(&mut s, 58., false, 57.);
        assert_eq!(at(&mut s, 58., true, 55.), (58., "gas".into()));
        s
    }

    #[test]
    fn the_floor_follows_the_cap_down_before_a_junction_turn() {
        let mut s = pressed(2, 140.);
        // a small margin over the cap stays the driver's
        assert_eq!(at(&mut s, 58., false, 50.), (58., "gas".into()));
        s.nav.x_turn_distance = 60.;
        assert_eq!(at(&mut s, 56., false, 40.), (52., "gas".into()));
        s.nav.x_turn_distance = 28.;
        assert_eq!(at(&mut s, 50., false, 30.), (39., "gas".into()));
        // past the turn point, still in the corner: the floor does not come back
        s.nav.x_turn_distance = -3.;
        assert_eq!(at(&mut s, 40., false, 20.), (39., "gas".into()));
        // the pedal itself is never limited
        s.nav.x_turn_distance = 20.;
        assert_eq!(at(&mut s, 45., true, 25.), (45., "gas".into()));
    }

    #[test]
    fn away_from_a_turn_or_at_a_fork_the_floor_stays() {
        for (turn_info, distance) in [(2, 300.), (4, 60.), (-1, 60.), (2, -3.)] {
            let mut s = pressed(turn_info, distance);
            assert_eq!(
                at(&mut s, 58., false, 30.),
                (58., "gas".into()),
                "{turn_info} {distance}"
            );
        }
    }
}
