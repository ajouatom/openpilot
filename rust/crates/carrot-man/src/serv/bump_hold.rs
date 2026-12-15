//! carrot_serv `_effective_vehicle_bump_distance`: an imminent stock speed
//! bump (CAN 0x093) is held briefly by wheel distance when its distance drops
//! out mid-approach (3c8 s23: 58.1 m -> 0 m -> 39.0 m for 1.04 s). Gas, brake,
//! a raised set speed or a turn of the wheel ends the hold at once.
use super::CarState;

/// Only a bump this close is held (m).
pub const HOLD_MAX_DIST: f64 = 80.;
/// For at most this long (s).
pub const HOLD_S: f64 = 1.8;
/// The hold ends at this wheel angle (deg).
pub const MAX_STEER_DEG: f64 = 45.;

#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct BumpHold {
    dist: f64,
    time: f64,
    last_mono: f64,
    last_v_cruise: f64,
}

impl BumpHold {
    pub fn clear(&mut self) {
        self.dist = 0.;
        self.time = 0.;
        self.last_mono = 0.;
    }

    /// The bump distance to slow for: CAN's, or the held one while CAN has
    /// none. `enabled`: no external navigation, VehicleNaviCanControl on and
    /// AutoNaviSpeedCtrlMode >= 2; `end`: AutoNaviSpeedBumpEndDistance (m);
    /// `delta`: metres driven since the last tick; `now`: monotonic s.
    pub fn update(
        &mut self,
        car: Option<&CarState>,
        enabled: bool,
        end: f64,
        delta: f64,
        now: f64,
    ) -> f64 {
        let Some(car) = car.filter(|_| enabled) else {
            self.clear();
            return 0.;
        };
        let raw = car.speed_bump_distance;
        let cruise_increased = self.last_v_cruise > 0. && car.v_cruise > self.last_v_cruise + 0.5;
        self.last_v_cruise = car.v_cruise;
        let pedal = car.gas_pressed || car.brake_pressed;
        if raw > end {
            if raw <= HOLD_MAX_DIST && !pedal && car.v_ego > 2. {
                (self.dist, self.time, self.last_mono) = (raw, HOLD_S, now);
            } else {
                self.clear();
            }
            return raw;
        }
        if raw > 0. {
            self.clear();
            return raw;
        }
        if self.time > 0.
            && self.dist > end
            && !pedal
            && !cruise_increased
            && car.v_ego > 2.
            && car.steering_angle_deg.abs() < MAX_STEER_DEG
        {
            let dt = if self.last_mono > 0. {
                (now - self.last_mono).clamp(0., 0.2)
            } else {
                0.05
            };
            self.last_mono = now;
            self.time -= dt;
            self.dist -= delta.max(0.);
            if self.time > 0. && self.dist > end {
                return self.dist;
            }
        }
        self.clear();
        0.
    }
}

#[cfg(test)]
mod tests {
    use super::{BumpHold, CarState};

    fn car(raw: f64, v_ego: f64, v_cruise: f64, steer: f64) -> CarState {
        CarState {
            speed_bump_distance: raw,
            v_ego,
            v_cruise,
            steering_angle_deg: steer,
            ..CarState::default()
        }
    }

    /// carrot_serv test_vehicle_bump_dropout_hold_bridges_brief_can_gap_and_clears_on_override
    #[test]
    fn a_brief_can_gap_is_bridged_and_gas_or_a_turn_clears_it() {
        let mut hold = BumpHold::default();
        let mut c = car(58.1, 12.5, 60., 2.);
        let mut step =
            |c: &CarState, delta: f64, now: f64| hold.update(Some(c), true, 2., delta, now);
        assert!((step(&c, 0.5, 100.) - 58.1).abs() < 1e-9);
        c.speed_bump_distance = 0.;
        assert!((step(&c, 2.5, 100.2) - 55.6).abs() < 1e-9);
        assert!((step(&c, 2.5, 100.4) - 53.1).abs() < 1e-9);
        c.speed_bump_distance = 39.;
        assert_eq!(step(&c, 2.5, 100.6), 39., "CAN back: its own distance");
        c.speed_bump_distance = 0.;
        c.gas_pressed = true;
        assert_eq!(step(&c, 2.5, 100.8), 0.);
        c.gas_pressed = false;
        c.speed_bump_distance = 30.;
        assert_eq!(step(&c, 0.5, 101.), 30.);
        c.speed_bump_distance = 0.;
        c.steering_angle_deg = 55.;
        assert_eq!(step(&c, 0.5, 101.2), 0.);
    }

    /// carrot_serv test_vehicle_bump_dropout_hold_clears_on_normal_crossing_and_cruise_cancel
    #[test]
    fn a_crossed_bump_or_a_raised_set_speed_is_not_held() {
        let mut hold = BumpHold::default();
        let mut c = car(3., 8., 50., 0.);
        let mut step =
            |c: &CarState, delta: f64, now: f64| hold.update(Some(c), true, 2., delta, now);
        assert_eq!(step(&c, 0.5, 200.), 3.);
        c.speed_bump_distance = 0.;
        assert_eq!(
            step(&c, 1.5, 200.2),
            0.,
            "past the end distance: no ghost bump"
        );
        c.speed_bump_distance = 40.;
        assert_eq!(step(&c, 0.5, 201.), 40.);
        c.speed_bump_distance = 0.;
        c.v_cruise = 51.;
        assert_eq!(step(&c, 0.5, 201.2), 0.);
    }

    /// VEHICLE_BUMP_DROPOUT_HOLD_SEC / _MAX_DIST: at most 1.8 s, only a bump
    /// within 80 m, and the brake ends the hold like the gas.
    #[test]
    fn the_hold_lasts_1_8_s_covers_80_m_and_ends_on_the_brake() {
        let mut hold = BumpHold::default();
        let mut c = car(70., 10., 60., 0.);
        assert_eq!(hold.update(Some(&c), true, 2., 0.5, 100.), 70.);
        c.speed_bump_distance = 0.;
        let mut now = 100.;
        for _ in 0..17 {
            now += 0.1;
            assert!(hold.update(Some(&c), true, 2., 0.5, now) > 0., "{now}");
        }
        assert_eq!(hold.update(Some(&c), true, 2., 0.5, now + 0.2), 0., "1.8 s");
        for (raw, held) in [(81., false), (80., true)] {
            let mut hold = BumpHold::default();
            let mut c = car(raw, 10., 60., 0.);
            assert_eq!(hold.update(Some(&c), true, 2., 0.5, 1.), raw);
            c.speed_bump_distance = 0.;
            assert_eq!(
                hold.update(Some(&c), true, 2., 0.5, 1.1) > 0.,
                held,
                "{raw}"
            );
        }
        let mut hold = BumpHold::default();
        let mut c = car(50., 10., 60., 0.);
        hold.update(Some(&c), true, 2., 0.5, 1.);
        c.speed_bump_distance = 0.;
        c.brake_pressed = true;
        assert_eq!(hold.update(Some(&c), true, 2., 0.5, 1.1), 0.);
        // a bump seen while braking is not held either
        c.speed_bump_distance = 40.;
        assert_eq!(hold.update(Some(&c), true, 2., 0.5, 1.2), 40.);
        c.speed_bump_distance = 0.;
        c.brake_pressed = false;
        assert_eq!(hold.update(Some(&c), true, 2., 0.5, 1.3), 0.);
    }

    #[test]
    fn off_or_without_a_car_nothing_is_held() {
        let mut hold = BumpHold::default();
        let c = car(50., 10., 60., 0.);
        assert_eq!(hold.update(Some(&c), false, 2., 0.5, 1.), 0.);
        assert_eq!(hold.update(Some(&c), true, 2., 0.5, 2.), 50.);
        assert_eq!(hold.update(None, true, 2., 0.5, 2.1), 0.);
        let gap = car(0., 10., 60., 0.);
        assert_eq!(hold.update(Some(&gap), true, 2., 0.5, 2.2), 0.);
    }
}
