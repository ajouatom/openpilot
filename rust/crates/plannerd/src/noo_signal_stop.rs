//! NOO model stop line (NooSignalStop, non-Tesla cars): stop at the stop line on a red from
//! the NOO aux head (`nooAux`, drivingd `noo_aux.rs` has the light hold, the 0.9 red, the
//! three-sighting stop line and the route turn rules).
//!
//! Unlike the Tesla CAN constraint the model's line is a few metres noisy, so the newest
//! smoothed distance is used as is (no "never move away" ratchet, no jump fault), and the
//! driver's gas releases only the light at hand:
//! - gas while stopping for, or seeing, a red releases it; a red is taken again only after
//!   [`REARM_CLEAR_NS`] without one, a confirmed green, or driving past that stop line and at
//!   least [`REARM_DISTANCE_M`] (so an unprotected left on a straight green is one press);
//! - the brake is not a release (with the brake the car stops anyway);
//! - a red too close to stop at [`ENTRY_MAX_DECEL`] is not started (dilemma zone);
//! - a light lost while moving releases after [`LIGHT_LOST_NS`]; standing or rolling out at
//!   the line ([`AT_LINE_M`], [`AT_LINE_SPEED`]) the stop is held until a green or the gas.
//!
//! A stop the driver made with the brake is held by the planner (`E2eStopped`), not by this;
//! [`NooSignalStop::green_start`] tells when the light at hand ends it: a red seen while
//! standing here with the control on, then a green, and the driving model plans to go as well.
//! Only a guided left turn with its arrow starts by itself: going straight, the model reads a
//! red with a left arrow as green in a quarter of the cases, so that green is only announced.
use crate::tesla_traffic_stop::{Car, Decision, STOP_BUFFER};

pub const MAX_AGE_NS: u64 = 500_000_000;
pub const RED_CONFIRM_NS: u64 = 200_000_000;
pub const RED_CONFIRM_FRAMES: u32 = 4;
pub const GREEN_CONFIRM_NS: u64 = 500_000_000;
pub const GREEN_CONFIRM_FRAMES: u32 = 3;
/// The model's stop line reaches about 60 m (labels), drivingd keeps it to 80 m.
pub const ENTRY_DISTANCE_M: f64 = 80.;
pub const ENTRY_MAX_DECEL: f64 = 3.;
pub const LIGHT_LOST_NS: u64 = 2_000_000_000;
pub const AUX_LOST_NS: u64 = 1_000_000_000;
pub const REARM_CLEAR_NS: u64 = 3_000_000_000;
pub const REARM_DISTANCE_M: f64 = 30.;
/// First at the line: this close and this slow, a missing light is no reason to go. The red
/// dropped out for 2.9-16 s in 3 of 16 recorded stops. A car standing in between puts the line
/// more than 8 m ahead, so a stop behind another car still follows that car.
pub const AT_LINE_M: f64 = 6.;
pub const AT_LINE_SPEED: f64 = 2.;
/// Past the line by this much: the stop is over.
pub const PASSED_M: f64 = -3.;
/// Below this the car stands.
pub const STANDING_SPEED: f64 = 0.3;
/// The driving model's plan ends (10 s ahead) at this speed or more: it wants to go. Standing
/// first at a red it ends at 0-2 m/s, after the green at 8-15 m/s (12-14 drives d1d, d1e); the
/// light alone or the plan alone is not enough to move off.
pub const MODEL_GO_SPEED: f64 = 5.;

const RED: u8 = 1;
const GREEN: u8 = 2;
const YELLOW: u8 = 3;

/// A route-adjusted green for a left turn also needs a current arrow.
/// The auxiliary filter can retain both the colour and the arrow for 0.5 s.
pub(crate) fn held_light(light: u8, raw: u8, turn: i8, arrow: f32) -> bool {
    !matches!(raw, RED | GREEN | YELLOW)
        || (turn == -1 && light == GREEN && !(0.5..=1.).contains(&arrow))
}

/// Whether the model's planned speeds end at a driving speed.
pub(crate) fn model_go(speeds: &[f64]) -> bool {
    speeds.last().is_some_and(|v| *v >= MODEL_GO_SPEED)
}

fn idle(reason: &str) -> Decision {
    Decision {
        reason: reason.into(),
        ..Decision::default()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GreenStart {
    /// The car starts by itself.
    Go,
    /// Only the green light alert.
    Announce,
}

#[derive(Debug, Default)]
pub struct NooSignalStop {
    active: bool,
    distance: f64,
    last_now: u64,
    last_sample: u64,
    red_since: u64,
    red_count: u32,
    last_red: u64,
    green_since: u64,
    green_count: u32,
    last_light: u64,
    last_observed: u64,
    /// The latest stop line, dead-reckoned to `now` (NaN when none).
    line: f64,
    /// Released by the gas: metres still to drive before a red is taken again.
    released: Option<f64>,
    /// A red was confirmed while standing here with the control on.
    stood_at_red: bool,
}

impl NooSignalStop {
    fn green_confirmed(&self) -> bool {
        self.green_count >= GREEN_CONFIRM_FRAMES
            && self.last_observed.saturating_sub(self.green_since) >= GREEN_CONFIRM_NS
    }

    fn red_confirmed(&self, now: u64) -> bool {
        now.saturating_sub(self.last_red) <= MAX_AGE_NS
            && self.red_count >= RED_CONFIRM_FRAMES
            && self.last_red.saturating_sub(self.red_since) >= RED_CONFIRM_NS
    }

    /// What the green at a stop the driver made at this red allows. A guided left turn's green
    /// already needs the arrow (`noo_aux.rs`). Straight on, a red with a left arrow can look
    /// the same as a green (12-15: 5 of 21 stops), so it is announced and the driver starts.
    /// A right turn, or a blinker the route does not explain, is the driver's. One
    /// announcement for each red.
    pub fn green_start(&mut self, cs: &Car) -> Option<GreenStart> {
        if !self.stood_at_red
            || !self.green_confirmed()
            || !cs.model_go
            || cs.gas_pressed
            || cs.brake_pressed
        {
            return None;
        }
        match cs.turn {
            -1 if !cs.blinkers[1] => Some(GreenStart::Go),
            0 if cs.blinkers == [false; 2] => {
                self.stood_at_red = false;
                Some(GreenStart::Announce)
            }
            _ => None,
        }
    }

    fn release(&mut self, extra_m: f64) {
        let past = if self.active {
            self.distance
        } else {
            self.line
        };
        let past = if past.is_finite() { past.max(0.) } else { 0. };
        self.released = Some(REARM_DISTANCE_M.max(past + 5.) + extra_m);
        self.active = false;
    }

    pub fn update(&mut self, cs: &Car, now: u64, engaged: bool, control_active: bool) -> Decision {
        let dt = if self.last_now != 0 && now > self.last_now {
            ((now - self.last_now) as f64 / 1e9).min(0.2)
        } else {
            0.
        };
        self.last_now = now;
        let speed_valid = cs.v_ego.is_finite() && cs.v_ego >= 0.;
        let speed = if speed_valid { cs.v_ego } else { 0. };
        let step = speed * dt;
        if self.active {
            self.distance -= step;
        }
        self.line -= step;
        if let Some(left) = self.released.as_mut() {
            *left -= step;
        }

        // The light and the stop line, once per new sample.
        let sample = cs.sample;
        let recent = sample > 0 && sample <= now && now - sample <= MAX_AGE_NS;
        let vehicle_ready = cs.vehicle_ready();
        let fresh = cs.valid && speed_valid && recent && vehicle_ready;
        // Count observations, not elapsed time across a camera outage. A repeated
        // read of the same fresh sample neither advances nor breaks a streak.
        let gap = sample.checked_sub(self.last_sample);
        if !fresh
            || gap.is_none_or(|elapsed| elapsed > MAX_AGE_NS)
            || sample.saturating_sub(self.last_observed) > MAX_AGE_NS
        {
            self.red_count = 0;
            self.green_count = 0;
        }
        if fresh && sample > self.last_sample {
            self.last_sample = sample;
            let age = (now - sample) as f64 / 1e9;
            self.line = if cs.stop_line_distance.is_finite() {
                cs.stop_line_distance - speed * age
            } else {
                f64::NAN
            };
            match cs.light {
                RED if !cs.light_held => {
                    if self.red_count == 0 {
                        self.red_since = sample;
                    }
                    self.red_count = self.red_count.saturating_add(1);
                    self.last_red = sample;
                    self.green_count = 0;
                }
                GREEN if !cs.light_held => {
                    if self.green_count == 0 {
                        self.green_since = sample;
                    }
                    self.green_count = self.green_count.saturating_add(1);
                    self.red_count = 0;
                }
                // Bridge a short dropout without counting another observation.
                RED => self.green_count = 0,
                GREEN => self.red_count = 0,
                _ => {
                    self.red_count = 0;
                    self.green_count = 0;
                }
            }
            if matches!(cs.light, RED | GREEN | YELLOW) {
                self.last_light = sample;
                if !cs.light_held {
                    self.last_observed = sample;
                }
            }
            if self.active && self.line.is_finite() {
                self.distance = self.line;
            }
        }

        // The gas first: with it pressed the longitudinal control is off (12-09
        // drive, 00000d14 segment 32: the release was dropped there and the same
        // red was taken again once the foot came off).
        let red_now = self.red_count > 0 && now.saturating_sub(self.last_red) <= MAX_AGE_NS;
        if cs.gas_pressed && (self.active || red_now) {
            self.release(0.);
        }
        if !engaged {
            self.released = None;
        }
        if !engaged || !control_active || !vehicle_ready {
            // Reacquire the light after control returns. A gas release survives.
            self.red_count = 0;
            self.green_count = 0;
            self.active = false;
            self.stood_at_red = false;
            return idle(if self.released.is_some() {
                "driver_released"
            } else {
                "inactive"
            });
        }
        if !(speed_valid && speed < STANDING_SPEED) {
            self.stood_at_red = false;
        } else if self.red_confirmed(now) {
            self.stood_at_red = true;
        }
        if let Some(left) = self.released {
            let clear = now.saturating_sub(self.last_red) >= REARM_CLEAR_NS;
            if clear || self.green_confirmed() || left <= 0. {
                self.released = None;
            } else {
                return idle("driver_released");
            }
        }

        if self.active {
            let at_line = speed_valid && speed < AT_LINE_SPEED && self.distance <= AT_LINE_M;
            let warn = |reason: &str| Decision {
                warn: true,
                reason: reason.into(),
                ..Decision::default()
            };
            if self.green_confirmed() {
                self.active = false;
                return idle("green_released");
            }
            if self.distance < PASSED_M {
                self.release(0.);
                return warn("passed_stop_line");
            }
            if !at_line && now.saturating_sub(self.last_sample) > AUX_LOST_NS {
                self.active = false;
                return warn("aux_lost");
            }
            if !at_line && now.saturating_sub(self.last_light) > LIGHT_LOST_NS {
                self.active = false;
                return warn("signal_lost");
            }
        } else {
            if !self.red_confirmed(now) {
                return idle(if red_now { "confirming" } else { "idle" });
            }
            if !(self.line.is_finite() && 0. < self.line && self.line < ENTRY_DISTANCE_M) {
                return idle("no_stop_line");
            }
            let available = self.line - STOP_BUFFER - speed * 0.3;
            let required = speed * speed / (2. * available.max(0.1));
            if required > ENTRY_MAX_DECEL {
                return Decision {
                    warn: true,
                    reason: "too_late".into(),
                    required_decel: required,
                    ..Decision::default()
                };
            }
            self.active = true;
            self.distance = self.line;
        }

        let available = self.distance - STOP_BUFFER - speed * 0.3;
        let required = speed * speed / (2. * available.max(0.1));
        let hold = speed < STANDING_SPEED && self.distance <= STOP_BUFFER + 1.;
        let late = required > 3.48 && !hold;
        Decision {
            active: true,
            distance: self.distance.max(0.),
            hold,
            warn: late,
            fault: false,
            reason: if late {
                "insufficient_distance"
            } else if hold {
                "holding"
            } else {
                "stopping"
            }
            .into(),
            required_decel: required,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRAME: u64 = 50_000_000;

    struct Drive {
        stop: NooSignalStop,
        now: u64,
        speed: f64,
        line: f64,
    }

    impl Drive {
        fn new(speed: f64, line: f64) -> Self {
            Self {
                stop: NooSignalStop::default(),
                now: 1_000_000_000,
                speed,
                line,
            }
        }

        fn car(&self, light: u8, gas: bool) -> Car {
            Car {
                v_ego: self.speed,
                gas_pressed: gas,
                drive: true,
                can_valid: true,
                valid: true,
                sample: self.now,
                stop_line_distance: self.line,
                light,
                ..Car::default()
            }
        }

        /// `n` frames; the car keeps its speed, the line comes closer.
        fn run(&mut self, n: usize, light: u8, gas: bool) -> Decision {
            let mut d = Decision::default();
            for _ in 0..n {
                self.now += FRAME;
                self.line -= self.speed * 0.05;
                d = self
                    .stop
                    .update(&self.car(light, gas), self.now, true, true);
            }
            d
        }
    }

    #[test]
    fn a_red_with_a_line_stops_and_a_green_releases() {
        let mut drive = Drive::new(10., 50.);
        assert_eq!(drive.run(2, RED, false).reason, "confirming");
        let d = drive.run(4, RED, false);
        assert!(d.active, "{d:?}");
        assert!((d.distance - drive.line).abs() < 1e-6);
        // The line is noisy: the newest distance is used, farther or not, and no fault.
        drive.line += 4.;
        let d = drive.run(1, RED, false);
        assert!(
            d.active && !d.fault && (d.distance - drive.line).abs() < 1e-6,
            "{d:?}"
        );
        let d = drive.run(12, GREEN, false);
        assert_eq!((d.active, d.reason.as_str()), (false, "idle"));
    }

    #[test]
    fn held_colour_and_arrow_are_distinct_from_new_detections() {
        assert!(held_light(RED, 0, 0, 0.));
        assert!(held_light(GREEN, RED, -1, 0.4));
        assert!(held_light(GREEN, GREEN, -1, f32::NAN));
        assert!(!held_light(GREEN, RED, -1, 0.5));
        assert!(!held_light(RED, GREEN, -1, 0.));
        assert!(!held_light(GREEN, GREEN, 0, 0.));
    }

    #[test]
    fn held_frames_cannot_supply_the_missing_count_or_green_duration() {
        let mut drive = Drive::new(0., 2.5);
        drive.run(1, RED, false);
        for _ in 0..5 {
            drive.now += FRAME;
            let mut car = drive.car(RED, false);
            car.light_held = true;
            assert!(!drive.stop.update(&car, drive.now, true, true).active);
        }
        assert!(!drive.run(2, RED, false).active);
        assert!(drive.run(1, RED, false).hold);
        assert!(drive.run(3, GREEN, false).hold);
        for _ in 0..8 {
            drive.now += FRAME;
            let mut car = drive.car(GREEN, false);
            car.light_held = true;
            assert!(drive.stop.update(&car, drive.now, true, true).hold);
        }
        assert_eq!(drive.run(1, GREEN, false).reason, "green_released");
    }

    #[test]
    fn a_gap_cannot_finish_a_red_or_release_a_held_stop_on_one_green() {
        let mut drive = Drive::new(0., 2.5);
        drive.run(3, RED, false);
        drive.now += MAX_AGE_NS;
        assert_eq!(drive.run(1, RED, false).reason, "confirming");
        assert!(drive.run(4, RED, false).hold);
        assert!(drive.run(2, GREEN, false).hold);
        drive.now += MAX_AGE_NS;
        assert!(drive.run(1, GREEN, false).hold);
        assert!(drive.run(9, GREEN, false).hold);
        assert_eq!(drive.run(1, GREEN, false).reason, "green_released");
    }

    #[test]
    fn stale_or_invalid_samples_cannot_confirm_a_stop() {
        let mut drive = Drive::new(10., 60.);
        drive.run(3, RED, false);
        let mut car = drive.car(RED, false);
        for _ in 0..6 {
            drive.now += FRAME;
            assert!(!drive.stop.update(&car, drive.now, true, true).active);
        }
        car.valid = false;
        assert!(!drive.stop.update(&car, drive.now, true, true).active);
        assert_eq!(drive.run(1, RED, false).reason, "confirming");
        drive.run(2, RED, false);
        let car = drive.car(RED, false);
        assert!(!drive.stop.update(&car, drive.now, false, false).active);
        assert_eq!(drive.run(2, RED, false).reason, "confirming");
    }

    #[test]
    fn invalid_vehicle_state_or_inactive_control_breaks_a_red_streak() {
        for (can_valid, control_active) in [(false, true), (true, false)] {
            let mut drive = Drive::new(0., 2.5);
            assert!(!drive.run(4, RED, false).active);
            drive.now += FRAME;
            let mut car = drive.car(RED, false);
            car.can_valid = can_valid;
            let off = drive.stop.update(&car, drive.now, true, control_active);
            assert!(!off.active);
            assert_eq!(drive.run(1, RED, false).reason, "confirming");
            assert!(drive.run(4, RED, false).hold);
        }
    }

    #[test]
    fn a_bad_speed_does_not_turn_a_new_red_into_a_stationary_hold() {
        for speed in [f64::NAN, f64::INFINITY, -1.] {
            let mut drive = Drive::new(0., 2.5);
            drive.run(4, RED, false);
            drive.now += FRAME;
            let mut car = drive.car(RED, false);
            car.v_ego = speed;
            let d = drive.stop.update(&car, drive.now, true, true);
            assert!(!d.active && !d.hold);
        }
    }

    #[test]
    fn no_line_or_too_close_is_no_stop() {
        let mut drive = Drive::new(10., f64::NAN);
        assert_eq!(drive.run(10, RED, false).reason, "no_stop_line");
        // 14 m at 10 m/s needs about 5 m/s²: not started.
        let mut drive = Drive::new(10., 14.);
        let d = drive.run(6, RED, false);
        assert_eq!(
            (d.active, d.warn, d.reason.as_str()),
            (false, true, "too_late")
        );
    }

    #[test]
    fn the_gas_releases_this_red_only() {
        let mut drive = Drive::new(10., 60.);
        assert!(drive.run(6, RED, false).active);
        assert_eq!(drive.run(1, RED, true).reason, "driver_released");
        // Foot off with the same red ahead: still released.
        assert_eq!(drive.run(20, RED, false).reason, "driver_released");
        // Past that line + 5 m (the red still in view): a red is taken again, here at the
        // next intersection's line.
        drive.run(105, RED, false);
        drive.line = 70.;
        let d = drive.run(1, RED, false);
        assert!(d.active, "{d:?}");
    }

    #[test]
    fn after_the_gas_three_seconds_without_red_or_a_green_rearm() {
        let mut drive = Drive::new(0., 10.);
        assert!(drive.run(6, RED, false).active);
        drive.run(1, RED, true);
        assert_eq!(drive.run(40, 0, false).reason, "driver_released");
        assert!(drive.run(25, 0, false).reason != "driver_released");
        // Green confirmed also rearms.
        assert!(drive.run(6, RED, false).active);
        drive.run(1, RED, true);
        drive.run(12, GREEN, false);
        assert!(drive.run(6, RED, false).active);
    }

    #[test]
    fn the_brake_is_not_a_release() {
        let mut drive = Drive::new(10., 60.);
        assert!(drive.run(6, RED, false).active);
        drive.now += FRAME;
        let mut car = drive.car(RED, false);
        car.brake_pressed = true;
        assert!(drive.stop.update(&car, drive.now, true, true).active);
    }

    #[test]
    fn a_lost_light_releases_while_moving_but_holds_at_the_line() {
        let mut drive = Drive::new(10., 60.);
        assert!(drive.run(6, RED, false).active);
        let d = drive.run(41, 0, false);
        assert_eq!(
            (d.active, d.warn, d.reason.as_str()),
            (false, true, "signal_lost")
        );
        // Stopped at the line: kept.
        let mut drive = Drive::new(0., 2.5);
        assert!(drive.run(6, RED, false).hold);
        let d = drive.run(200, 0, false);
        assert!(d.active && d.hold, "{d:?}");
        // Stopped a little short of it, then rolling up to it: kept too, until a green.
        let mut drive = Drive::new(0., 5.5);
        assert!(drive.run(6, RED, false).active);
        assert!(drive.run(200, 0, false).active);
        drive.speed = 0.5;
        assert!(drive.run(100, 0, false).active);
        drive.speed = 0.;
        assert!(!drive.run(12, GREEN, false).active);
        // Behind another car the line is farther: released, that car decides.
        let mut drive = Drive::new(0., 12.);
        assert!(drive.run(6, RED, false).active);
        assert_eq!(drive.run(41, 0, false).reason, "signal_lost");
    }

    #[test]
    fn a_driver_stop_at_a_red_starts_on_the_arrow_and_announces_a_straight_green() {
        // Standing at the line with the control on: red, then green, and the model plans to go.
        use GreenStart::{Announce, Go};
        let go = |drive: &mut Drive, light: u8, edit: fn(&mut Car)| {
            let mut car = drive.car(light, false);
            car.model_go = true;
            edit(&mut car);
            drive.stop.green_start(&car)
        };
        let mut drive = Drive::new(0., 5.);
        drive.run(6, RED, false);
        assert_eq!(go(&mut drive, RED, |_| {}), None);
        drive.run(5, GREEN, false);
        assert_eq!(
            go(&mut drive, GREEN, |_| {}),
            None,
            "before the green is confirmed"
        );
        drive.run(7, GREEN, false);
        assert_eq!(go(&mut drive, GREEN, |c| c.model_go = false), None);
        assert_eq!(go(&mut drive, GREEN, |c| c.brake_pressed = true), None);
        assert_eq!(go(&mut drive, GREEN, |c| c.blinkers = [true, false]), None);
        assert_eq!(go(&mut drive, GREEN, |c| c.turn = 1), None);
        let left = |c: &mut Car| {
            c.turn = -1;
            c.blinkers = [true, false];
        };
        assert_eq!(go(&mut drive, GREEN, left), Some(Go));
        assert_eq!(go(&mut drive, GREEN, |_| {}), Some(Announce));
        assert_eq!(go(&mut drive, GREEN, |_| {}), None, "once for each red");
        // Once it moves the red here is over.
        drive.run(6, RED, false);
        drive.speed = 1.;
        drive.run(1, GREEN, false);
        drive.speed = 0.;
        drive.run(12, GREEN, false);
        assert_eq!(go(&mut drive, GREEN, |_| {}), None);
    }

    #[test]
    fn a_green_without_a_red_here_or_with_the_control_off_starts_nothing() {
        let mut drive = Drive::new(0., 5.);
        drive.run(20, GREEN, false);
        let mut car = drive.car(GREEN, false);
        car.model_go = true;
        assert_eq!(drive.stop.green_start(&car), None);
        // The red was seen, but a soft hold or a disengagement came before the green.
        drive.run(6, RED, false);
        drive.now += FRAME;
        let off = drive.car(RED, false);
        drive.stop.update(&off, drive.now, true, false);
        drive.run(12, GREEN, false);
        assert_eq!(drive.stop.green_start(&car), None);
    }

    #[test]
    fn unknown_colour_does_not_keep_a_lost_signal_alive() {
        let mut drive = Drive::new(10., 60.);
        assert!(drive.run(6, RED, false).active);
        let d = drive.run(41, u8::MAX, false);
        assert!(d.warn && !d.active);
        assert_eq!(d.reason, "signal_lost");
    }

    #[test]
    fn the_gas_release_survives_the_longitudinal_control_going_off_with_the_gas() {
        let mut drive = Drive::new(10., 60.);
        assert!(drive.run(6, RED, false).active);
        // Gas: the planner's long control is off while it is pressed.
        drive.now += FRAME;
        drive.line -= 0.5;
        let car = drive.car(RED, true);
        assert_eq!(
            drive.stop.update(&car, drive.now, true, false).reason,
            "driver_released"
        );
        // Foot off, the same red ahead: still released.
        assert_eq!(drive.run(10, RED, false).reason, "driver_released");
    }

    #[test]
    fn disengaging_clears_the_release() {
        let mut drive = Drive::new(10., 60.);
        drive.run(6, RED, false);
        drive.run(1, RED, true);
        drive.now += FRAME;
        let car = drive.car(RED, false);
        assert_eq!(
            drive.stop.update(&car, drive.now, false, true).reason,
            "inactive"
        );
        assert!(drive.run(6, RED, false).active);
    }
}
