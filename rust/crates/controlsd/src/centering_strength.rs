//! Learning how strong laneless centring may be on this car
//! (`LanelessCenteringAuto`, `LanelessCenteringLearned`).
//!
//! What centring costs is a small shake: the lane lines and the model's path
//! move a little from frame to frame, and the correction passes part of that
//! on to the wheel, in proportion to its strength. How much differs between
//! cars and models by more than two to one, and repeats from drive to drive:
//! 0.6-2 Hz of the correction at 100 %, times how much of a command at that
//! rate the car turns into movement, was 2.9 ×10⁻³ m/s² on an IONIQ 5 (14
//! drives, 1.9-3.7), 3.6 on an EV6 (21) and a Tucson (2), 5.4 on a Niro HEV (6)
//! and 6.6 on an IONIQ PHEV (8, 5.2-9.6). One setting cannot fit them all.
//!
//! So the strength is set from that measurement: as strong as keeps the added
//! shake at `SHAKE_MAX`, between 50 and 100 %, and never above the driver's
//! own `LanelessCentering`. It is measured only where centring acts in full on
//! a nearly straight road with both lines clear, and moves a tenth of the way
//! for each such minute, so one rough road changes little.
//!
//! The side the car leans to is not learnt: it changes from drive to drive
//! (10-17 cm on the EV6), and a correction learnt from it did worse than none
//! in the closed-loop simulation.

use std::f64::consts::TAU;

const DT: f64 = 0.01;
pub const DEFAULT: i32 = 80;
pub const MIN: i32 = 50;
pub const MAX: i32 = 100;
/// m/s² (RMS, 0.6-2 Hz) of shake centring may add.
const SHAKE_MAX: f64 = 3.5e-3;
const BAND: (f64, f64) = (0.6, 2.);
/// The filters settle and a passing disturbance ends before measuring.
const SETTLE_S: f64 = 2.;
const WINDOW_S: f64 = 60.;
const STEP: f64 = 0.1;
/// The car's movement per command at these rates; 0.9-1.2 on the cars logged.
const RESPONSE: (f64, f64) = (0.7, 1.5);

/// The part of a signal between the frequencies of `BAND`.
#[derive(Clone, Copy, Default)]
struct Band {
    low: [f64; 3],
}

impl Band {
    fn update(&mut self, value: f64, starting: bool) -> f64 {
        if starting {
            self.low = [value; 3];
        }
        let follow = |state: &mut f64, value: f64, hertz: f64| {
            *state += (value - *state) * DT * TAU * hertz;
            *state
        };
        let [first, second, slow] = &mut self.low;
        let smooth = follow(first, value, BAND.1);
        let smooth = follow(second, smooth, BAND.1);
        smooth - follow(slow, smooth, BAND.0)
    }
}

/// One control step while centring is in use.
pub struct Observation {
    /// `Centering::clear`.
    pub clear: bool,
    /// The strength applied (1 = 100 %) and the m/s² it added.
    pub strength: f64,
    pub accel: f64,
    /// Lateral acceleration commanded and driven (curvature × v²).
    pub commanded: f64,
    pub driven: f64,
}

/// Squares summed over the steps measured.
#[derive(Default)]
struct Window {
    steps: f64,
    correction: f64,
    commanded: f64,
    driven: f64,
}

#[derive(Default)]
pub struct Strength {
    /// Percent; None until the stored value is read.
    learnt: Option<f64>,
    /// The stored value last read and the one last handed out to be stored.
    read: i32,
    saved: Option<i32>,
    bands: [Band; 3],
    /// Seconds the road has been clear without a break.
    clear_s: f64,
    window: Window,
}

impl Strength {
    /// The strength to use (1 = 100 %) for the driver's setting in percent.
    /// `stored` is `LanelessCenteringLearned`; a value put there by hand or
    /// restored from a backup replaces the learnt one.
    pub fn apply(&mut self, setting: i32, stored: i32) -> f64 {
        if self.learnt.is_none() || (stored != self.read && Some(stored) != self.saved) {
            let start = if stored > 0 { stored } else { DEFAULT };
            self.learnt = Some(f64::from(start.clamp(MIN, MAX)));
            self.saved = None;
            self.window = Window::default();
        }
        self.read = stored;
        let learnt = self.learnt.unwrap_or(f64::from(DEFAULT));
        f64::from(setting).min(learnt) * 0.01
    }

    /// Measures one step; after each clear minute moves the strength and
    /// returns it if the stored value should change.
    pub fn learn(&mut self, now: &Observation) -> Option<i32> {
        let usable = now.clear
            && now.strength > 0.
            && [now.accel, now.commanded, now.driven]
                .iter()
                .all(|v| v.is_finite());
        if !usable {
            self.pause();
            return None;
        }
        let starting = self.clear_s == 0.;
        self.clear_s += DT;
        let [correction, commanded, driven] = &mut self.bands;
        let correction = correction.update(now.accel, starting) / now.strength;
        let commanded = commanded.update(now.commanded, starting);
        let driven = driven.update(now.driven, starting);
        if self.clear_s < SETTLE_S {
            return None;
        }
        self.window.steps += 1.;
        self.window.correction += correction.powi(2);
        self.window.commanded += commanded.powi(2);
        self.window.driven += driven.powi(2);
        if self.window.steps * DT < WINDOW_S {
            return None;
        }
        let window = std::mem::take(&mut self.window);
        let response = if window.commanded > 0. {
            (window.driven / window.commanded)
                .sqrt()
                .clamp(RESPONSE.0, RESPONSE.1)
        } else {
            1.
        };
        let shake = (window.correction / window.steps).sqrt() * response;
        let fits = (100. * SHAKE_MAX / shake.max(1e-6)).clamp(f64::from(MIN), f64::from(MAX));
        let learnt = self.learnt.as_mut()?;
        *learnt += (fits - *learnt) * STEP;
        let rounded = learnt.round() as i32;
        (rounded != self.saved.unwrap_or(self.read)).then(|| {
            self.saved = Some(rounded);
            rounded
        })
    }

    /// The road is not clear, or centring is not in use: keep what was
    /// measured, start the filters again.
    pub fn pause(&mut self) {
        self.clear_s = 0.;
    }
}

#[cfg(test)]
mod tests {
    use super::{Observation, Strength, DEFAULT, MAX, MIN, SHAKE_MAX};

    /// A drive of `minutes` whose centring shakes by `shake` m/s² (RMS at 100 %,
    /// 1.1 Hz) on a car that turns a command into `response` times the movement.
    fn drive(
        s: &mut Strength,
        setting: i32,
        stored: &mut i32,
        shake: f64,
        response: f64,
        minutes: usize,
    ) -> f64 {
        let mut strength = 0.;
        for step in 0..minutes * 6000 {
            strength = s.apply(setting, *stored);
            let wave = (step as f64 * 0.01 * 1.1 * std::f64::consts::TAU).sin() * 2_f64.sqrt();
            // the band passes 1.1 Hz at about two thirds
            let accel = wave * shake * strength / 0.67;
            let saved = s.learn(&Observation {
                clear: true,
                strength,
                accel,
                commanded: accel + wave * 0.02,
                driven: (accel + wave * 0.02) * response,
            });
            if let Some(value) = saved {
                *stored = value;
            }
        }
        strength
    }

    #[test]
    fn a_car_that_shakes_more_gets_less() {
        let ends: Vec<f64> = [2.9e-3, 5.4e-3, 6.6e-3, 20e-3]
            .iter()
            .map(|shake| drive(&mut Strength::default(), 150, &mut 80, *shake, 1., 60))
            .collect();
        assert!(ends[0] > 0.98, "{ends:?}");
        assert!((0.55..0.75).contains(&ends[1]), "{ends:?}");
        assert!((0.5..0.6).contains(&ends[2]), "{ends:?}");
        assert!((ends[3] - f64::from(MIN) * 0.01).abs() < 0.01, "{ends:?}");
    }

    #[test]
    fn the_added_shake_ends_up_the_same_whatever_the_car_does_with_a_command() {
        for response in [0.8, 1., 1.3] {
            let shake = 5e-3;
            let end = drive(&mut Strength::default(), 100, &mut 80, shake, response, 60);
            let added = end * shake * response;
            assert!((added / SHAKE_MAX - 1.).abs() < 0.15, "{response}: {added}");
        }
    }

    #[test]
    fn never_exceeds_the_drivers_setting_or_the_limits() {
        let mut s = Strength::default();
        assert_eq!(s.apply(60, DEFAULT), 0.6);
        assert_eq!(s.apply(30, DEFAULT), 0.3);
        assert_eq!(s.apply(150, DEFAULT), 0.8);
        assert_eq!(s.apply(0, DEFAULT), 0.);
        for stored in [-5, 0, 10, 900] {
            let used = Strength::default().apply(200, stored);
            assert!((0.5..=1.).contains(&used), "{stored}: {used}");
        }
        let end = drive(&mut Strength::default(), 200, &mut 80, 1e-5, 1., 60);
        assert!(end <= f64::from(MAX) * 0.01 + 1e-9);
    }

    #[test]
    fn one_minute_moves_it_a_little_and_the_stored_value_follows() {
        let mut s = Strength::default();
        let mut stored = 80;
        let used = drive(&mut s, 150, &mut stored, 20e-3, 1., 1);
        assert_eq!(used, 0.8, "nothing changes before a full minute");
        let used = drive(&mut s, 150, &mut stored, 20e-3, 1., 1);
        assert!((0.75..0.8).contains(&used), "{used}");
        assert_eq!(stored, 77);
    }

    #[test]
    fn its_own_save_is_not_taken_for_a_change_by_hand() {
        let mut s = Strength::default();
        s.apply(150, 80);
        s.learnt = Some(76.6);
        s.saved = Some(77);
        // the write has not landed yet, then it has
        assert!((s.apply(150, 80) - 0.766).abs() < 1e-9);
        assert!((s.apply(150, 77) - 0.766).abs() < 1e-9);
        // the driver sets 95
        assert!((s.apply(150, 95) - 0.95).abs() < 1e-9);
    }

    #[test]
    fn breaks_and_bad_values_are_not_measured() {
        let mut s = Strength::default();
        let strength = s.apply(100, 80);
        let mut step = |clear, accel| {
            s.learn(&Observation {
                clear,
                strength,
                accel,
                commanded: accel,
                driven: accel,
            });
            s.window.steps
        };
        for _ in 0..1000 {
            assert_eq!(step(false, 0.1), 0.);
            assert_eq!(step(true, f64::NAN), 0.);
        }
        // a step up of the correction itself is over before measuring starts
        for _ in 0..195 {
            assert_eq!(step(true, 0.15), 0.);
        }
        for _ in 0..10 {
            step(true, 0.15);
        }
        assert!(s.window.steps > 0. && s.window.correction < 1e-9);
    }
}
