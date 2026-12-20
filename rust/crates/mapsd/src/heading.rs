//! A map heading that turns with the car.
//!
//! The navigation heading (`carrotMan.xPosAngle`, a phone GPS bearing) trails
//! the car through turns. On 2026-12-15 (route 00000d21, 14 junction turns at
//! 10 km/h or more) it reached half of each turn a median 1.3 s (0.1-6.4 s)
//! after the IMU and was off by up to 20-90 degrees meanwhile. Below about
//! 10 km/h it is not usable at all. A heading-up map that follows it turns
//! late, and its roads stop matching the camera in the middle of the turn.
//!
//! Here the heading is the integrated IMU yaw rate (`livePose`), anchored to
//! the navigation heading only while the car has been driving straight, so
//! that the bearing's lag does not matter. It falls back to the navigation
//! heading until the first anchor and whenever the yaw rate goes stale.

/// Below this yaw rate (deg/s) the car counts as driving straight.
pub const STRAIGHT_RATE: f64 = 2.0;
/// Seconds of straight driving before the navigation heading is trusted
/// (the bearing trails the end of a turn by about this much).
pub const STRAIGHT_FOR: f64 = 4.0;
/// The navigation heading is trusted only from this speed (m/s).
pub const ANCHOR_SPEED: f64 = 5.0;
/// Time constant (s) of the pull toward the navigation heading.
pub const ANCHOR_TAU: f64 = 2.0;
/// A yaw-rate gap longer than this (s) drops the anchor.
pub const MAX_GAP: f64 = 0.5;

/// Signed difference `a - b` in degrees, in -180..180.
pub fn angle_difference(a: f64, b: f64) -> f64 {
    (a - b + 180.).rem_euclid(360.) - 180.
}

#[derive(Clone, Debug, Default)]
pub struct FusedHeading {
    /// Integrated yaw since the last reset, degrees, unbounded.
    yaw: f64,
    /// Navigation heading minus `yaw`, once anchored.
    offset: Option<f64>,
    /// Time of the last yaw-rate sample.
    sampled: Option<f64>,
    /// Since when the yaw rate has stayed below STRAIGHT_RATE.
    straight_since: Option<f64>,
    /// Time of the last anchor update.
    anchored: Option<f64>,
}

impl FusedHeading {
    /// One yaw-rate sample, deg/s, positive turning right (compass heading
    /// increasing), at `time` seconds on the caller's clock.
    pub fn yaw_rate(&mut self, time: f64, rate: f64) {
        if !time.is_finite() || !rate.is_finite() {
            return;
        }
        match self.sampled {
            Some(last) if time <= last => return,
            Some(last) if time - last <= MAX_GAP => self.yaw += rate * (time - last),
            Some(_) => {
                // Lost yaw: whatever turned meanwhile is unknown.
                self.offset = None;
                self.anchored = None;
                self.straight_since = None;
            }
            None => {}
        }
        self.sampled = Some(time);
        if rate.abs() >= STRAIGHT_RATE {
            self.straight_since = None;
        } else if self.straight_since.is_none() {
            self.straight_since = Some(time);
        }
    }

    /// The navigation heading (compass degrees) and speed (m/s) at `time`.
    /// Only moves the anchor while the car is driving straight and fast.
    pub fn navigation(&mut self, time: f64, heading: f64, speed: f64) {
        if !self.live(time) {
            return;
        }
        let trusted = heading.is_finite()
            && speed.is_finite()
            && speed >= ANCHOR_SPEED
            && self
                .straight_since
                .is_some_and(|since| time - since >= STRAIGHT_FOR);
        if !trusted {
            // The next trusted stretch starts from where the yaw got to,
            // without one large step for the time in between.
            self.anchored = None;
            return;
        }
        let target = heading - self.yaw;
        match (self.offset, self.anchored) {
            (Some(offset), Some(last)) if time > last => {
                let gain = ((time - last) / ANCHOR_TAU).min(1.);
                self.offset = Some(offset + gain * angle_difference(target, offset));
            }
            (Some(_), _) => {}
            (None, _) => self.offset = Some(target),
        }
        self.anchored = Some(time);
    }

    /// The fused compass heading in 0..360, or None while not anchored or
    /// when the yaw rate is stale at `time`.
    pub fn heading(&self, time: f64) -> Option<f64> {
        if !self.live(time) {
            return None;
        }
        self.offset
            .map(|offset| (self.yaw + offset).rem_euclid(360.))
    }

    /// The fused heading when there is one, else `fallback`.
    pub fn or(&self, time: f64, fallback: f64) -> f64 {
        self.heading(time).unwrap_or(fallback)
    }

    fn live(&self, time: f64) -> bool {
        self.sampled
            .is_some_and(|last| (time - last).abs() <= MAX_GAP)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Drives `seconds` at 20 Hz with a constant yaw rate while the
    /// navigation heading reports `nav(t)`.
    fn drive(
        fused: &mut FusedHeading,
        start: f64,
        seconds: f64,
        rate: f64,
        speed: f64,
        nav: impl Fn(f64) -> f64,
    ) -> f64 {
        let steps = (seconds * 20.).round() as usize;
        let mut t = start;
        for _ in 0..steps {
            t += 0.05;
            fused.yaw_rate(t, rate);
            fused.navigation(t, nav(t), speed);
        }
        t
    }

    #[test]
    fn falls_back_until_anchored_after_straight_driving() {
        let mut fused = FusedHeading::default();
        let t = drive(&mut fused, 0., 3., 0., 10., |_| 90.);
        assert_eq!(fused.heading(t), None, "not straight long enough yet");
        assert_eq!(fused.or(t, 12.), 12.);
        let t = drive(&mut fused, t, 1.5, 0., 10., |_| 90.);
        let heading = fused.heading(t).expect("anchored");
        assert!((heading - 90.).abs() < 1e-6, "{heading}");
    }

    #[test]
    fn follows_the_imu_through_a_turn_while_the_bearing_lags() {
        let mut fused = FusedHeading::default();
        let t = drive(&mut fused, 0., 6., 0., 8., |_| 0.);
        // A 90 degree right turn in 5 s; the navigation heading stays behind.
        let t = drive(&mut fused, t, 5., 18., 8., |_| 0.);
        let heading = fused.heading(t).expect("anchored");
        assert!((heading - 90.).abs() < 1e-6, "{heading}");
    }

    #[test]
    fn a_lagging_bearing_after_the_turn_does_not_pull_it_back() {
        let mut fused = FusedHeading::default();
        let t = drive(&mut fused, 0., 6., 0., 8., |_| 0.);
        let turn_end = drive(&mut fused, t, 5., 18., 8., |_| 0.);
        // The bearing catches up 2 s after the turn ends.
        let t = drive(&mut fused, turn_end, 6., 0., 8., |time| {
            if time - turn_end < 2. {
                0.
            } else {
                90.
            }
        });
        let heading = fused.heading(t).expect("anchored");
        assert!((heading - 90.).abs() < 1e-6, "{heading}");
    }

    #[test]
    fn a_drifting_imu_is_pulled_back_on_straights() {
        let mut fused = FusedHeading::default();
        let t = drive(&mut fused, 0., 5., 0., 10., |_| 180.);
        // 1 deg/s of gyro bias with the car really going straight at 180.
        let t = drive(&mut fused, t, 20., 1., 10., |_| 180.);
        let heading = fused.heading(t).expect("anchored");
        assert!(angle_difference(heading, 180.).abs() < 3., "{heading}");
    }

    #[test]
    fn slow_driving_keeps_the_imu_heading() {
        let mut fused = FusedHeading::default();
        let t = drive(&mut fused, 0., 5., 0., 10., |_| 270.);
        // Creeping at 1 m/s: the bearing is noise and must be ignored.
        let t = drive(&mut fused, t, 5., 0., 1., |time| (time * 97.) % 360.);
        let heading = fused.heading(t).expect("anchored");
        assert!((heading - 270.).abs() < 1e-6, "{heading}");
    }

    #[test]
    fn a_yaw_gap_or_stale_yaw_drops_back_to_the_bearing() {
        let mut fused = FusedHeading::default();
        let t = drive(&mut fused, 0., 5., 0., 10., |_| 45.);
        assert!(fused.heading(t).is_some());
        assert_eq!(fused.heading(t + 1.), None, "stale");
        fused.yaw_rate(t + 1., 0.);
        assert_eq!(fused.heading(t + 1.), None, "gap dropped the anchor");
    }

    #[test]
    fn wraps_through_north() {
        let mut fused = FusedHeading::default();
        let t = drive(&mut fused, 0., 5., 0., 10., |_| 350.);
        let t = drive(&mut fused, t, 1., 20., 10., |_| 350.);
        let heading = fused.heading(t).expect("anchored");
        assert!((heading - 10.).abs() < 1e-6, "{heading}");
        assert!((angle_difference(10., 350.) - 20.).abs() < 1e-9);
    }
}
