//! Keeping the through lane where a left-turn pocket opens (`PocketLaneHold`,
//! %, 0 = off, 100 = up to `ACCEL_MAX`).
//!
//! In the lane beside the centre line the yellow line bends away to the left
//! before a junction and the lane widens from about 2.8 m to over 4 m, until
//! the pocket's own line starts. N16 and LS2-nav steer to the middle of the
//! widened lane, half into the pocket, and the driver pulled the car back at
//! five such places on the Seoul round trip (00000cf5 63:39, 63:56, 64:13,
//! 64:38, 109:34).
//!
//! When the lane ahead is at least `GROW` wider than the lane driven so far
//! and the right line still runs parallel to the line beyond it, the right
//! line is the one to follow: this adds the pure-pursuit curvature that moves
//! the model's path point 1.5 s ahead to half the usual width from it. It only
//! ever steers right, away from the opening. On that drive (193 minutes) it
//! acted 8 times, including all five places 1.0-2.4 s before the driver, never
//! against the driver; on 22 other drives once, for 0.5 s. The mirrored rule
//! for openings on the right is left out: it misfired beside a crosswalk and a
//! car park, towards a traffic island (00000cf5 5:24, 78:48).
//!
//! Model y and curvature are positive to the right.

use crate::centering::at;

const DT: f64 = 0.01;
const MIN_SPEED: f64 = 30. / 3.6;
const NEAR: f64 = 5.;
const LOOKAHEAD_S: f64 = 1.5;
const LOOKAHEAD_MIN: f64 = 12.;
const LOOKAHEAD_MAX: f64 = 40.;
/// The lane ahead must be this much wider than usual, and no more than that.
const GROW: f64 = 0.5;
const GROW_MAX: f64 = 3.;
/// The right neighbour lane's width may change this much ahead.
const STEADY: f64 = 0.35;
const NEIGHBOUR_MIN: f64 = 2.3;
const NEIGHBOUR_MAX: f64 = 4.2;
/// The usual width is learnt while the lane 1 s ahead is as wide as at the car.
const WIDTH_MIN: f64 = 2.3;
const WIDTH_MAX: f64 = 3.8;
const WIDTH_AGREE: f64 = 0.25;
const WIDTH_TAU_S: f64 = 1.7;
/// m/s² of added lateral acceleration at 100 %, its change per second, and how
/// long the opening must be seen first.
pub const ACCEL_MAX: f64 = 0.5;
const RATE: f64 = 1.;
const CONFIRM_S: f64 = 0.3;
const CURVATURE_MAX: f64 = 1. / 150.;

pub struct Sample<'a> {
    /// `PocketLaneHold` / 100; 0 is off.
    pub strength: f64,
    /// Laneless control, no lane change, turn, ATC, blinker or driver
    /// steering, and navigation does not ask for the left.
    pub allowed: bool,
    pub speed: f64,
    pub model_curvature: f64,
    pub lane_x: &'a [f64],
    pub left_y: &'a [f64],
    pub right_y: &'a [f64],
    /// laneLines[3], the line beyond the right one.
    pub outer_y: &'a [f64],
    pub left_prob: f64,
    pub right_prob: f64,
    pub outer_prob: f64,
    pub path_x: &'a [f64],
    pub path_y: &'a [f64],
}

#[derive(Default)]
pub struct PocketHold {
    /// The width of the lane driven so far; 0 until learnt.
    width: f64,
    seen: f64,
    /// Lateral acceleration added (m/s², + right).
    pub accel: f64,
}

impl PocketHold {
    /// The curvature (1/m, + right) to add to the model's this step.
    pub fn update(&mut self, s: &Sample<'_>) -> f64 {
        if !s.strength.is_finite() || s.strength <= 0. || !s.speed.is_finite() || s.speed < 0. {
            *self = Self::default();
            return 0.;
        }
        self.learn(s);
        let cap = ACCEL_MAX * s.strength.min(1.);
        let wanted = self.wanted(s).map_or(0., |accel| accel.clamp(0., cap));
        self.seen = if wanted > 0. {
            (self.seen + DT).min(CONFIRM_S)
        } else {
            (self.seen - DT).max(0.)
        };
        let target = if self.seen >= CONFIRM_S - 1e-9 {
            wanted
        } else {
            0.
        };
        self.accel += (target - self.accel).clamp(-RATE * DT, RATE * DT);
        if !self.accel.is_finite() {
            self.accel = 0.;
        }
        // Constant in acceleration, so a lower speed needs no more than the cap.
        self.accel / s.speed.max(MIN_SPEED).powi(2)
    }

    fn learn(&mut self, s: &Sample<'_>) {
        let confident = |p: f64| p > 0.5 && p <= 1.;
        if !confident(s.left_prob) || !confident(s.right_prob) {
            return;
        }
        let width = |x: f64| Some(at(s.lane_x, s.right_y, x)? - at(s.lane_x, s.left_y, x)?);
        let start = s.lane_x.first().copied().unwrap_or(0.).max(0.);
        let ahead = s.speed.clamp(8., 30.);
        if let (Some(here), Some(there)) = (width(start), width(ahead)) {
            if (WIDTH_MIN..WIDTH_MAX).contains(&here) && (there - here).abs() < WIDTH_AGREE {
                if self.width == 0. {
                    self.width = here;
                } else {
                    self.width += DT / WIDTH_TAU_S * (here - self.width);
                }
            }
        }
    }

    fn wanted(&self, s: &Sample<'_>) -> Option<f64> {
        if !s.allowed
            || self.width == 0.
            || s.speed < MIN_SPEED
            || !(-CURVATURE_MAX..=CURVATURE_MAX).contains(&s.model_curvature)
            || !(0.3..=1.).contains(&s.left_prob)
            || !(0.5..=1.).contains(&s.right_prob)
            || !(0.3..=1.).contains(&s.outer_prob)
        {
            return None;
        }
        let ahead = (s.speed * LOOKAHEAD_S).clamp(LOOKAHEAD_MIN, LOOKAHEAD_MAX);
        let right = at(s.lane_x, s.right_y, ahead)?;
        let width = right - at(s.lane_x, s.left_y, ahead)?;
        if !(self.width + GROW..=self.width + GROW_MAX).contains(&width) {
            return None;
        }
        let neighbour = |x: f64| Some(at(s.lane_x, s.outer_y, x)? - at(s.lane_x, s.right_y, x)?);
        let here = neighbour(NEAR)?;
        if !(NEIGHBOUR_MIN..NEIGHBOUR_MAX).contains(&here)
            || (neighbour(ahead)? - here).abs() > STEADY
        {
            return None;
        }
        let offset = right - self.width / 2. - at(s.path_x, s.path_y, ahead)?;
        Some(2. * offset * s.speed.powi(2) / ahead.powi(2))
    }
}

#[cfg(test)]
mod tests {
    use super::{PocketHold, Sample, ACCEL_MAX};

    const XS: [f64; 33] = {
        let mut xs = [0.; 33];
        let mut i = 0;
        while i < 33 {
            xs[i] = 192. * (i as f64 / 32.) * (i as f64 / 32.);
            i += 1;
        }
        xs
    };

    struct Road {
        left: [f64; 33],
        right: [f64; 33],
        outer: [f64; 33],
        path: [f64; 33],
    }

    /// A 2.8 m lane whose left line bends away by `open` m at 25 m, the model
    /// in the middle of it; the right lines drift by `right` m and `outer` m.
    fn road(open: f64, right: f64, outer: f64) -> Road {
        let grow = |m: f64| XS.map(|x| m * (x / 25.).min(1.6));
        let (o, r, n) = (grow(open), grow(right), grow(outer));
        let left = std::array::from_fn(|i| -1.4 - o[i]);
        let right: [f64; 33] = std::array::from_fn(|i| 1.4 + r[i]);
        Road {
            left,
            right,
            outer: std::array::from_fn(|i| 4.4 + n[i]),
            path: std::array::from_fn(|i| (left[i] + right[i]) / 2.),
        }
    }

    fn sample(r: &Road) -> Sample<'_> {
        Sample {
            strength: 1.,
            allowed: true,
            speed: 55. / 3.6,
            model_curvature: 0.,
            lane_x: &XS,
            left_y: &r.left,
            right_y: &r.right,
            outer_y: &r.outer,
            left_prob: 0.8,
            right_prob: 0.9,
            outer_prob: 0.8,
            path_x: &XS,
            path_y: &r.path,
        }
    }

    fn learnt() -> PocketHold {
        let mut hold = PocketHold::default();
        let straight = road(0., 0., 0.);
        for _ in 0..300 {
            assert_eq!(hold.update(&sample(&straight)), 0.);
        }
        hold
    }

    fn after(hold: &mut PocketHold, s: &Sample<'_>, steps: usize) -> f64 {
        for _ in 0..steps {
            hold.update(s);
        }
        hold.accel
    }

    #[test]
    fn a_pocket_opening_on_the_left_keeps_the_car_by_the_right_line() {
        let open = road(1.2, 0., 0.);
        let mut hold = learnt();
        assert_eq!(after(&mut hold, &sample(&open), 25), 0., "not before 0.3 s");
        assert!(after(&mut hold, &sample(&open), 100) > 0.2, "steers right");
        assert!(hold.accel <= ACCEL_MAX + 1e-12);
        let k = hold.update(&sample(&open));
        assert!(k > 0. && (k - hold.accel / (55. / 3.6_f64).powi(2)).abs() < 1e-9);
        // the pocket's own line appears: back to the model within half a second
        let straight = road(0., 0., 0.);
        assert_eq!(after(&mut hold, &sample(&straight), 60), 0.);
    }

    #[test]
    fn nothing_when_the_right_side_moves_or_the_model_already_keeps_right() {
        for (why, r) in [
            ("both lines apart", road(0.6, 0.6, 0.)),
            ("the neighbour lane narrows", road(1.2, 0., -0.8)),
            ("too little", road(0.2, 0., 0.)),
            ("too much: a junction", road(4., 0., 0.)),
            ("the right line opens", road(0., 1.2, 0.)),
        ] {
            assert_eq!(after(&mut learnt(), &sample(&r), 200), 0., "{why}");
        }
        let mut r = road(1.2, 0., 0.);
        r.path = [0.2; 33];
        assert_eq!(after(&mut learnt(), &sample(&r), 200), 0., "path right");
    }

    type Case = (&'static str, fn(&mut Sample<'_>));

    #[test]
    fn nothing_when_not_allowed_slow_curved_unsure_or_off() {
        let r = road(1.2, 0., 0.);
        let cases: [Case; 12] = [
            ("not allowed", |s| s.allowed = false),
            ("slow", |s| s.speed = 25. / 3.6),
            ("curve", |s| s.model_curvature = 1. / 100.),
            ("no left line", |s| s.left_prob = 0.1),
            ("no right line", |s| s.right_prob = 0.4),
            ("no neighbour", |s| s.outer_prob = 0.2),
            ("off", |s| s.strength = 0.),
            ("bad strength", |s| s.strength = f64::NAN),
            ("bad speed", |s| s.speed = f64::INFINITY),
            ("unknown curve", |s| s.model_curvature = f64::NAN),
            ("unknown neighbour", |s| s.outer_prob = f64::NAN),
            ("invalid line", |s| s.left_prob = 1.1),
        ];
        for (why, change) in cases {
            let mut s = sample(&r);
            change(&mut s);
            assert_eq!(after(&mut learnt(), &s, 200), 0., "{why}");
        }
        // without a usual width there is nothing to keep
        assert_eq!(after(&mut PocketHold::default(), &sample(&r), 200), 0.);
        // half the setting, half the limit
        let mut s = sample(&r);
        s.strength = 0.5;
        assert!(after(&mut learnt(), &s, 300) <= ACCEL_MAX / 2. + 1e-12);
    }

    #[test]
    fn invalid_confidence_cannot_teach_a_lane_width() {
        let straight = road(0., 0., 0.);
        let mut s = sample(&straight);
        let mut hold = PocketHold::default();
        s.left_prob = f64::NAN;
        hold.update(&s);
        s.left_prob = 0.9;
        s.right_prob = 1.1;
        hold.update(&s);
        assert_eq!(hold.width, 0.);
        s.right_prob = 0.9;
        hold.update(&s);
        assert!((hold.width - 2.8).abs() < 1e-12);
    }

    #[test]
    fn missing_or_short_geometry_does_nothing() {
        let r = road(1.2, 0., 0.);
        let mut hold = learnt();
        let mut s = sample(&r);
        s.outer_y = &[];
        assert_eq!(after(&mut hold, &s, 100), 0.);
        s.lane_x = &[];
        assert_eq!(after(&mut hold, &s, 100), 0.);
    }
}
