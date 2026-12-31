//! joongyu01/carrot-wip-dev `carrot/bump_shake.py` (5856e97c8): the car's own
//! pitching tells that it has already driven over the announced speed bump.
//!
//! Why: the stock navigation's bump point can lie well behind the real bump. In
//! a tester's route (00000002--89d6c2a69e, minutes 6 and 8) the wheels hit it 25
//! and 31 m before the point, so the car kept the bump speed for 2.4 and 3.3 s
//! after it was over. A fixed early release cannot fix that: the offset differs
//! per place, and it would speed up before the bumps whose point is right.
//!
//! How: a bump lifts the front axle, then the rear axle 3 m later, whatever its
//! shape, so the car pitches. Only while a stock bump is announced and within
//! [`WINDOW_M`]: the pitch rate swings by [`SWING`] within [`SWING_S`] (hit);
//! then at least [`WHEELBASE_M`] and [`QUIET_M`] without a strong rate (passed).
//! Anything unclear (no hit, one-sided hit, rough approach, stale pose) leaves
//! the release to the navigation point. It can only release earlier, never
//! later, and never asks for speed. Nothing is stored per place.
//!
//! Known limit: on a long raised crosswalk the car is released on the flat top;
//! the second of two close bumps is not seen as separate when the navigation
//! announces only that one.
use std::collections::VecDeque;

/// The navigation's point may lie this far behind the real bump (m).
pub const WINDOW_M: f64 = 32.;
/// Odometer jitter of one announced bump (m); bumps are at least 20 m apart.
pub const SAME_BUMP_M: f64 = 10.;
/// The tail of the previous bump, ignored after the target changes (m).
pub const SETTLE_M: f64 = 8.;
pub const WHEELBASE_M: f64 = 3.;
pub const QUIET_M: f64 = 1.;
/// Peak to peak pitch rate (rad/s) within `SWING_S` (s).
pub const SWING: f64 = 0.25;
pub const SWING_S: f64 = 0.6;
/// rad/s
pub const QUIET_RATE: f64 = 0.10;
/// Roll swing / pitch swing: a pothole under one wheel rolls the car.
pub const ONE_SIDED: f64 = 0.6;
/// rad/s, and its share of the samples 5..35 m before the hit.
pub const ROUGH_RATE: f64 = 0.05;
pub const ROUGH_SHARE: f64 = 0.25;
pub const ROUGH_MIN_SAMPLES: usize = 15;
/// livePose comes every 0.05 s; a longer silence (s) after the hit can hide a bump.
pub const GAP_S: f64 = 0.2;
/// 20 s of livePose.
const MAX_SAMPLES: usize = 400;

/// livePose: time (s), pitch rate and roll rate (rad/s, device frame).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct Pose {
    pub time: f64,
    pub pitch: f64,
    pub roll: f64,
}

#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct BumpShake {
    odometer: f64,
    target: Option<f64>,
    start: f64,
    #[serde(skip)]
    samples: VecDeque<(Pose, f64)>,
    /// `Pose::time` of the last one.
    seen: f64,
    hit: Option<f64>,
    last_strong: f64,
    passed: bool,
    ignored: bool,
}

impl BumpShake {
    fn reset(&mut self, target: f64) {
        self.target = Some(target);
        self.start = self.odometer;
        self.samples.clear();
        self.hit = None;
        self.last_strong = 0.;
        self.passed = false;
        self.ignored = false;
    }

    /// Whether the announced bump is behind the car. `delta`: metres driven
    /// since the last call; `distance`: announced distance (m), 0 for none.
    /// Call it every tick: it counts the metres through a CAN dropout too.
    pub fn update(&mut self, delta: f64, distance: f64, pose: Option<Pose>) -> bool {
        self.odometer += delta.max(0.);
        if let Some(pose) = pose {
            // Metres nobody watched are not quiet ones.
            self.ignored |= self.hit.is_some() && pose.time - self.seen > GAP_S;
            self.seen = pose.time;
        }
        if distance <= 0. {
            return false; // the state stays: the same bump can come back
        }
        let target = self.odometer + distance;
        if self
            .target
            .is_none_or(|old| (target - old).abs() > SAME_BUMP_M)
        {
            self.reset(target);
        }
        if self.passed {
            return true;
        }
        let Some(pose) = pose.filter(|p| {
            !self.ignored
                && self
                    .samples
                    .back()
                    .is_none_or(|(last, _)| p.time > last.time)
        }) else {
            return false;
        };
        if self.samples.len() == MAX_SAMPLES {
            self.samples.pop_front();
        }
        self.samples.push_back((pose, self.odometer));
        if distance > WINDOW_M || self.odometer - self.start < SETTLE_M {
            return false;
        }
        let Some(hit) = self.hit else {
            let pitch = self.swing(pose.time, |p| p.pitch);
            if pitch > SWING {
                if self.swing(pose.time, |p| p.roll) > ONE_SIDED * pitch || self.rough_approach() {
                    self.ignored = true; // not clearly this bump
                } else {
                    self.hit = Some(self.odometer);
                    self.last_strong = self.odometer;
                }
            }
            return false;
        };
        if pose.pitch.abs() > QUIET_RATE {
            self.last_strong = self.odometer;
        }
        self.passed =
            self.odometer - hit >= WHEELBASE_M && self.odometer - self.last_strong >= QUIET_M;
        self.passed
    }

    fn swing(&self, now: f64, rate: impl Fn(&Pose) -> f64) -> f64 {
        let (low, high) = self
            .samples
            .iter()
            .rev()
            .take_while(|(pose, _)| pose.time >= now - SWING_S)
            .map(|(pose, _)| rate(pose))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), v| {
                (low.min(v), high.max(v))
            });
        high - low
    }

    fn rough_approach(&self) -> bool {
        let (mut all, mut rough) = (0_usize, 0_usize);
        for (pose, at) in &self.samples {
            let before = self.odometer - at;
            if before > 5. && before < 35. {
                all += 1;
                rough += usize::from(pose.pitch.abs() > ROUGH_RATE);
            }
        }
        all >= ROUGH_MIN_SAMPLES && rough as f64 > ROUGH_SHARE * all as f64
    }
}

#[cfg(test)]
mod tests {
    use super::{BumpShake, Pose, WHEELBASE_M};

    const V: f64 = 7.;
    const DT: f64 = 0.05;
    /// (m from the front wheels' hit, pitch rate) measured on one bump of
    /// route 00000002--89d6c2a69e, minute 6.
    const BUMP: [(f64, f64); 6] = [
        (0., -0.17),
        (1.6, 0.),
        (3.2, 0.24),
        (4.8, 0.05),
        (6.4, -0.13),
        (8., 0.),
    ];

    fn shape(x: f64) -> f64 {
        BUMP.windows(2)
            .find(|p| p[0].0 <= x && x < p[1].0)
            .map_or(0., |p| {
                p[0].1 + (p[1].1 - p[0].1) * (x - p[0].0) / (p[1].0 - p[0].0)
            })
    }

    /// Drive to 99 m with the navigation point at 100 m; the released metre.
    fn drive(hit: Option<f64>, roll: f64, noise: f64, pose: bool) -> Option<f64> {
        let (mut shake, mut x) = (BumpShake::default(), 0.);
        for step in 1.. {
            x += V * DT;
            if x >= 99. {
                break;
            }
            let rate = hit.map_or(0., |h| shape(x - h)) + if step % 4 < 2 { noise } else { -noise };
            let sample = pose.then_some(Pose {
                time: f64::from(step) * DT,
                pitch: rate,
                roll: rate * roll,
            });
            if shake.update(V * DT, 100. - x, sample) {
                return Some(x);
            }
        }
        None
    }

    #[test]
    fn a_late_navigation_point_is_released_right_after_the_rear_wheels() {
        let at = drive(Some(75.), 0., 0., true).unwrap();
        assert!(75. + WHEELBASE_M < at && at < 85., "{at}");
    }

    #[test]
    fn unclear_cases_stay_with_the_navigation_point() {
        assert_eq!(drive(None, 0., 0., true), None, "painted or flat bump");
        assert_eq!(drive(Some(75.), 0., 0., false), None, "no pose");
        assert_eq!(drive(Some(75.), 0.9, 0., true), None, "one wheel");
        assert_eq!(drive(Some(75.), 0., 0.08, true), None, "rough road");
        assert_eq!(drive(Some(55.), 0., 0., true), None, "another bump");
    }

    /// Bumps at 75 and 84 m, the pose lost from `from` to `to` m; the released metre.
    fn blind(from: f64, to: f64) -> Option<f64> {
        let (mut shake, mut x) = (BumpShake::default(), 0.);
        for step in 1..283 {
            x += V * DT;
            let pose = Pose {
                time: f64::from(step) * DT,
                pitch: shape(x - 75.) + shape(x - 84.),
                roll: 0.,
            };
            let seen = !(from..to).contains(&x);
            if shake.update(V * DT, 100. - x, seen.then_some(pose)) {
                return Some(x);
            }
        }
        None
    }

    #[test]
    fn a_pose_lost_after_the_hit_leaves_the_release_to_the_navigation_point() {
        let seen = blind(0., 0.).unwrap();
        assert!(seen < 84., "{seen}");
        assert_eq!(blind(79., 91.), None, "over the second bump");
        assert_eq!(blind(79., 81.), None, "just before it");
        // A few lost ones, or a gap that was over before the hit, cost nothing.
        assert_eq!(blind(79., 79.6), Some(seen));
        assert_eq!(blind(40., 60.), Some(seen));
    }

    #[test]
    fn a_can_gap_keeps_the_release_and_the_next_bump_starts_over() {
        let (mut shake, mut x) = (BumpShake::default(), 0.);
        let mut state = std::collections::BTreeMap::new();
        for step in 1..430 {
            x += V * DT;
            let left = if x > 86. && x < 92. {
                0.
            } else if x < 100. {
                100. - x
            } else {
                180. - x
            };
            let pose = Pose {
                time: f64::from(step) * DT,
                pitch: shape(x - 75.),
                roll: 0.,
            };
            state.insert(x.round() as i64, shake.update(V * DT, left, Some(pose)));
        }
        assert!(state[&85] && !state[&89] && state[&95]);
        assert!(!state[&105] && !state[&145]);
    }
}
