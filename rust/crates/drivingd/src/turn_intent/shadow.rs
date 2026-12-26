//! Read-only telemetry for an already validated physical latch.
//! This module owns no control objects. A sample is copied in and a log snapshot
//! comes out. No pending observation can become a desire or carry to a new latch.
use super::{Step, GAP_S};

mod image;
mod weights;
pub(super) const REVISION: &str = weights::REVISION;
pub(super) const VISION_REVISION: &str = image::REVISION;

pub(super) enum Node {
    B(u8, u16, f64),
    L(f64),
}

pub(super) struct Forest {
    pub bias: Option<f64>,
    pub trees: &'static [&'static [Node]],
}

impl Forest {
    pub(super) fn score(&self, x: &[f64]) -> Option<f64> {
        let mut total = self.bias.unwrap_or_default();
        for tree in self.trees {
            let mut index = 0;
            loop {
                match *tree.get(index)? {
                    Node::B(feature, right, threshold) => {
                        let value = *x.get(usize::from(feature))?;
                        // sklearn's bagged trees compare float32 inputs, boosting uses float64.
                        let value = if self.bias.is_some() {
                            value
                        } else {
                            f64::from(value as f32)
                        };
                        index += if value <= threshold {
                            1
                        } else {
                            usize::from(right)
                        };
                    }
                    Node::L(value) => {
                        total += value;
                        break;
                    }
                }
            }
        }
        let p = if self.bias.is_some() {
            1. / (1. + (-total).exp())
        } else {
            total / self.trees.len() as f64
        };
        p.is_finite().then_some(p)
    }
}

#[derive(Clone, Copy)]
pub(super) struct Sample {
    pub step: Step,
    pub t: f64,
    // Steering and heading signs are already aligned to the driver's side.
    pub torque: f64,
    pub pressed: bool,
    pub brake: bool,
    pub gas: bool,
    pub far: f64,
    pub active: bool,
    pub changing: bool,
    pub waiting: bool,
    pub desire: u8,
    pub ignored: bool,
    pub allowed: bool,
    pub limit_kph: f64,
}

impl Sample {
    fn valid(&self) -> bool {
        let s = self.step;
        matches!(s.direction, 1 | 2)
            && [
                self.t,
                s.start,
                s.hold,
                s.speed,
                s.delta,
                s.angle,
                s.near,
                s.room,
                s.outer,
                s.yaw,
                s.prob,
                self.torque,
                self.far,
                self.limit_kph,
            ]
            .iter()
            .all(|v| v.is_finite())
            && s.hold >= 0.
    }

    fn busy(&self) -> bool {
        self.waiting || self.changing || self.desire != 0 || !self.active
    }

    // A diagnostic veto is always terminal for the observation being checked.
    fn veto(&self) -> Option<&'static str> {
        if !self.active {
            Some("inactive")
        } else if self.waiting || self.changing {
            Some("laneChange")
        } else if self.desire != 0 {
            Some("existingDesire")
        } else if self.ignored {
            Some("blinkerIgnored")
        } else if self.pressed && self.torque < 0. {
            Some("oppositeTorque")
        } else if !self.allowed {
            Some("notAllowed")
        } else if self.limit_kph <= 0. || self.step.speed > self.limit_kph.min(50.) {
            Some("configuredLimit")
        } else {
            None
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Point {
    t: f64,
    speed: f64,
    angle: f64,
    near: f64,
    room: f64,
    yaw: f64,
    prob: f64,
    far: f64,
}

impl From<Sample> for Point {
    fn from(x: Sample) -> Self {
        let s = x.step;
        Self {
            t: x.t,
            speed: s.speed,
            angle: s.angle,
            near: s.near,
            room: s.room,
            yaw: s.yaw,
            prob: s.prob,
            far: x.far,
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct Mark {
    pub time: Option<f64>,
    pub checked: Option<f64>,
    pub score: f64,
    pub reason: &'static str,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Report {
    pub direction: u8,
    pub start: f64,
    pub t: f64,
    pub peak: Mark,
    pub signal: Mark,
    pub intent: Mark,
    pub support: Mark,
    pub vision: Mark,
    pub camera_peak: Option<f64>,
    pub camera_frames: u32,
    pub vision_branch: &'static str,
    pub branch: &'static str,
    pub original: Option<f64>,
    pub max_support: Option<f64>,
    pub eligibility: u32,
    pub end: &'static str,
}

impl Mark {
    fn new(t: f64, score: f64, reason: &'static str) -> Self {
        Self {
            time: Some(t),
            checked: None,
            score,
            reason,
        }
    }

    fn recheck(&mut self, time: Option<f64>, veto: Option<&'static str>) {
        if self.reason == "pending" {
            self.checked = time;
            self.reason = veto.unwrap_or("clear");
        }
    }
}

struct Evidence {
    intent: f64,
    score: f64,
    far: f64,
    vision: Option<f64>,
}

#[derive(Default)]
struct Latch {
    report: Report,
    start_speed: f64,
    clear: f64,
    turned: bool,
    moved: bool,
    history: [Point; 16],
    len: usize,
    image_direct: u8,
    image_high: u8,
    voted: u8,
    raw: u8,
    intent: u8,
    support: u8,
    high: u8,
    low: u8,
}

fn bit(value: bool) -> f64 {
    f64::from(u8::from(value))
}

fn count(n: &mut u8, yes: bool) -> u8 {
    *n = if yes { n.saturating_add(1) } else { 0 };
    *n
}

impl Latch {
    fn start(x: Sample) -> Self {
        Self {
            start_speed: x.step.speed,
            clear: x.t,
            report: Report {
                start: x.step.start,
                direction: x.step.direction,
                t: x.t,
                ..Default::default()
            },
            ..Default::default()
        }
    }
    fn prior(&self, ago: usize) -> Point {
        self.history
            .get(ago)
            .filter(|_| ago < self.len)
            .copied()
            .unwrap_or(self.history[0])
    }
    fn features(&self, x: Sample) -> [f64; 27] {
        let s = x.step;
        let p = self.prior(5);
        let q = self.prior(10);
        // Feature order is part of the model version. Deltas are zero until
        // that many real samples exist within this same uninterrupted latch.
        [
            s.hold.min(15.),
            s.speed,
            s.delta,
            s.angle,
            s.angle.abs(),
            s.yaw,
            s.near,
            s.room,
            s.outer,
            s.prob,
            bit(s.long),
            self.start_speed,
            x.torque,
            bit(x.pressed),
            bit(x.brake),
            bit(x.gas),
            s.speed - p.speed,
            s.angle - p.angle,
            s.near - p.near,
            s.yaw - p.yaw,
            s.room - p.room,
            s.prob - p.prob,
            s.angle - q.angle,
            s.yaw - q.yaw,
            s.near - q.near,
            s.room - q.room,
            s.prob - q.prob,
        ]
    }
    fn far_median(&self, t: f64) -> f64 {
        let mut values = [0.; 16];
        let mut n = 0;
        for p in &self.history[..self.len] {
            if p.t < t - 0.3 {
                break;
            }
            values[n] = p.far;
            n += 1;
        }
        values[..n].sort_unstable_by(f64::total_cmp);
        (values[(n - 1) / 2] + values[n / 2]) * 0.5
    }

    fn reset_counts(&mut self) {
        self.image_direct = 0;
        self.image_high = 0;
        self.voted = 0;
        self.raw = 0;
        self.intent = 0;
        self.high = 0;
        self.low = 0;
        self.support = 0;
    }

    fn observe(&mut self, x: Sample, features: Option<&[f32]>) {
        let s = x.step;
        let veto = x.veto();
        let verdict = if x.desire == s.direction && self.report.original == Some(self.report.t) {
            Some("coincident")
        } else {
            veto
        };
        self.report.intent.recheck(Some(x.t), verdict);
        self.report.support.recheck(Some(x.t), verdict);
        self.report.vision.recheck(
            Some(x.t),
            if features.is_none_or(|f| f.len() != 512) {
                Some("noImage")
            } else {
                verdict
            },
        );
        self.report.t = x.t;
        if s.candidate {
            self.report.original = Some(x.t);
        }
        self.turned |= s.angle >= 40.;
        self.moved |= x.changing;
        if x.busy() {
            self.clear = x.t;
        }
        self.history.rotate_right(1);
        self.history[0] = x.into();
        self.len = (self.len + 1).min(self.history.len());
        let stable = x.t - self.clear;
        let wait = if self.turned {
            Some("past40")
        } else if x.busy() {
            veto
        } else if stable < 0.4 || s.hold < 0.5 || self.len < 5 || self.history[4].t < x.t - 0.3 {
            Some("settling")
        } else if !(8. ..=50.).contains(&s.speed) {
            Some("speed")
        } else if s.angle.abs() >= 25. {
            Some("steering")
        } else {
            None
        };
        if let Some(reason) = wait {
            self.report.end = reason;
            self.reset_counts();
            return;
        }
        self.report.eligibility = self.report.eligibility.saturating_add(1);
        let row = self.features(x);
        let (Some(intent), Some(support)) =
            (weights::INTENT.score(&row), weights::SUPPORT.score(&row))
        else {
            self.report.end = "invalidScore";
            self.reset_counts();
            return;
        };
        self.report.max_support = Some(self.report.max_support.map_or(support, |v| v.max(support)));
        self.report.end = veto.unwrap_or("belowThreshold");
        if self.report.peak.time.is_none() || intent > self.report.peak.score {
            self.report.peak = Mark::new(x.t, intent, veto.unwrap_or("clear"));
        }
        let vision = features.and_then(|v| image::score(v, &row, s.direction == 1));
        if let Some(v) = vision {
            self.report.camera_frames = self.report.camera_frames.saturating_add(1);
            self.report.camera_peak = Some(self.report.camera_peak.map_or(v, |peak| peak.max(v)));
        }
        let far = self.far_median(x.t);
        self.track(
            x,
            Evidence {
                intent,
                score: support,
                far,
                vision,
            },
            stable,
            veto,
        );
    }

    fn track(&mut self, x: Sample, prediction: Evidence, stable: f64, veto: Option<&'static str>) {
        let Evidence {
            intent,
            score,
            far,
            vision,
        } = prediction;
        let s = x.step;
        let high_score = intent >= weights::INTENT_MIN;
        let first = count(&mut self.raw, high_score) >= weights::INTENT_FRAMES;
        if first && self.report.signal.time.is_none() {
            self.report.signal = Mark::new(x.t, intent, veto.unwrap_or("clear"));
        }
        let clear = count(&mut self.intent, high_score && veto.is_none()) >= weights::INTENT_FRAMES;
        if clear && self.report.intent.time.is_none() {
            self.report.intent = Mark::new(x.t, intent, "pending");
        }
        if self.report.support.time.is_some() && self.report.vision.time.is_some() {
            return;
        }

        // Compare the edge/approach detector with a learned filter, plus the
        // two post-lane-change cases. These checks have no output to DesireHelper.
        let road = (0. ..=3.5).contains(&s.room);
        let direct = (road || (s.yaw >= 4. && s.prob >= 0.01))
            && (s.delta < 3. || s.speed >= 15.)
            && (s.yaw >= 4. || (s.outer < 0.1 && (s.angle.abs() <= 10. || s.prob >= 0.05)));
        let slow = s.speed <= 22. && s.delta <= -1.5 && stable >= 1.2 && s.angle.abs() <= 15.;
        let staged = road && (s.yaw >= 12. || slow);
        // At crawl speed a queue can look like a turn. During acceleration
        // require the more distant prediction to corroborate it.
        let low_speed_evidence =
            s.yaw >= 3. || s.prob >= 0.05 || (far >= 12. && s.yaw >= 2. && far - s.yaw >= 4.);
        let evidence = (s.speed > 15. || low_speed_evidence) && (s.delta < 3. || far >= 12.);
        let agreement = count(
            &mut self.voted,
            high_score && score >= 0.60 && evidence && veto.is_none(),
        ) >= 2;
        let matches = evidence
            && s.speed <= 35.
            && s.outer < 0.3
            && s.near >= 1.15
            && score >= weights::SUPPORT_MIN
            && if s.long { staged } else { direct };
        let accepted = count(&mut self.support, matches) >= if s.long { 5 } else { 3 };
        let prior = self.history[..self.len].iter().find(|v| v.t <= x.t - 0.5);
        let after = self.moved
            && self.start_speed > 40.
            && s.outer < 0.1
            && road
            && s.near >= 1.15
            && prior.is_some_and(|p| s.near - p.near >= -0.2);
        let fast = after
            && s.speed > 35.
            && s.speed <= 42.
            && stable >= 1.
            && s.hold >= 2.
            && s.delta <= -4.
            && s.angle.abs() <= 12.
            && s.near >= 1.4
            && (-1. ..=6.).contains(&s.yaw)
            && (-1. ..=20.).contains(&far);
        let slow =
            after && s.speed <= 35. && s.hold >= 4. && s.delta <= -3. && s.yaw >= 6. && far >= 20.;
        let high = count(&mut self.high, fast) >= 4;
        let low = count(&mut self.low, slow) >= 3;
        // This score is only compared when this exact native frame supplies
        // an embedding. A missing vector clears the two camera counters.
        let camera_ready = vision.is_some_and(|v| v >= 0.05);
        // Camera pitch alone can produce a high score just after a lane change.
        // At higher speed require both a quiet interval and a non-image vote.
        let corroborated = s.speed <= 35. || (stable >= 1. && (score >= 0.5 || intent >= 0.5));
        let visual = count(
            &mut self.image_high,
            vision.is_some_and(|v| v >= 0.90) && corroborated && veto.is_none(),
        ) >= 4;
        let combined =
            count(&mut self.image_direct, camera_ready && matches) >= if s.long { 5 } else { 3 };
        if self.report.vision.time.is_none()
            && (visual || combined || ((high || low) && camera_ready))
        {
            if let Some(v) = vision {
                self.report.vision = Mark::new(x.t, v, veto.unwrap_or("pending"));
                self.report.vision_branch = if visual {
                    "image"
                } else if combined {
                    "filtered"
                } else {
                    "postLane"
                };
            }
        }
        if self.report.support.time.is_none() && (agreement || accepted || high || low) {
            self.report.support = Mark::new(x.t, score, veto.unwrap_or("pending"));
            self.report.branch = if agreement {
                "agreement"
            } else if accepted {
                if s.long {
                    "staged"
                } else {
                    "direct"
                }
            } else if high {
                "postLaneHigh"
            } else {
                "postLaneLow"
            };
        }
    }

    fn finish(mut self, reason: &'static str) -> Report {
        self.report.intent.recheck(None, Some(reason));
        self.report.support.recheck(None, Some(reason));
        self.report.vision.recheck(None, Some(reason));
        self.report
    }
}

#[derive(Default)]
pub(super) struct Observer {
    latch: Option<Latch>,
}

impl Observer {
    /// One summary on latch end, including an interrupted next-frame check.
    /// Release, reversal, invalid data and gaps cannot transfer any history.
    pub(super) fn update(
        &mut self,
        sample: Option<Sample>,
        features: Option<&[f32]>,
    ) -> Option<Report> {
        let Some(x) = sample.filter(Sample::valid) else {
            return self.latch.take().map(|l| l.finish("ended"));
        };
        let changed = self.latch.as_ref().is_some_and(|l| {
            let r = &l.report;
            r.direction != x.step.direction
                || r.start != x.step.start
                || x.t <= r.t
                || x.t - r.t > GAP_S
        });
        let last = if changed {
            self.latch.take().map(|l| l.finish("interrupted"))
        } else {
            None
        };
        // Do not infer a new start speed half-way through a broken latch.
        if self.latch.is_some() || x.step.hold == 0. {
            self.latch
                .get_or_insert_with(|| Latch::start(x))
                .observe(x, features);
        }
        last
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_desire::turn_intent::Status;

    fn votes(v: f64) -> Evidence {
        Evidence {
            intent: v,
            score: v,
            far: 10.,
            vision: None,
        }
    }
    fn sample(i: u32) -> Sample {
        let t = f64::from(i) * 0.05;
        Sample {
            t,
            step: Step {
                status: Status::Hold,
                candidate: false,
                direction: 2,
                start: 0.,
                hold: t,
                long: false,
                speed: 23.,
                delta: -2.,
                angle: 3.,
                near: 1.6,
                room: 1.25,
                outer: 0.02,
                yaw: 5.,
                prob: 0.04,
            },
            torque: 180.,
            pressed: false,
            brake: false,
            gas: false,
            far: 18.,
            active: true,
            changing: false,
            waiting: false,
            desire: 0,
            ignored: false,
            allowed: true,
            limit_kph: 50.,
        }
    }

    #[test]
    fn no_summary_without_a_latch_and_only_one_on_release() {
        let mut s = Observer::default();
        assert!(s.update(None, None).is_none());
        for i in 0..50 {
            let mut x = sample(i);
            x.step.candidate = i == 15;
            assert!(s.update(Some(x), None).is_none());
        }
        let r = s.update(None, None).unwrap();
        assert_eq!(r.original, Some(0.75));
        assert!(r.peak.time.is_some());
        assert!(s.update(None, None).is_none());
    }

    #[test]
    fn a_blocked_signal_cannot_be_carried_into_a_clear_frame() {
        let mut l = Latch::start(sample(0));
        for i in 11..=17 {
            l.track(sample(i), votes(1.), 0.8, Some("oppositeTorque"));
        }
        assert_eq!(l.report.signal.reason, "oppositeTorque");
        assert_eq!(l.report.intent.time, None);
        assert_eq!(l.report.support.reason, "oppositeTorque");
        l.track(sample(18), votes(0.), 1., None);
        assert_eq!(l.report.intent.time, None);
        assert_eq!(l.report.support.reason, "oppositeTorque");
    }

    #[test]
    fn next_frame_can_veto_without_a_retry() {
        let mut l = Latch::start(sample(0));
        for i in 10..=15 {
            l.track(sample(i), votes(1.), 1., None);
        }
        let first = l.report.intent.time;
        assert_eq!(l.report.intent.reason, "pending");
        let mut blocked = sample(16);
        blocked.ignored = true;
        l.observe(blocked, None);
        for i in 17..=24 {
            l.track(sample(i), votes(1.), 1., None);
        }
        assert_eq!(l.report.intent.time, first);
        assert_eq!(l.report.intent.reason, "blinkerIgnored");
        assert_eq!(l.report.intent.checked, Some(blocked.t));
        assert_eq!(l.report.support.reason, "blinkerIgnored");
    }

    #[test]
    fn invalid_samples_gaps_and_reversal_do_not_reuse_history() {
        let mut s = Observer::default();
        s.update(Some(sample(0)), None);
        let mut invalid = sample(1);
        invalid.far = f64::NAN;
        assert!(s.update(Some(invalid), None).is_some());
        assert!(s.update(Some(sample(2)), None).is_none());
        assert!(s.update(None, None).is_none());
        s.update(Some(sample(0)), None);
        assert!(s.update(Some(sample(9)), None).is_some());
        assert!(s.update(None, None).is_none());
        s.update(Some(sample(0)), None);
        let mut left = sample(1);
        left.step.direction = 1;
        left.step.start = left.t;
        left.step.hold = 0.;
        assert_eq!(s.update(Some(left), None).unwrap().direction, 2);
        let r = s.update(None, None).unwrap();
        assert_eq!(r.direction, 1);
        assert!(r.peak.time.is_none());
    }

    #[test]
    fn inactive_changing_or_already_turned_never_scores() {
        let mut s = Observer::default();
        for i in 0..60 {
            let mut x = sample(i);
            x.active = i >= 15;
            x.waiting = (15..24).contains(&i);
            x.changing = (24..32).contains(&i);
            if i == 32 {
                x.step.angle = 45.;
            }
            s.update(Some(x), None);
        }
        let r = s.update(None, None).unwrap();
        assert_eq!(r.eligibility, 0);
        assert_eq!(r.end, "past40");
    }

    #[test]
    fn missing_vision_is_not_a_vote_and_cannot_block_vehicle_only_scores() {
        let row = [0.; 27];
        assert_eq!(image::score(&[], &row, false), None);
        assert_eq!(image::score(&[0.; 512], &row, true), None);
        assert_eq!(image::score(&[f32::NAN; 512], &row, false), None);
        let mut unit = [0.; 512];
        unit[0] = 1.;
        assert!(image::score(&unit, &row, false).is_some());
        let mut l = Latch::start(sample(0));
        for i in 10..=16 {
            l.track(sample(i), votes(1.), 1., None);
        }
        assert!(l.report.vision.time.is_none());
        assert!(l.report.intent.time.is_some());
        assert!(l.report.support.time.is_some());
    }

    #[test]
    fn own_limit_override_and_pre_lane_change_all_veto_the_comparison() {
        let mut s = sample(14);
        s.limit_kph = 20.;
        assert_eq!(s.veto(), Some("configuredLimit"));
        s.limit_kph = 50.;
        s.waiting = true;
        assert_eq!(s.veto(), Some("laneChange"));
        s.waiting = false;
        s.pressed = true;
        s.torque = -100.;
        assert_eq!(s.veto(), Some("oppositeTorque"));
        s.pressed = false;
        s.allowed = false;
        assert_eq!(s.veto(), Some("notAllowed"));
    }

    #[test]
    fn camera_high_needs_confirmation_after_a_lane_change() {
        let mut l = Latch::start(sample(0));
        for i in 10..=22 {
            let mut x = sample(i);
            x.step.speed = 43.;
            let votes = Evidence {
                intent: 0.2,
                score: 0.1,
                far: 0.,
                vision: Some(0.96),
            };
            l.track(x, votes, 0.60, None);
        }
        assert!(l.report.vision.time.is_none());
        for i in 23..=26 {
            let mut x = sample(i);
            x.step.speed = 43.;
            let votes = Evidence {
                intent: 0.75,
                score: 0.1,
                far: 0.,
                vision: Some(0.96),
            };
            l.track(x, votes, 1.5, None);
        }
        assert_eq!(l.report.vision.time, Some(sample(26).t));
        assert!(l.report.support.time.is_none());
    }

    #[test]
    fn a_gap_in_camera_votes_resets_only_the_image_streak() {
        let mut l = Latch::start(sample(0));
        for i in 10..=16 {
            let evidence = Evidence {
                intent: 0.8,
                score: 0.05,
                far: 0.,
                vision: if i == 13 { None } else { Some(0.95) },
            };
            l.track(sample(i), evidence, 1., None);
        }
        assert!(l.report.vision.time.is_none());
        assert!(l.report.intent.time.is_some());
        let r = l.finish("ended");
        assert_eq!(r.intent.reason, "ended");
        assert_eq!(r.intent.checked, None);
    }
}
