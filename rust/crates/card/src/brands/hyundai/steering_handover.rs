//! Source angle-control authority handover; angle commands remain independently limited.
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum State {
    Waiting,
    Blocked,
    Capture,
    Recover,
    Offering,
    Withdrawing,
    Returning,
}
impl State {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Waiting => "waiting",
            Self::Blocked => "blocked",
            Self::Capture => "capture",
            Self::Recover => "recover",
            Self::Offering => "offering",
            Self::Withdrawing => "withdrawing",
            Self::Returning => "returning",
        }
    }
}
#[derive(Serialize)]
pub struct SteeringHandover {
    pub mode: i32,
    pub last_time: Option<f64>,
    pub raw_history: VecDeque<f64>,
    pub history: VecDeque<(f64, f64, f64)>,
    pub force_history: VecDeque<(f64, f64)>,
    pub effort: Option<f64>,
    pub error: f64,
    pub state: State,
    pub cap: f64,
    pub qualify: f64,
    pub release: f64,
    pub strong: f64,
    pub armed_at: Option<f64>,
    pub release_qualify: f64,
    pub offer_since: f64,
    pub offer_effort: f64,
    pub offer_sign: f64,
    pub capture_effort: f64,
    pub capture_since: f64,
    pub previous_driver: f64,
    pub direction_time: f64,
    /// How long a hand has pushed against the command.
    pub push: f64,
    /// What a hand took of `cap` while that recovers and has not given back yet.
    pub taken: f64,
    /// A hand was felt in this recovery, whichever way it pushed.
    pub touched: bool,
}
impl Default for SteeringHandover {
    fn default() -> Self {
        Self {
            mode: 0,
            last_time: None,
            raw_history: VecDeque::new(),
            history: VecDeque::new(),
            force_history: VecDeque::new(),
            effort: None,
            error: 0.,
            state: State::Waiting,
            cap: 0.,
            qualify: 0.,
            release: 0.,
            strong: 0.,
            armed_at: None,
            release_qualify: 0.,
            offer_since: 0.,
            offer_effort: 0.,
            offer_sign: 0.,
            capture_effort: 0.,
            capture_since: 0.,
            previous_driver: 0.,
            direction_time: 0.,
            push: 0.,
            taken: 0.,
            touched: false,
        }
    }
}
#[derive(Clone, Copy, Deserialize)]
pub struct Input {
    pub mode: i32,
    pub now: f64,
    pub baseline: f64,
    pub minimum: f64,
    pub maximum: f64,
    pub driver: f64,
    pub threshold: f64,
    pub pressed: bool,
    pub target_error: f64,
    pub command_error: f64,
    pub speed: f64,
    pub wheelbase: f64,
    pub steer_ratio: f64,
    pub active: bool,
    pub valid: bool,
    /// The model is there but not sure of its path: until it is, a recovery only falls or
    /// waits. It does not end either, because the older rule raises the ceiling regardless.
    pub unsure: bool,
}
fn approach(value: f64, target: f64, step: f64) -> f64 {
    value + (-step).max(step.min(target - value))
}
impl SteeringHandover {
    pub fn reset(&mut self, mode: i32, now: Option<f64>) {
        *self = Self {
            mode,
            last_time: now,
            ..Self::default()
        };
    }
    pub fn update(&mut self, i: Input) -> f64 {
        use State::*;
        let mode = if (1..=3).contains(&i.mode) { i.mode } else { 0 };
        if mode == 0 || mode != self.mode || !i.active {
            self.reset(mode, Some(i.now));
            return i.baseline;
        }
        let dt = self.last_time.map_or(0., |t| i.now - t);
        self.last_time = Some(i.now);
        let valid = i.valid
            && !(i.unsure && self.state == Waiting)
            && [
                i.now,
                dt,
                i.baseline,
                i.minimum,
                i.maximum,
                i.driver,
                i.threshold,
                i.target_error,
                i.command_error,
                i.speed,
                i.wheelbase,
                i.steer_ratio,
            ]
            .iter()
            .all(|v| v.is_finite())
            && dt > 0.
            && dt <= 0.03
            && i.threshold > 0.
            && i.wheelbase > 0.
            && i.steer_ratio > 0.
            && 0. <= i.minimum
            && i.minimum < i.maximum
            && 0. <= i.baseline
            && i.baseline <= i.maximum;
        if !valid {
            let owned = self.state != Waiting;
            let cap = self.cap - self.taken;
            self.reset(mode, Some(i.now));
            if owned {
                self.state = Blocked;
                self.cap = i.baseline.min(cap);
                return self.cap;
            }
            return i.baseline;
        }
        let raw = i.driver.abs() / i.threshold;
        self.direction_time = if i.driver * self.previous_driver > 0. {
            self.direction_time + dt
        } else {
            0.
        };
        self.previous_driver = i.driver;
        if self.raw_history.len() == 3 {
            self.raw_history.pop_front();
        }
        self.raw_history.push_back(raw);
        let mut values = self.raw_history.iter().copied().collect::<Vec<_>>();
        values.sort_by(f64::total_cmp);
        let magnitude = if values.len() % 2 == 1 {
            values[values.len() / 2]
        } else {
            (values[values.len() / 2 - 1] + values[values.len() / 2]) / 2.
        };
        self.effort = Some(
            self.effort
                .map_or(magnitude, |e| e + dt / (0.12 + dt) * (magnitude - e)),
        );
        let effort = self.effort.expect("effort initialized");
        let error = i.target_error.abs().max(i.command_error.abs());
        self.error += dt / (0.08 + dt) * (error - self.error);
        self.history.push_back((i.now, effort, self.error));
        while self.history.len() > 1 && i.now - self.history[0].0 > 0.22 {
            self.history.pop_front();
        }
        let span = i.now - self.history[0].0;
        let effort_change = effort - self.history[0].1;
        let error_change = self.error - self.history[0].2;
        let margin = 3_f64.min(
            (0.8 * i.wheelbase / (i.speed * i.speed).max(25.))
                .atan()
                .to_degrees()
                * i.steer_ratio,
        );
        let error_quality = 0_f64.max(1_f64.min((2. * margin - error.max(self.error)) / margin));
        let converging = error.max(self.error) <= margin || error_change < -0.05;
        let yielding = effort_change <= 0.05;
        let low = !i.pressed && raw <= 0.6 && magnitude <= 0.6;
        self.release = if low { self.release + dt } else { 0. };
        self.strong = if i.pressed && raw > 1. && magnitude > 1. && self.direction_time > 0. {
            self.strong + dt
        } else {
            0.
        };
        if self.strong >= 0.15 {
            self.armed_at = Some(i.now);
        }
        self.force_history.push_back((i.now, raw));
        while self.force_history.len() > 1 && i.now - self.force_history[0].0 > 0.4 {
            self.force_history.pop_front();
        }
        let force_span = i.now - self.force_history[0].0;
        let fall = (self.force_history[0].1 - magnitude) / force_span.max(dt);
        let peak = self
            .force_history
            .iter()
            .map(|v| v.1)
            .fold(f64::NEG_INFINITY, f64::max);
        let candidate = self.armed_at.is_some_and(|t| i.now - t <= 0.5)
            && !i.pressed
            && raw <= 1.
            && magnitude <= 1.
            && peak - magnitude >= 0.25
            && peak >= 1.05
            && fall >= 0.5;
        self.release_qualify = if candidate {
            self.release_qualify + dt
        } else {
            0.
        };
        if (mode == 2 || mode == 3)
            && self.release_qualify >= 0.03
            && i.baseline <= 80.
            && !matches!(self.state, Capture | Recover | Returning)
        {
            if self.state == Waiting {
                self.cap = i.baseline;
            }
            self.state = Capture;
            self.capture_since = i.now;
            self.capture_effort = raw;
            self.armed_at = None;
            self.release_qualify = 0.;
        }
        if matches!(self.state, Capture | Recover) {
            let renewed =
                i.pressed || self.state == Capture && raw > 0.8_f64.max(self.capture_effort + 0.15);
            if renewed {
                self.state = Blocked;
            } else if self.state == Capture {
                if self.release >= 0.06 {
                    self.state = Recover;
                } else if i.now - self.capture_since >= 0.3 {
                    self.state = Withdrawing;
                    self.offer_effort = effort;
                    self.offer_sign = i.driver;
                }
            }
        }
        if matches!(self.state, Offering | Withdrawing) {
            let reversed = i.driver * self.offer_sign < 0. && raw > 0.7;
            let renewed = reversed
                || raw > 3.2
                || raw > self.offer_effort + 0.4
                || effort > self.offer_effort + 0.15
                || effort_change > 0.2;
            let elapsed = i.now - self.offer_since;
            if renewed {
                self.state = Blocked;
            } else if self.state == Offering && self.release >= 0.1 {
                self.state = Returning;
            } else if self.state == Offering
                && ((elapsed >= 0.6 && self.offer_effort - effort < 0.1) || elapsed >= 1.5)
            {
                self.state = Withdrawing;
            }
        }
        let eligible = (mode == 1 || mode == 3)
            && self.state == Waiting
            && span >= 0.18
            && i.pressed
            && self.direction_time >= 0.2
            && 0.6 < effort
            && effort < 3.
            && raw <= 3.2_f64.min(effort + 0.4)
            && i.baseline <= 80.
            && error_quality > 0.
            && converging
            && yielding;
        self.qualify = if eligible { self.qualify + dt } else { 0. };
        if self.qualify >= 0.25 {
            self.state = Offering;
            self.offer_since = i.now;
            self.offer_effort = effort;
            self.offer_sign = i.driver;
            self.cap = i.baseline;
            self.qualify = 0.;
        }
        // After a release the wheel often drags a loose hand along, for 0.02 to 0.1 s at a
        // time. That must not cost the 2 s of a new start from the minimum. So while the
        // ceiling recovers, a hand that pushes against the command takes nothing for 0.025 s,
        // then all of it as fast as a press does, but only for as long as it pushes. What it
        // took comes back slowly, and the rest of the recovery is slower too: the hand may
        // be one that holds on. The older rule hardly gives in to such a hand, so a recovery
        // in which one was felt is not over before it is off for the 2 s of that new start.
        let hand = raw > 1. || raw > 0.6 && i.driver * i.command_error < 0.;
        self.push = if hand { self.push + dt } else { 0. };
        self.touched = matches!(self.state, Recover | Returning) && (self.touched || raw > 0.6);
        let over = !i.unsure && self.taken == 0. && (!self.touched || self.release >= 2.);
        let ceiling = if i.unsure { self.cap } else { i.maximum };
        match self.state {
            Offering => {
                let strength = raw.max(effort);
                let force_cap = if strength <= 1.3 {
                    80.
                } else if strength <= 2. {
                    80. - (strength - 1.3) * 50.
                } else {
                    i.minimum.max(45. - (strength - 2.) * 20.)
                };
                let desired = i.minimum + (i.maximum.min(force_cap) - i.minimum) * error_quality;
                if desired <= self.cap || (converging && yielding) {
                    self.cap = approach(self.cap, desired.min(ceiling), 110. * dt);
                }
            }
            Capture => self.cap = approach(self.cap, ceiling.min(45.), 110. * dt),
            Recover => {
                let quality = 0.25_f64.max(1_f64.min(margin / margin.max(error).max(self.error)));
                let rate = (i.maximum - i.minimum) / 0.5 * quality;
                let rate = if self.touched { rate.min(150.) } else { rate };
                if !hand {
                    self.cap = approach(self.cap, ceiling, rate * dt);
                }
                if self.cap == i.maximum && i.baseline == i.maximum && over {
                    self.state = Waiting;
                }
            }
            Withdrawing => {
                self.cap = approach(self.cap, i.minimum, 110. * dt);
                if self.cap == i.minimum {
                    self.state = Blocked;
                }
            }
            Blocked => {
                self.cap = approach(self.cap - self.taken, i.minimum, 2000. * dt);
                if self.release >= 0.2 && self.cap == i.minimum {
                    self.state = Returning;
                }
            }
            Returning => {
                if i.pressed {
                    self.state = Blocked;
                    self.cap = approach(self.cap - self.taken, i.minimum, 2000. * dt);
                } else {
                    if !hand {
                        let baseline = i.baseline.min(ceiling);
                        self.cap = approach(self.cap, self.cap.max(baseline), 110. * dt);
                    }
                    if self.cap == i.baseline && over {
                        self.state = Waiting;
                    }
                }
            }
            Waiting => {}
        }
        if self.state == Waiting {
            self.cap = i.baseline;
            return i.baseline;
        }
        self.cap = i.minimum.max(i.maximum.min(self.cap));
        self.taken = if !matches!(self.state, Recover | Returning) {
            0.
        } else if raw > 1. || self.push > 0.025 {
            (self.taken + 2000. * dt).min(self.cap - i.minimum)
        } else if hand || i.unsure {
            self.taken
        } else {
            (self.taken - 90. * dt).max(0.)
        };
        self.cap - self.taken
    }
}

/// Six model frames of 0.05 s and room for clock jitter: at 0.30 s the jitter decided about the sixth.
const UNSURE_NS: u64 = 330_000_000;

/// Source controller freshness clock advances only when model frameId changes.
#[derive(Default)]
pub struct ModelFreshness {
    pub frame: Option<u32>,
    pub time: u64,
    /// When the model was last sure of its path.
    pub sure: u64,
    pub unsure: bool,
}
impl ModelFreshness {
    pub fn update(&mut self, frame: Option<u32>, y_std: Option<f64>, now: u64) -> bool {
        if frame.is_some() && frame != self.frame {
            self.frame = frame;
            self.time = now;
        }
        let fresh = frame.is_some()
            && now >= self.time
            && now - self.time <= 150_000_000
            && y_std.is_some_and(|value| value.is_finite() && value >= 0.);
        self.unsure = y_std.is_some_and(|value| value > 0.3);
        if fresh && !self.unsure {
            self.sure = now;
        }
        fresh && now.saturating_sub(self.sure) <= UNSURE_NS
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// At 126 km/h, the wheel 4 degrees short of the command.
    #[derive(Default)]
    struct Hand {
        handover: SteeringHandover,
        now: f64,
        /// What the older rule would send.
        baseline: f64,
        /// No valid data from the car.
        lost: bool,
        model: ModelFreshness,
        y_std: f64,
        /// The model sends no new frame.
        stuck: bool,
    }
    impl Hand {
        fn feels(&mut self, force: f64, pressed: bool) -> f64 {
            self.now += 0.01;
            let frame = if self.stuck {
                self.model.frame.unwrap_or(0)
            } else {
                (self.now * 20.) as u32
            };
            let now = (self.now * 1e9) as u64;
            let valid = self.model.update(Some(frame), Some(self.y_std), now);
            self.handover.update(Input {
                mode: 3,
                now: self.now,
                baseline: self.baseline,
                minimum: 25.,
                maximum: 250.,
                driver: force,
                threshold: 250.,
                pressed,
                target_error: 4.,
                command_error: 4.,
                speed: 35.,
                wheelbase: 3.,
                steer_ratio: 14.26,
                active: true,
                valid: valid && !self.lost,
                unsure: self.model.unsure,
            })
        }
        fn holds(&mut self, cycles: usize, force: f64, pressed: bool) -> f64 {
            (0..cycles).fold(0., |_, _| self.feels(force, pressed))
        }
        fn is(&self, state: State) -> bool {
            self.handover.state == state
        }
        fn goes_up_to(mut self, cap: f64, state: State) -> Self {
            let cycles = (0..300).take_while(|_| self.feels(0., false) < cap).count();
            assert!(cycles < 300 && self.is(state), "{:?}", self.handover.state);
            self
        }
        /// Let go of a push of 0.5 s: at `cap` on the way back up.
        fn let_go(cap: f64) -> Self {
            let mut hand = Self {
                baseline: 25.,
                ..Self::default()
            };
            hand.holds(50, 400., true);
            hand.goes_up_to(cap, State::Recover)
        }
        /// The same after a push too short for the quick way back.
        fn let_go_early(cap: f64) -> Self {
            let mut hand = Self::let_go(100.);
            hand.holds(10, 400., true);
            hand.baseline = 249.;
            hand.goes_up_to(cap, State::Returning)
        }
        fn both(cap: f64) -> [Self; 2] {
            [Self::let_go(cap), Self::let_go_early(cap)]
        }
    }

    #[test]
    fn a_loose_hand_dragged_along_takes_little_and_gives_it_back() {
        for mut hand in Hand::both(200.) {
            let (state, cap) = (hand.handover.state, hand.handover.cap);
            assert_eq!(hand.holds(2, -227., false), cap, "0.02 s take nothing");
            assert!((hand.holds(3, -227., false) - (cap - 60.)).abs() < 1e-6);
            assert!(hand.is(state));
            // It comes back at once, and the recovery goes on.
            let rate = 90. + if state == State::Recover { 150. } else { 110. };
            assert!((hand.holds(20, 0., false) - (cap - 60. + 0.2 * rate)).abs() < 1e-6);
        }
    }

    #[test]
    fn a_light_hand_that_goes_on_gets_all_of_it() {
        for mut hand in Hand::both(200.) {
            let state = hand.handover.state;
            hand.baseline = 250.;
            assert_eq!(hand.holds(11, -160., false), 25.);
            assert_eq!(hand.holds(300, -160., false), 25., "while it pushes");
            // The recovery is through long before that much is back.
            assert!(hand.holds(50, 0., false) < 125.);
            assert!(hand.is(state));
        }
    }

    #[test]
    fn a_hand_that_goes_along_with_the_command_takes_nothing() {
        for mut hand in Hand::both(200.) {
            let cap = hand.handover.cap;
            assert!(hand.holds(30, 227., false) > cap + 30.);
        }
    }

    #[test]
    fn after_a_touch_the_recovery_goes_on_slower() {
        for force in [-160., 160.] {
            let [mut free, mut touched] = [Hand::let_go(100.), Hand::let_go(100.)];
            let cap = touched.feels(force, false);
            assert!((touched.holds(20, 0., false) - (cap + 30.)).abs() < 1e-6);
            assert!(free.holds(20, 0., false) > cap + 33.);
        }
    }

    #[test]
    fn a_recovery_with_a_hand_in_it_is_over_2_s_after_the_hand() {
        for mut hand in Hand::both(200.) {
            hand.baseline = 250.;
            hand.holds(60, 0., false);
            assert!(hand.is(State::Waiting), "no hand, no wait");
        }
        // Whichever way it pushed.
        for force in [-160., 160.] {
            for mut hand in Hand::both(200.) {
                let state = hand.handover.state;
                hand.baseline = 250.;
                hand.feels(force, false);
                assert_eq!(hand.holds(195, 0., false), 250.);
                assert!(hand.is(state));
                assert_eq!(hand.holds(14, -160., false), 25., "it still gets all of it");
                // It needs 2.5 s to come back. No jump after 2 s.
                assert!((hand.holds(210, 0., false) - 214.).abs() < 1e-6);
                hand.holds(50, 0., false);
                assert!(hand.is(State::Waiting));
                assert_eq!(hand.holds(30, -160., false), 250., "the older rule again");
            }
        }
    }

    /// What the hand of 12-24 read from 0.7 s after the release on (route 77 segment
    /// 254), 10 ms each. The cap was at 25 for most of it and the car left its lane.
    #[test]
    fn the_curve_of_12_24_keeps_its_force() {
        let mut hand = Hand::let_go(123.);
        let caps = [
            -191, -184, -132, -132, -102, -104, -227, -227, -196, -196, -125, -153, -186, -203,
            -203, -117, -78, -78, -79, -79, -122, -122, -88, -79, -79, -117, -210, -210, -162,
            -162, -109, -109, -162, -164, -120, -47, -36, -36, -72, -72, -54, -15, 16, -6, -6, -87,
            -97, -97, -16, -16, -23, -23, -92, -92, -86, -26, -17, -55, -90, -90, -52, -52, 9, 9,
            -26, -71, -77, -44, -12, -12, -92, -92, -114, -97, -97, -69, -99, -99, -141, -141,
            -110, -110, -99, -99, -124, -200, -140, -140, -90, -169, -240, -228, -169, -90, -90,
            -32, -142, -142, -221, -221, -36, 42, 93, 38, 38, -32, -102, -102, -71, -71, -91, -109,
            -113, -113, -103, -100, -126, -126, -94, -94, 5, 5,
        ]
        .map(|force| hand.feels(f64::from(force), false));
        // The first tugs take some of it. It is over 40 % again 0.5 s later and stays there.
        let low: Vec<usize> = (0..caps.len()).filter(|i| caps[*i] < 100.).collect();
        assert!(low.len() < 50 && low[low.len() - 1] < 60, "{low:?}");
        assert!(caps[caps.len() - 1] > 150.);
    }

    #[test]
    fn a_press_takes_all_of_it_as_fast_as_ever() {
        for mut hand in Hand::both(200.) {
            let cap = hand.handover.cap;
            assert!((hand.feels(400., true) - (cap - 20.)).abs() < 1e-6);
            assert!(hand.is(State::Blocked));
            assert_eq!(hand.holds(8, 400., true), 25.);
        }
        // It takes 0.05 s to count as a press. By then it is on its way down already.
        for mut hand in Hand::both(200.) {
            let cap = hand.handover.cap;
            assert!((hand.holds(5, 260., false) - (cap - 100.)).abs() < 1e-6);
            assert!((hand.feels(260., true) - (cap - 120.)).abs() < 1e-6);
            assert_eq!(hand.holds(3, 260., true), 25.);
            assert!(hand.is(State::Blocked));
            assert_eq!(hand.holds(19, 0., false), 25., "0.2 s without force first");
        }
    }

    #[test]
    fn a_gap_in_the_data_gives_nothing_back() {
        for mut hand in Hand::both(200.) {
            hand.baseline = 250.;
            let left = hand.holds(7, -227., false);
            hand.lost = true;
            assert_eq!(hand.feels(-227., false), left);
        }
    }

    #[test]
    fn a_model_unsure_for_a_moment_only_pauses_the_recovery() {
        for mut hand in Hand::both(100.) {
            let (state, cap) = (hand.handover.state, hand.handover.cap);
            hand.baseline = 249.;
            hand.y_std = 0.32;
            // Six frames, the next one 0.01 s late.
            for _ in 0..31 {
                assert_eq!(hand.feels(0., false), cap);
            }
            hand.y_std = 0.3;
            assert!(hand.feels(0., false) > cap && hand.is(state));
            // What a hand took stays taken too.
            let left = hand.holds(5, -227., false);
            hand.y_std = 0.32;
            assert_eq!(hand.holds(20, 0., false), left);
        }
    }

    #[test]
    fn a_recovery_does_not_end_while_the_model_is_unsure() {
        let mut hand = Hand::let_go(100.);
        hand.holds(10, 400., true);
        hand.holds(10, 0., false);
        hand.y_std = 0.32;
        assert_eq!(hand.holds(25, 0., false), 25.);
        assert!(hand.is(State::Returning), "{:?}", hand.handover.state);
        hand.baseline = 60.;
        assert_eq!(hand.holds(5, 0., false), 25., "it must not rise");
        hand.y_std = 0.;
        hand.holds(40, 0., false);
        assert!(hand.is(State::Waiting), "{:?}", hand.handover.state);
    }

    #[test]
    fn a_hand_wins_as_fast_while_the_model_is_unsure() {
        for mut hand in Hand::both(200.) {
            let cap = hand.handover.cap;
            hand.y_std = 0.32;
            assert!((hand.holds(5, -227., false) - (cap - 60.)).abs() < 1e-6);
            assert_eq!(hand.holds(7, 400., true), 25.);
            assert!(hand.is(State::Blocked));
        }
    }

    #[test]
    fn a_model_unsure_for_long_or_gone_starts_the_recovery_over() {
        let long: fn(&mut Hand) = |hand| hand.y_std = 0.32;
        let gone: fn(&mut Hand) = |hand| hand.stuck = true;
        for (lose, cycles) in [(long, 35), (gone, 21)] {
            for mut hand in Hand::both(100.) {
                hand.baseline = 249.;
                lose(&mut hand);
                hand.holds(cycles, 0., false);
                assert!(hand.is(State::Blocked));
                (hand.y_std, hand.stuck) = (0., false);
                assert_eq!(hand.holds(20, 0., false), 25.);
            }
        }
    }

    #[test]
    fn an_unsure_model_starts_no_handover_and_raises_none() {
        for (unsure_from, state) in [(3, State::Waiting), (5, State::Capture)] {
            let mut hand = Hand {
                baseline: 25.,
                ..Hand::default()
            };
            hand.holds(50, 400., true);
            hand.holds(unsure_from, 170., false);
            let cap = hand.handover.cap;
            hand.y_std = 0.32;
            assert_eq!(hand.holds(5, 170., false), cap);
            assert!(hand.is(state), "{:?}", hand.handover.state);
        }
    }

    #[test]
    fn a_release_that_is_not_certain_yet_is_called_off_as_before() {
        for (force, state) in [(205., State::Capture), (210., State::Blocked)] {
            let mut hand = Hand {
                baseline: 25.,
                ..Hand::default()
            };
            hand.holds(50, 400., true);
            hand.holds(5, 170., false);
            assert!(hand.is(State::Capture));
            hand.feels(force, false);
            assert!(hand.is(state), "{force}: {:?}", hand.handover.state);
        }
    }
}
