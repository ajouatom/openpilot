use openpilot_jetlink::runtime::{FRAME_BUDGET_NS, WARM_FRAME};
use openpilot_modeld::{action::Action, camera::FrameMeta};
use std::time::Duration;

// CD210 samples 25 desire slots at 5 Hz from a 20 Hz history.
const HISTORY_FRAMES: u16 = 100;
const STABLE_ACTIONS: u8 = 3;
const MAX_CALIBRATION_STEP_RAD: f64 = 0.005;
const MAX_ACTION_STEP: f64 = 0.5; // m/s², in both axes
const MAX_FRAME_INTERVAL_NS: u64 = 75_000_000;
const INITIAL_POLICY_ESTIMATE: Duration = Duration::from_millis(25);

#[derive(Clone, Copy)]
pub struct Frame {
    pub main: FrameMeta,
    pub extra: FrameMeta,
    pub orientation: [f64; 3],
    pub yaw_trim: f64,
}

impl Frame {
    pub fn fresh(self, now_ns: u64) -> bool {
        [self.main, self.extra].into_iter().all(|camera| {
            camera.timestamp_sof != 0
                && camera.timestamp_eof >= camera.timestamp_sof
                && now_ns >= camera.timestamp_eof
                && now_ns - camera.timestamp_sof < FRAME_BUDGET_NS
        })
    }

    fn follows(self, old: Self) -> bool {
        [(self.main, old.main), (self.extra, old.extra)]
            .into_iter()
            .all(|(new, old)| {
                new.frame_id == old.frame_id.wrapping_add(1)
                    && new.timestamp_sof > old.timestamp_sof
                    && new.timestamp_eof > old.timestamp_eof
                    && new.timestamp_sof - old.timestamp_sof < MAX_FRAME_INTERVAL_NS
            })
    }
}

#[derive(Default)]
pub struct Standby {
    last_frame: Option<Frame>,
    native_frames: u16,
    last_action: Option<Action>,
    stable_actions: u8,
    recent_overruns: u8,
    last_policy_cost: Option<Duration>,
    pub suspended: bool,
}

impl Standby {
    pub fn reset_history(&mut self) {
        self.native_frames = 0;
        self.last_action = None;
        self.stable_actions = 0;
    }

    pub fn begin_frame(
        &mut self,
        frame: Frame,
        now_ns: u64,
        prepare_only: bool,
        calibrated: bool,
    ) -> Result<(), &'static str> {
        let old = self.last_frame.replace(frame);
        let reason =
            if prepare_only || old.is_some_and(|old| !frame.follows(old)) {
                Some("camera_gap_or_frame_id")
            } else if !frame.fresh(now_ns) {
                Some("camera_age")
            } else if !calibrated
                || !frame.orientation.into_iter().all(f64::is_finite)
                || !frame.yaw_trim.is_finite()
                || old.is_some_and(|old| {
                    old.yaw_trim != frame.yaw_trim
                        || old.orientation.into_iter().zip(frame.orientation).any(
                            |(before, after)| (before - after).abs() > MAX_CALIBRATION_STEP_RAD,
                        )
                })
            {
                Some("calibration")
            } else {
                None
            };
        if let Some(reason) = reason {
            self.reset_history();
            return Err(reason);
        }
        Ok(())
    }

    pub fn room_for_policy(&self, elapsed: Duration) -> bool {
        elapsed + self.last_policy_cost.unwrap_or(INITIAL_POLICY_ESTIMATE) < WARM_FRAME
    }

    /// Record one sample per primary frame considered for extra work. A
    /// missing cost means the estimate ruled out starting the GPU policy.
    pub fn record_cost(&mut self, elapsed: Duration, policy_cost: Option<Duration>) -> bool {
        // One conservative skip expires a spike estimate. A skipped GPU
        // call breaks history but isn't a measured frame overrun.
        self.last_policy_cost = policy_cost;
        let late = elapsed >= WARM_FRAME;
        self.recent_overruns = (self.recent_overruns << 1) | u8::from(late);
        self.suspended |= self.recent_overruns.count_ones() >= 3
            || elapsed >= Duration::from_nanos(FRAME_BUDGET_NS);
        if late || policy_cost.is_none() {
            self.reset_history();
        }
        !late && policy_cost.is_some()
    }

    pub fn observe_prediction(&mut self, action: Action, speed: f64) -> Result<(), &'static str> {
        if !speed.is_finite()
            || ![
                action.desired_curvature,
                action.desired_acceleration,
                action.desired_velocity,
            ]
            .into_iter()
            .all(|value| (value as f32).is_finite())
        {
            self.reset_history();
            return Err("nonfinite_action");
        }
        let stable = self
            .last_action
            .replace(action)
            .is_some_and(|last| actions_close(last, action, speed));
        self.native_frames = self.native_frames.saturating_add(1);
        self.stable_actions = if stable {
            self.stable_actions.saturating_add(1)
        } else {
            1
        };
        if self.native_frames < HISTORY_FRAMES || self.stable_actions < STABLE_ACTIONS {
            return Err("warming_history_or_action");
        }
        Ok(())
    }
}

pub fn controls_fresh(now: f64, valid: [bool; 3], received: [f64; 3], reserve: Duration) -> bool {
    let budget = 0.25 - reserve.as_secs_f64();
    valid
        .into_iter()
        .zip(received)
        .all(|(valid, stamp)| valid && stamp > 0. && (0. ..budget).contains(&(now - stamp)))
}

pub fn actions_close(previous: Action, candidate: Action, speed: f64) -> bool {
    // A magnitude bound alone admits a left/right reversal near zero
    // and at low speeds. Do not certify one as a continuous handoff.
    let opposite = (previous.desired_curvature > 0. && candidate.desired_curvature < 0.)
        || (previous.desired_curvature < 0. && candidate.desired_curvature > 0.);
    let lateral_step = (previous.desired_curvature - candidate.desired_curvature) * speed.powi(2);
    !opposite
        && lateral_step.abs() <= MAX_ACTION_STEP
        && (previous.desired_acceleration - candidate.desired_acceleration).abs() <= MAX_ACTION_STEP
        && previous.should_stop == candidate.should_stop
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(frame_id: u32, timestamp_sof: u64) -> Frame {
        Frame {
            main: FrameMeta {
                frame_id,
                timestamp_sof,
                timestamp_eof: timestamp_sof + 5_000_000,
            },
            extra: FrameMeta {
                frame_id: frame_id.wrapping_add(10),
                timestamp_sof,
                timestamp_eof: timestamp_sof + 5_000_000,
            },
            orientation: [0.; 3],
            yaw_trim: 0.,
        }
    }

    #[test]
    fn accepts_independent_stream_ids_and_rejects_duplicates_gaps_and_stale_pairs() {
        let mut standby = Standby::default();
        for (id, sof) in [(u32::MAX, 50_000_000), (0, 100_000_000)] {
            assert_eq!(
                standby.begin_frame(frame(id, sof), sof + 5_000_000, false, true),
                Ok(())
            );
        }
        assert_eq!(
            standby.begin_frame(frame(0, 150_000_000), 155_000_000, false, true),
            Err("camera_gap_or_frame_id")
        );
        assert_eq!(
            standby.begin_frame(frame(1, 200_000_000), 350_000_000, false, true),
            Err("camera_age")
        );
        assert_eq!(
            standby.begin_frame(frame(2, 250_000_000), 255_000_000, true, true),
            Err("camera_gap_or_frame_id")
        );
        let mut changed = frame(3, 300_000_000);
        changed.yaw_trim = 1.;
        assert_eq!(
            standby.begin_frame(changed, 305_000_000, false, true),
            Err("calibration")
        );
        assert!(!frame(4, 350_000_000).fresh(354_999_999));
    }

    #[test]
    fn full_native_history_and_three_stable_actions_are_required_again_after_a_skip() {
        let mut standby = Standby::default();
        let quiet = Action::default();
        for _ in 1..HISTORY_FRAMES {
            assert!(standby.observe_prediction(quiet, 20.).is_err());
        }
        assert!(standby.observe_prediction(quiet, 20.).is_ok());
        let brake = Action {
            desired_acceleration: -1.,
            ..quiet
        };
        assert!(!actions_close(brake, quiet, 20.));
        assert!(standby.observe_prediction(brake, 20.).is_err());
        assert!(standby.observe_prediction(brake, 20.).is_err());
        assert!(standby.observe_prediction(brake, 20.).is_ok());
        let nonfinite = Action {
            desired_curvature: f64::NAN,
            ..quiet
        };
        assert_eq!(
            standby.observe_prediction(nonfinite, 20.),
            Err("nonfinite_action")
        );
        assert!(standby.observe_prediction(quiet, 20.).is_err());
        standby.reset_history();
        assert_eq!(standby.native_frames, 0);
    }

    #[test]
    fn opposite_turn_is_not_continuous_even_at_low_speed_or_small_curvature() {
        for c in [-0.01, -1e-9, 1e-9, 0.01] {
            let last = Action {
                desired_curvature: c,
                ..Action::default()
            };
            let reversed = Action {
                desired_curvature: -c,
                ..last
            };
            assert!(!actions_close(last, reversed, 2.));
            assert!(actions_close(last, last, 2.));
        }
    }

    #[test]
    fn a_conservative_skip_expires_the_spike_without_faking_a_gpu_overrun() {
        let mut state = Standby::default();
        let ms = Duration::from_millis;
        assert!(state.record_cost(ms(49), Some(ms(44))));
        assert!(!state.room_for_policy(ms(6)));
        assert!(!state.record_cost(ms(6), None));
        assert!(state.room_for_policy(ms(6)));
        for _ in 0..8 {
            assert!(!state.record_cost(ms(26), None));
        }
        assert!(!state.suspended);
        assert!(state.room_for_policy(ms(6)));
    }

    #[test]
    fn reserve_control_freshness_before_committing_a_handoff() {
        let valid = [true; 3];
        let old = [9.79, 9.99, 9.99];
        assert!(!controls_fresh(10., valid, old, WARM_FRAME));
        assert!(controls_fresh(10., valid, old, Duration::ZERO));
        assert!(!controls_fresh(10.05, valid, old, Duration::ZERO));
        assert!(controls_fresh(10., valid, [9.81; 3], WARM_FRAME));
        assert!(!controls_fresh(10., valid, [10.001; 3], WARM_FRAME));
        assert!(!controls_fresh(
            10.,
            [false, true, true],
            [9.81; 3],
            WARM_FRAME
        ));
    }

    #[test]
    fn repeated_overruns_and_any_hard_overrun_disable_standby() {
        let mut standby = Standby::default();
        for slow in [true, false, true, false, true] {
            let elapsed = Duration::from_millis(if slow { 50 } else { 49 });
            assert_eq!(standby.record_cost(elapsed, Some(elapsed)), !slow);
        }
        assert!(standby.suspended);
        let mut standby = Standby::default();
        assert!(!standby.record_cost(Duration::from_nanos(FRAME_BUDGET_NS), None));
        assert!(standby.suspended);
    }

    #[test]
    fn avoids_starting_policy_without_room_for_its_last_observed_cost() {
        let mut standby = Standby::default();
        assert!(standby.room_for_policy(Duration::from_millis(24)));
        assert!(!standby.room_for_policy(Duration::from_millis(25)));
        assert!(standby.record_cost(Duration::from_millis(45), Some(Duration::from_millis(35))));
        assert!(!standby.room_for_policy(Duration::from_millis(15)));
        assert!(standby.room_for_policy(Duration::from_millis(14)));
    }
}
