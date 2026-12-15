use openpilot_modeld::{
    action::{self, dynamic_lat_smooth_seconds, Action, ActionInputs, PlanActionInput},
    prediction::DrivingPrediction,
};

pub struct Settings {
    pub custom_lateral_delay: f64,
    pub lateral_smooth: f64,
    pub longitudinal_delay: f64,
    pub v_ego_stopping: f64,
    pub camera_yaw_trim: f64,
    /// JetlinkJoinDriving == 1.
    pub jetlink_join_driving: bool,
}

pub struct State {
    iteration: u64,
    pub settings: Settings,
    pub lateral_delay: f64,
    pub previous_action: Action,
}

impl State {
    pub fn new(
        longitudinal_actuator_delay: f64,
        v_ego_stopping: f64,
        camera_yaw_trim: f64,
    ) -> Self {
        Self {
            iteration: 0,
            settings: Settings {
                custom_lateral_delay: 0.0,
                lateral_smooth: 0.0,
                longitudinal_delay: longitudinal_actuator_delay + 0.3,
                v_ego_stopping,
                camera_yaw_trim,
                jetlink_join_driving: false,
            },
            lateral_delay: 0.0,
            previous_action: Action::default(),
        }
    }

    pub fn begin_iteration(&mut self) -> bool {
        self.iteration = self.iteration.wrapping_add(1);
        self.iteration.is_multiple_of(100)
    }

    pub fn refresh(&mut self, mut settings: Settings) {
        // strtof accepts nonfinite values. Preserve the last usable timing
        // without blocking an independent camera or Jetlink setting change.
        if !settings.custom_lateral_delay.is_finite() {
            settings.custom_lateral_delay = self.settings.custom_lateral_delay;
        }
        if !settings.lateral_smooth.is_finite() {
            settings.lateral_smooth = self.settings.lateral_smooth;
        }
        if !settings.longitudinal_delay.is_finite() || settings.longitudinal_delay < 0.0 {
            settings.longitudinal_delay = self.settings.longitudinal_delay;
        }
        if !settings.v_ego_stopping.is_finite() || settings.v_ego_stopping < 0.0 {
            settings.v_ego_stopping = self.settings.v_ego_stopping;
        }
        if !settings.camera_yaw_trim.is_finite() {
            settings.camera_yaw_trim = self.settings.camera_yaw_trim;
        }
        self.settings = settings;
    }

    pub fn action_times(&self) -> (f64, f64) {
        (
            self.lateral_delay + 0.05 + 0.025,
            self.settings.longitudinal_delay + 0.05 + 0.025,
        )
    }

    pub fn preview_action(&self, prediction: &DrivingPrediction, velocity: f64) -> Action {
        let (lat_action_t, long_action_t) = self.action_times();
        action::from_plan(
            PlanActionInput {
                plan: &prediction.plan,
                direct_action: prediction.direct_action,
                direct_curvature: prediction.direct_curvature,
            },
            self.previous_action,
            ActionInputs {
                lat_action_t,
                long_action_t,
                v_ego: if velocity < 0.0 { 0.0 } else { velocity },
                lat_smooth_seconds: dynamic_lat_smooth_seconds(self.settings.lateral_smooth),
                v_ego_stopping: self.settings.v_ego_stopping,
            },
        )
    }

    /// Only a complete, representable action may seed the next smoothing step.
    pub fn complete_action(&mut self, action: Action, live_lateral_delay: f64) -> bool {
        let delay = if self.settings.custom_lateral_delay > 0.0 {
            self.settings.custom_lateral_delay
        } else {
            live_lateral_delay
        };
        if delay.is_finite() && delay >= 0.0 {
            self.lateral_delay = delay + dynamic_lat_smooth_seconds(self.settings.lateral_smooth);
        }
        // A finite f64 can overflow on the way to the cereal Float32 fields.
        let rounded = Action {
            desired_curvature: f64::from(action.desired_curvature as f32),
            desired_acceleration: f64::from(action.desired_acceleration as f32),
            should_stop: action.should_stop,
            desired_velocity: f64::from(action.desired_velocity as f32),
        };
        if !rounded.desired_acceleration.is_finite()
            || !rounded.desired_velocity.is_finite()
            || !rounded.desired_curvature.is_finite()
        {
            return false;
        }
        self.previous_action = rounded;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_modeld::action::{from_plan, ActionInputs, PlanActionInput};

    #[test]
    fn a_bad_action_does_not_poison_smoothing_on_following_frames() {
        let mut state = State::new(0.2, 0.5, 0.0);
        let plan = [[1.0_f32; 15]; 33];
        let predict = |previous, acceleration| {
            from_plan(
                PlanActionInput {
                    plan: &plan,
                    direct_action: Some([1.0, acceleration]),
                    direct_curvature: None,
                },
                previous,
                ActionInputs {
                    lat_action_t: 0.2,
                    long_action_t: 0.3,
                    v_ego: 10.0,
                    lat_smooth_seconds: 0.2,
                    v_ego_stopping: 0.5,
                },
            )
        };
        let first = predict(state.previous_action, 0.2);
        assert!(state.complete_action(first, 0.15));
        let old = state.previous_action;
        assert_eq!(
            old.desired_velocity,
            f64::from(first.desired_velocity as f32)
        );
        let bad = predict(old, f32::NAN);
        assert!(!state.complete_action(bad, f64::NAN));
        assert_eq!(state.previous_action.desired_velocity, old.desired_velocity);
        assert_eq!(
            state.previous_action.desired_curvature,
            old.desired_curvature
        );
        assert_eq!(state.lateral_delay, 0.15);
        let next = predict(state.previous_action, -0.1);
        assert!(state.complete_action(next, 0.1));
        assert!(state.previous_action.desired_acceleration.is_finite());
        assert_eq!(state.lateral_delay, 0.1);
    }

    #[test]
    fn float32_overflow_cannot_commit_a_partial_action() {
        let mut state = State::new(0.2, 0.5, 0.0);
        for bad in [f64::MAX, f64::NEG_INFINITY, f64::NAN] {
            let mut action = Action {
                should_stop: true,
                desired_curvature: bad,
                ..Action::default()
            };
            assert!(!state.complete_action(action, 0.1));
            action.desired_curvature = 0.0;
            action.desired_velocity = bad;
            assert!(!state.complete_action(action, 0.1));
            assert!(!state.previous_action.should_stop);
        }
    }

    #[test]
    fn bad_timing_refresh_preserves_delays_but_accepts_signed_yaw_trim() {
        let mut state = State::new(0.2, 0.5, 0.0);
        assert!(state.complete_action(Action::default(), 0.1));
        let before = state.action_times();
        state.refresh(Settings {
            custom_lateral_delay: f64::INFINITY,
            lateral_smooth: f64::NAN,
            longitudinal_delay: -0.075,
            v_ego_stopping: f64::NAN,
            camera_yaw_trim: -0.3,
            jetlink_join_driving: true,
        });
        assert!(state.complete_action(Action::default(), -0.1));
        assert_eq!(state.action_times(), before);
        assert_eq!(state.settings.v_ego_stopping, 0.5);
        assert_eq!(state.settings.camera_yaw_trim, -0.3);
        assert!(state.settings.jetlink_join_driving);
    }
}
