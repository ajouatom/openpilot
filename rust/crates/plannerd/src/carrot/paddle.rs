//! `PaddleSignalPriority` from joongyu01/carrot-wip-dev `carrot_functions.py`.
//!
//! card publishes `vCruise` 0 while a paddle stop is active. The planner
//! latches that request, so the stop survives the hand-off to a light (card
//! then restores `vCruise`), a moving lead does not hide the light, and until
//! the model plans the stop the car eases down instead of braking at the
//! cruise limit. With the setting off nothing here acts.
use crate::{car_state::CarState, lead::Lead};
use openpilot_control_policy::math::{maximum, minimum};

/// m/s^2: the model-planned light stops after a paddle ran -0.4..-0.6.
const HINT_DECEL: f64 = 0.6;
/// m/s: the light is picked up within ~105-120 m at this speed.
const HINT_MIN_SPEED: f64 = 30. * (1. / 3.6);
/// Planner period, s.
const DT_MDL: f64 = 0.05;

#[derive(Debug)]
pub(super) struct PaddleStop {
    /// `PaddleSignalPriority` > 0. Off keeps the previous behaviour.
    pub(super) enabled: bool,
    /// The latched request: kept until standstill, a pedal, the end of the
    /// light stop, or card dropping its paddle stop (+ paddle cancel).
    pub(super) stop: bool,
    /// card still asks for the stop (no hand-off to a light yet).
    pub(super) hint: bool,
    /// Latched behind a moving lead: it is not a reason to skip the light.
    /// The MPC still keeps the lead.
    pub(super) moving_lead: bool,
    hint_speed: f64,
}

impl Default for PaddleStop {
    fn default() -> Self {
        Self {
            enabled: true,
            stop: false,
            hint: false,
            moving_lead: false,
            hint_speed: 1e3,
        }
    }
}

impl PaddleStop {
    /// Once per cycle, before the traffic state machine. `stopping` is the
    /// planner being in `e2eStop` or `e2eStopped`.
    pub(super) fn update(&mut self, cruise_kph: f64, car: &CarState, stopping: bool, lead: &Lead) {
        if self.enabled && cruise_kph == 0. && car.v_ego > 1. {
            self.stop = true;
        } else if car.v_ego < 0.3
            || car.gas_pressed
            || car.brake_pressed
            || !stopping
            || !car.paddle_stop_active
        {
            self.stop = false;
        }
        self.hint = self.stop && cruise_kph == 0.;
        self.moving_lead = self.stop && lead.status && lead.v_lead > 1.;
    }

    /// The paddle is a "red light ahead" hint, not a stop on the spot: until
    /// the model plans the stop, ease down at `HINT_DECEL` toward
    /// `HINT_MIN_SPEED` so the light comes into range. `vCruise` 0 alone
    /// braked at the cruise limit and the driver overrode it. `None` when the
    /// hint does not set the cruise speed.
    pub(super) fn hint_speed(&mut self, stopping: bool, v_ego: f64) -> Option<f64> {
        if !self.hint || stopping {
            self.hint_speed = 1e3;
            return None;
        }
        let hint = minimum(self.hint_speed, v_ego);
        self.hint_speed = maximum(hint - HINT_DECEL * DT_MDL, minimum(hint, HINT_MIN_SPEED));
        Some(self.hint_speed)
    }
}

/// The scenarios of `selfdrive/carrot/tests/test_paddle_signal_stop.py`.
#[cfg(test)]
mod tests {
    use super::super::{CarrotPlanner, Input, TrafficState, XState};
    use super::*;
    use crate::{
        model::Model,
        parameters::Parameters,
        radar::Radar,
        types::{Personality, PlannerMode},
        Error,
    };

    struct Settings {
        priority: bool,
    }
    impl Parameters for Settings {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(match key {
                "MyDrivingMode" => 3,
                "TrafficLightDetectMode" => 2,
                "PaddleSignalPriority" => i32::from(self.priority),
                _ => 0,
            })
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }

    fn planner(priority: bool) -> (CarrotPlanner, Settings) {
        let mut settings = Settings { priority };
        let mut planner = CarrotPlanner::new(&mut settings).unwrap();
        planner.paddle.enabled = priority;
        planner.engaged = true;
        (planner, settings)
    }

    struct Scene {
        car: CarState,
        model: Model,
        radar: Radar,
    }

    fn plan(first: f64, rest: f64) -> Vec<f64> {
        let mut speeds = vec![rest; 33];
        speeds[0] = first;
        speeds
    }

    /// `inputs` of `tools/signal_analysis/test_signal_assist_planner.py`: the
    /// model keeps going over `distance`. card owns the paddle stop
    /// (`paddleStopActive`) unless a test clears it.
    fn inputs(speed: f64, distance: f64) -> Scene {
        let mut model = Model::default();
        model.position.x = (0..33).map(|i| distance * f64::from(i) / 32.).collect();
        model.position.y = vec![0.; 33];
        model.velocity.x = plan(speed, 15.);
        Scene {
            car: CarState {
                v_ego: speed,
                v_ego_cluster: speed,
                v_clu_ratio: 1.,
                paddle_stop_active: true,
                ..CarState::default()
            },
            model,
            radar: Radar::default(),
        }
    }

    /// The model plans a stop at 40 m; `lead` is a lead at 30 m and its speed.
    fn red_scene(lead: Option<f64>) -> Scene {
        let mut scene = inputs(10., 40.);
        scene.model.velocity.x = plan(10., 0.);
        if let Some(v_lead) = lead {
            scene.radar.lead_one = Lead {
                status: true,
                d_rel: 30.,
                v_lead,
                ..Lead::default()
            };
        }
        scene
    }

    /// The model keeps going: no light seen yet.
    fn open_road(speed: f64) -> Scene {
        inputs(speed, 150.)
    }

    impl Scene {
        fn go(&mut self) {
            self.model.velocity.x = plan(self.car.v_ego, 15.);
        }

        fn run(
            &self,
            planner: &mut CarrotPlanner,
            settings: &mut Settings,
            cruise_kph: f64,
            frames: usize,
        ) {
            let mut input = Input {
                car: &self.car,
                model: &self.model,
                radar: &self.radar,
                personality: Personality::Standard,
                navigation: None,
                navigation_receive_time: None,
                mode_checks: true,
                lane_valid: false,
                model_ns: 0,
                radar_ns: 0,
                pose_ns: 0,
                pose_valid: false,
                yaw_rate: 0.,
            };
            for _ in 0..frames {
                // Every step is a new camera frame with a current radar observation.
                input.model_ns = planner.last_model_ns.unwrap_or(0) + 50_000_000;
                input.radar_ns = input.model_ns;
                planner
                    .update(
                        &input,
                        cruise_kph,
                        PlannerMode::Acc,
                        settings,
                        &mut || 0.,
                        &mut || 0.,
                    )
                    .unwrap();
            }
        }
    }

    #[test]
    fn paddle_takes_the_light_behind_a_moving_lead() {
        let ((mut p, mut s), scene) = (planner(true), red_scene(Some(8.)));
        scene.run(&mut p, &mut s, 0., 20);
        assert_eq!(p.traffic_state, TrafficState::Red);
        assert_eq!(p.x_state, XState::E2eStop);
    }

    #[test]
    fn without_paddle_a_moving_lead_still_wins() {
        let ((mut p, mut s), scene) = (planner(true), red_scene(Some(8.)));
        scene.run(&mut p, &mut s, 80., 20);
        assert_eq!(p.x_state, XState::Lead);
    }

    #[test]
    fn stopped_lead_is_still_followed_during_paddle() {
        let ((mut p, mut s), scene) = (planner(true), red_scene(Some(0.)));
        scene.run(&mut p, &mut s, 0., 20);
        assert_eq!(p.x_state, XState::Lead);
    }

    #[test]
    fn paddle_stop_survives_green_flicker_after_hand_off() {
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(Some(8.)));
        scene.run(&mut p, &mut s, 0., 20);
        scene.go(); // the model now says go: green
        scene.run(&mut p, &mut s, 80., 20); // card restored the set speed
        assert_eq!(p.traffic_state, TrafficState::Green);
        assert_eq!(p.x_state, XState::E2eStop);
        assert!(p.stop_distance < 300.);
    }

    #[test]
    fn gas_releases_the_paddle_stop() {
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(Some(8.)));
        scene.run(&mut p, &mut s, 0., 20);
        scene.go();
        scene.car.gas_pressed = true;
        scene.run(&mut p, &mut s, 80., 1);
        scene.car.gas_pressed = false;
        scene.run(&mut p, &mut s, 80., 20);
        assert_ne!(p.x_state, XState::E2eStop);
    }

    #[test]
    fn normal_red_stop_still_exits_on_green() {
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(None));
        scene.run(&mut p, &mut s, 80., 20);
        assert_eq!(p.x_state, XState::E2eStop);
        scene.go();
        // 40 frames, not the 20 of the Python test: this planner releases an
        // approached stop only after 1 s of green (`GREEN_RELEASE_FRAMES`).
        scene.run(&mut p, &mut s, 80., 40);
        assert_eq!(p.x_state, XState::E2eCruise);
    }

    #[test]
    fn paddle_stop_target_ignores_the_go_plan_of_a_flicker() {
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(Some(8.)));
        scene.run(&mut p, &mut s, 0., 20);
        let before = p.stop_distance;
        // green frames plan to go ~140 m
        scene.model.position.x = (0..33).map(|i| 140. * f64::from(i) / 32.).collect();
        scene.go();
        scene.run(&mut p, &mut s, 80., 5);
        assert_eq!(p.x_state, XState::E2eStop);
        assert!(p.stop_distance <= before);
    }

    #[test]
    fn paddle_stop_refines_its_line_at_speed() {
        // carrot_functions.py: a paddle stop_hold refines on every frame whose
        // model plans the stop; the slow-roll refine (< 3 m/s, red) is not it.
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(Some(8.)));
        scene.run(&mut p, &mut s, 0., 20);
        assert_eq!(p.x_state, XState::E2eStop);
        let before = p.actual_stop_distance;
        scene.model.position.x = (0..33).map(|i| 20. * f64::from(i) / 32.).collect();
        scene.run(&mut p, &mut s, 0., 1);
        // dead reckoning alone would take 0.5 m off
        assert!(p.actual_stop_distance < before - 1.);
    }

    #[test]
    fn priority_off_keeps_the_previous_lead_behaviour() {
        let ((mut p, mut s), scene) = (planner(false), red_scene(Some(8.)));
        scene.run(&mut p, &mut s, 0., 20);
        assert_eq!(p.x_state, XState::Lead);
        assert!(!p.paddle.stop);
    }

    #[test]
    fn paddle_before_the_light_is_seen_eases_down_instead_of_stopping() {
        let ((mut p, mut s), scene) = (planner(true), open_road(16.7));
        scene.run(&mut p, &mut s, 0., 20); // 1 s
        assert!(!p.stopping());
        assert!((p.cruise_speed - (16.7 - 0.6 * 20. * 0.05)).abs() < 0.05);
    }

    #[test]
    fn paddle_hint_holds_at_the_floor_until_the_light_is_seen() {
        let ((mut p, mut s), scene) = (planner(true), open_road(16.7));
        scene.run(&mut p, &mut s, 0., 400);
        assert!((p.cruise_speed - 30. / 3.6).abs() < 1e-3);
    }

    #[test]
    fn paddle_hint_below_the_floor_holds_speed() {
        let ((mut p, mut s), scene) = (planner(true), open_road(5.));
        scene.run(&mut p, &mut s, 0., 40);
        assert!((p.cruise_speed - 5.).abs() < 1e-3);
    }

    #[test]
    fn seen_light_takes_over_from_the_hint() {
        let ((mut p, mut s), scene) = (planner(true), red_scene(None));
        scene.run(&mut p, &mut s, 0., 20);
        assert_eq!(p.x_state, XState::E2eStop);
        assert_eq!(p.paddle.hint_speed, 1e3);
    }

    #[test]
    fn priority_off_keeps_the_stop_on_the_spot() {
        let ((mut p, mut s), scene) = (planner(false), open_road(16.7));
        scene.run(&mut p, &mut s, 0., 20);
        assert_eq!(p.cruise_speed, 0.);
    }

    #[test]
    fn paddle_after_gas_cancels_the_red_ignore() {
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(None));
        scene.run(&mut p, &mut s, 80., 20);
        assert_eq!(p.x_state, XState::E2eStop);
        scene.car.gas_pressed = true;
        scene.run(&mut p, &mut s, 80., 1); // gas starts the 10 s red-ignore
        scene.car.gas_pressed = false;
        scene.run(&mut p, &mut s, 80., 20);
        assert_eq!(p.x_state, XState::E2eCruise); // red still ignored without the paddle
        scene.run(&mut p, &mut s, 0., 20);
        assert_eq!(p.x_state, XState::E2eStop);
    }

    #[test]
    fn plus_paddle_cancel_releases_the_planner_latch() {
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(Some(8.)));
        scene.run(&mut p, &mut s, 0., 20);
        assert_eq!(p.x_state, XState::E2eStop);
        scene.go(); // green
        scene.car.paddle_stop_active = false; // card: the + paddle canceled the stop
        scene.run(&mut p, &mut s, 80., 20);
        assert_ne!(p.x_state, XState::E2eStop);
    }

    #[test]
    fn red_stop_keeps_its_target_through_a_go_plan_while_creeping_to_the_line() {
        // 11-09 00:00:30.8: at 2 km/h, 2 m before a red line, the night model
        // planned go and the car rolled 1.4 -> 10 km/h
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(None));
        scene.run(&mut p, &mut s, 80., 20);
        assert_eq!(p.x_state, XState::E2eStop);
        (scene.car.v_ego, scene.car.v_ego_cluster) = (2., 2.);
        scene.go();
        scene.run(&mut p, &mut s, 80., 20);
        assert_eq!(p.x_state, XState::E2eStop);
        assert!(p.stop_distance < 300.);
        (scene.car.v_ego, scene.car.v_ego_cluster) = (0., 0.);
        scene.run(&mut p, &mut s, 80., 20); // stopped at the line: the green now starts as before
        assert_eq!(p.x_state, XState::E2eCruise);
    }

    #[test]
    fn red_seen_under_gas_waits_for_release_instead_of_arming_the_red_ignore() {
        // Not a paddle rule; from the same Python test file. 11-09 00:11:29.5:
        // gas held when the red appeared armed the 10 s ignore; the driver
        // braked at -4.2 m/s2
        let ((mut p, mut s), mut scene) = (planner(true), red_scene(None));
        scene.car.gas_pressed = true;
        scene.run(&mut p, &mut s, 80., 20);
        assert_eq!(p.x_state, XState::E2eCruise);
        assert_eq!(p.traffic_starting_count, 0);
        scene.car.gas_pressed = false;
        scene.run(&mut p, &mut s, 80., 1);
        assert_eq!(p.x_state, XState::E2eStop);
    }
}
