//! Final carrot-wip DM2 policy, source e8e152dbcfd9574a1791ed12026d1880e87689b3 (dm2.py).
use crate::{events::EventInput, AlertLevel, DriverMonitoring, Input, InputError, Policy, DT_DMON};

pub struct DriverMonitoring2 {
    pub monitor: DriverMonitoring,
    pub experimental: bool,
    pub context_strict: bool,
    pub camera_available: bool,
    pub wheel_factor: f64,
    pub vision_factor: f64,
    pub forward_score: f64,
    pub forward_recovery: bool,
    pub input_credit_seconds: f64,
    pub now: f64,
    forward_frames: u32,
    last_input_event: f64,
    grace_started: f64,
    grace_expired: bool,
    input_received: bool,
    timing_crossed_terminal: bool,
    parked_since: Option<f64>,
    parked_last_check: Option<f64>,
    parked_reset_done: bool,
}
impl DriverMonitoring2 {
    pub fn new(rhd: bool, always_on: bool, experimental: bool) -> Self {
        Self {
            monitor: DriverMonitoring::new(rhd, always_on, false),
            experimental,
            context_strict: false,
            camera_available: true,
            wheel_factor: 1.,
            vision_factor: 1.,
            forward_score: 0.,
            forward_recovery: false,
            input_credit_seconds: 0.,
            now: 0.,
            forward_frames: 0,
            last_input_event: f64::NEG_INFINITY,
            grace_started: f64::NEG_INFINITY,
            grace_expired: true,
            input_received: false,
            timing_crossed_terminal: false,
            parked_since: None,
            parked_last_check: None,
            parked_reset_done: false,
        }
    }
    pub fn experimental_active(&self) -> bool {
        self.experimental && !self.context_strict
    }
    pub fn set_experimental(&mut self, experimental: bool) {
        if self.experimental != experimental {
            self.experimental = experimental;
            self.clear_grace();
        }
    }
    fn clear_grace(&mut self) {
        self.grace_started = f64::NEG_INFINITY;
        self.grace_expired = true;
        self.forward_frames = 0;
        self.forward_recovery = false;
    }
    pub fn configure_context(&mut self, now: f64, camera: bool, strict: bool, clear: bool) {
        self.now = now;
        self.input_credit_seconds = 0.;
        self.input_received = false;
        if strict && !self.context_strict {
            self.clear_grace();
        }
        self.context_strict = strict;
        let experimental = self.experimental_active();
        let empty = experimental && clear;
        let wheel_base = if experimental || !camera {
            [15., 30., 45.]
        } else {
            [5., 15., 25.]
        };
        let wheel_factor = if empty { 2. } else { 1. };
        let vision_factor = if experimental {
            if empty {
                4.
            } else {
                2.
            }
        } else {
            1.
        };
        let mut desired = [
            [5. * vision_factor, 8. * vision_factor, 13. * vision_factor],
            wheel_base.map(|v| v * wheel_factor),
        ];
        let source_changed = camera != self.camera_available;
        let old_kind = usize::from(self.monitor.active_policy == Policy::Wheeltouch);
        let old_budget = self.monitor.timeouts[old_kind][2];
        let changed = source_changed || desired != self.monitor.timeouts;
        self.camera_available = camera;
        self.monitor.relax_pose = camera && experimental;
        self.monitor.experimental_phone = experimental;
        if source_changed {
            self.forward_score = 0.;
            self.forward_frames = 0;
            self.monitor.active_policy = if camera {
                Policy::Vision
            } else {
                Policy::Wheeltouch
            };
        }
        let kind = usize::from(self.monitor.active_policy == Policy::Wheeltouch);
        if !source_changed
            && matches!(
                self.monitor.alert_level,
                AlertLevel::Two | AlertLevel::Three
            )
            && desired[kind][2] > old_budget
        {
            desired[kind] = self.monitor.timeouts[kind];
        }
        self.monitor.timeouts = desired;
        self.wheel_factor = desired[1][2] / wheel_base[2];
        self.vision_factor = desired[0][2] / 13.;
        if now - self.grace_started >= desired[1][2]
            || (source_changed
                && matches!(
                    self.monitor.alert_level,
                    AlertLevel::Two | AlertLevel::Three
                ))
        {
            self.grace_expired = true;
        }
        if changed {
            let [first, second, budget] = desired[kind];
            let previous = self.monitor.awareness;
            if !source_changed && previous > 0. {
                self.monitor.awareness = 1. - (1. - previous) * old_budget / budget;
                // A limit that got shorter still sounds level two first, within the earlier limit.
                if budget < old_budget && self.monitor.alert_level != AlertLevel::Two {
                    self.monitor.awareness = self
                        .monitor
                        .awareness
                        .max((previous * old_budget).min(2.) / budget);
                }
            }
            self.monitor.threshold_alert_1 = 1. - first / budget;
            self.monitor.threshold_alert_2 = 1. - second / budget;
            self.monitor.step_change = DT_DMON / budget;
            if self.monitor.alert_level == AlertLevel::Two {
                self.monitor.awareness = self.monitor.awareness.min(self.monitor.threshold_alert_2);
            }
            if self.monitor.alert_level == AlertLevel::Three {
                self.monitor.awareness = self.monitor.awareness.min(0.);
            }
            self.timing_crossed_terminal |= previous > 0. && self.monitor.awareness <= 0.;
            self.monitor.last_vision_awareness = self.monitor.awareness;
            self.monitor.last_wheeltouch_awareness = self.monitor.awareness;
        }
    }
    pub fn interaction_grace_remaining(&self) -> f64 {
        if !self.experimental_active()
            || !self.camera_available
            || self.grace_expired
            || self.monitor.alert_level == AlertLevel::Three
            || self.monitor.too_distracted
        {
            0.
        } else {
            (self.monitor.timeouts[1][2] - (self.now - self.grace_started)).max(0.)
        }
    }
    fn response_reset(&mut self) -> bool {
        if self.monitor.alert_level == AlertLevel::Three || self.monitor.too_distracted {
            return false;
        }
        self.monitor.reset_awareness();
        self.monitor.alert_level = AlertLevel::None;
        self.timing_crossed_terminal = false;
        true
    }
    pub fn record_interaction(&mut self, event_time: f64) {
        if !(event_time > self.last_input_event && (0. ..0.25).contains(&(self.now - event_time))) {
            return;
        }
        self.last_input_event = event_time;
        if self.camera_available && !self.experimental_active() {
            return;
        }
        let previous = self.monitor.awareness;
        if self.response_reset() {
            self.input_received = true;
            let kind = usize::from(self.monitor.active_policy == Policy::Wheeltouch);
            self.input_credit_seconds = (1. - previous).max(0.) * self.monitor.timeouts[kind][2];
            if self.experimental_active() {
                self.grace_started = event_time;
                self.grace_expired = false;
            }
        }
    }
    pub fn run_step(&mut self, input: &Input) -> Result<(), InputError> {
        // Base camera state/filter logic is shared; event processing is overridden below.
        let demo_input;
        let input = if input.demo {
            demo_input = Input {
                driver: input.driver.clone(),
                car_speed: 30.,
                demo: true,
                ..Input::default()
            };
            &demo_input
        } else {
            input
        };
        self.monitor.update_camera(input)?;
        let driver = if self.monitor.wheel_on_right {
            &input.driver.right
        } else {
            &input.driver.left
        };
        let pose = &self.monitor.pose;
        let pitch = if pose.calibrated {
            pose.pitch_offsetter
                .filtered_stat
                .mean
                .clamp(-0.0881, 0.124)
        } else {
            0.011
        };
        let yaw = if pose.calibrated {
            pose.yaw_offsetter.filtered_stat.mean.clamp(-0.0246, 0.289)
        } else {
            0.075
        };
        // Work-PDA trial levels drop the phone term: a PDA scores as a phone.
        let phone_prob = if self.monitor.pda_test_mode >= 1 {
            0.
        } else {
            driver.phone_prob
        };
        self.forward_score = [
            driver.face_prob,
            driver.left_eye_prob,
            driver.right_eye_prob,
            1. - driver.left_blink_prob,
            1. - driver.right_blink_prob,
            1. - driver.sleep_prob,
            1. - phone_prob,
            1. - driver.sunglasses_prob,
            1. - (pose.pitch - pitch).abs() / 1.5,
            1. - (pose.yaw - yaw).abs() / 1.5,
        ]
        .into_iter()
        .fold(1., f64::min)
        .max(0.);
        let confident = self.experimental_active()
            && self.forward_score >= 0.9
            && pose.low_std
            && !self.monitor.driver_distracted;
        self.forward_frames = if confident {
            (self.forward_frames + 1).min(40)
        } else {
            0
        };
        self.update_events(input.into());
        Ok(())
    }
    fn update_events(&mut self, mut input: EventInput) {
        self.forward_recovery = false;
        let custom = self.camera_available && self.experimental_active();
        let grace = custom && self.interaction_grace_remaining() > 0.;
        if custom {
            input.interacting = self.input_received;
            if self.forward_frames >= 40 {
                self.forward_recovery = self.response_reset();
            }
            if grace {
                self.response_reset();
            }
        }
        let previous = self.monitor.alert_3_cnt;
        self.monitor.update_events(input);
        if grace {
            self.response_reset();
        }
        if self.timing_crossed_terminal
            && self.monitor.alert_level == AlertLevel::Three
            && self.monitor.alert_3_cnt == previous
        {
            self.monitor.alert_3_cnt += 1;
            self.monitor.cnt_since_alert_3 = 0;
        }
        self.timing_crossed_terminal = false;
        if !input.enabled && !self.monitor.always_on {
            self.grace_started = f64::NEG_INFINITY;
        }
    }
    pub fn run_without_camera(
        &mut self,
        response: bool,
        enabled: bool,
        lowspeed: bool,
        wrong_gear: bool,
    ) {
        self.monitor.face_detected = false;
        self.monitor.driver_distracted = false;
        self.monitor.is_model_uncertain = true;
        self.forward_recovery = false;
        self.monitor.set_policy(Policy::Wheeltouch);
        if response {
            self.response_reset();
        }
        self.update_events(EventInput {
            interacting: response,
            enabled,
            low_speed: lowspeed,
            wrong_gear,
        });
    }
    pub fn update_parked_reset(&mut self, now: f64, eligible: bool) -> bool {
        let continuous = self
            .parked_last_check
            .is_some_and(|last| (0. ..=0.25).contains(&(now - last)));
        self.parked_last_check = Some(now);
        if !eligible || !continuous {
            self.parked_since = None;
            self.parked_reset_done = false;
        }
        if !eligible {
            return false;
        }
        let since = *self.parked_since.get_or_insert(now);
        if self.parked_reset_done || now - since < 1. {
            return false;
        }
        self.parked_reset_done = true;
        self.monitor.too_distracted = false;
        self.monitor.alert_3_cnt = 0;
        self.monitor.cnt_since_alert_3 = 0;
        self.monitor.no_response_cnt = 0;
        self.monitor.lockout_time = 0;
        self.monitor.reset_awareness();
        self.monitor.alert_level = AlertLevel::None;
        self.timing_crossed_terminal = false;
        self.clear_grace();
        self.input_received = false;
        self.input_credit_seconds = 0.;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ordinary_camera_events_follow_the_base_policy() {
        let mut base = DriverMonitoring::new(false, false, false);
        let mut dm = DriverMonitoring2::new(false, false, false);
        let mut input = Input::default();
        for frame in 0..60 {
            input.steering_pressed = frame == 15;
            input.gas_pressed = frame == 30;
            input.enabled = frame != 45;
            input.demo = frame >= 50;
            base.run_step(&input).unwrap();
            dm.run_step(&input).unwrap();
            assert_eq!(dm.monitor.driver_interacting, base.driver_interacting);
            assert_eq!(dm.monitor.alert_level, base.alert_level);
            assert_eq!(dm.monitor.awareness, base.awareness);
        }
    }

    #[test]
    fn a_shorter_limit_sounds_level_two_before_level_three() {
        // (empty road before, seconds used, level then, frames of level two after)
        for (empty, used, before, two) in [
            (false, 14.5, AlertLevel::One, 40), // 26 to 13 s, drive 7a segment 144
            (true, 18., AlertLevel::None, 40),  // 52 to 13 s
            (true, 30., AlertLevel::One, 40),
            (false, 12., AlertLevel::One, 40), // 1 s left, 20 frames without the rule
            (false, 9., AlertLevel::None, 80), // 4 s left: as before
            (false, 17., AlertLevel::Two, 0),  // level two already sounds: as before
            (false, 25., AlertLevel::Two, 0),
        ] {
            let mut dm = DriverMonitoring2::new(false, false, true);
            let mut now = 1.;
            let mut step = |dm: &mut DriverMonitoring2, strict| {
                now += DT_DMON;
                dm.configure_context(now, true, strict, empty && !strict);
                dm.monitor.face_detected = true;
                dm.monitor.driver_distracted = true;
                dm.monitor.driver_distraction_filter = 1.;
                dm.update_events(EventInput {
                    enabled: true,
                    wrong_gear: false,
                    low_speed: false,
                    interacting: false,
                });
                dm.monitor.alert_level
            };
            for _ in 0..(used / DT_DMON) as u32 {
                step(&mut dm, false);
            }
            assert_eq!(dm.monitor.alert_level, before, "{used}");
            let mut frames: i32 = 0;
            while step(&mut dm, true) != AlertLevel::Three {
                assert_eq!(dm.monitor.alert_level, AlertLevel::Two, "{used}");
                frames += 1;
            }
            assert!(frames.abs_diff(two) <= 1, "{used}: {frames}");
            assert_eq!(dm.monitor.alert_3_cnt, 1, "{used}");
        }
    }

    #[test]
    fn no_camera_events_keep_the_response_and_low_speed_exemption() {
        let mut dm = DriverMonitoring2::new(false, false, false);
        dm.configure_context(1., false, false, false);
        dm.run_without_camera(true, true, false, false);
        assert!(dm.monitor.driver_interacting);
        dm.monitor.awareness = dm.monitor.threshold_alert_1;
        let before = dm.monitor.awareness;
        dm.run_without_camera(false, true, true, false);
        assert!(!dm.monitor.driver_interacting);
        assert!(dm.monitor.awareness >= before);
    }
}
