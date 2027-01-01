//! Final owner phases; runtime observation/geometry acquisition stays outside.
use super::{CarrotPlanner, DrivingMode, Input, TrafficState, XState};
use crate::signal::{
    prepare::{self, Geometry},
    priority::Candidate,
    start,
    transport::Context,
};
use openpilot_cereal::log_capnp::onroad_event::EventName;
use serde_json::Value;
pub(super) fn lead_in_stop_range(present: bool, distance: f64, stop: f64) -> bool {
    present && distance.is_finite() && distance > 0. && stop.is_finite() && distance - stop < 2.
}
pub struct Signals<'a> {
    pub suspended: bool,
    pub start: Context,
    pub start_observation: Option<Value>,
    pub prepare: Context,
    pub prepare_observation: Option<Value>,
    pub prepare_actuate: bool,
    pub turning: bool,
    pub geometry: &'a mut dyn Geometry,
}
pub struct StartRead {
    pub context: Context,
    pub observation: Option<Value>,
}
pub struct PrepareRead<'a> {
    pub junction_probe: Option<&'a mut prepare::Prepare>,
    pub context: Context,
    pub observation: Option<Value>,
    pub actuate: bool,
    pub turning: bool,
    pub mode_changed: bool,
    pub geometry: &'a mut dyn Geometry,
    /// `ModelVSignalDecel` inputs read with the preparation observation.
    pub course: crate::signal::course::Frame,
}
/// Acquisition occurs at the same owner phases as source, after any parameter
/// I/O and immediately before the corresponding state machine is evaluated.
pub trait SignalSource {
    fn policy(&mut self) -> Result<bool, crate::Error>;
    fn start(&mut self) -> Result<StartRead, crate::Error>;
    fn prepare(&mut self) -> Result<PrepareRead<'_>, crate::Error>;
    fn record_start(
        &mut self,
        _decision: &start::Decision,
        _speed: f64,
        _distance: f64,
    ) -> Result<(), crate::Error> {
        Ok(())
    }
    fn record_prepare(&mut self, _decision: &prepare::Decision) -> Result<(), crate::Error> {
        Ok(())
    }
}
impl SignalSource for Signals<'_> {
    fn policy(&mut self) -> Result<bool, crate::Error> {
        Ok(self.suspended)
    }
    fn start(&mut self) -> Result<StartRead, crate::Error> {
        Ok(StartRead {
            context: self.start.clone(),
            observation: self.start_observation.clone(),
        })
    }
    fn prepare(&mut self) -> Result<PrepareRead<'_>, crate::Error> {
        Ok(PrepareRead {
            junction_probe: None,
            context: self.prepare.clone(),
            observation: self.prepare_observation.clone(),
            actuate: self.prepare_actuate,
            turning: self.turning,
            mode_changed: false,
            geometry: self.geometry,
            course: crate::signal::course::Frame::default(),
        })
    }
}
struct GeometryRef<'a>(&'a mut dyn Geometry);
impl Geometry for GeometryRef<'_> {
    fn range(&mut self, bounds: [f64; 4], night: bool) -> Option<[f64; 2]> {
        self.0.range(bounds, night)
    }
    fn alignment(&mut self, candidate: &Candidate) -> Option<[f64; 2]> {
        self.0.alignment(candidate)
    }
    fn night(&self) -> bool {
        self.0.night()
    }
}
impl CarrotPlanner {
    pub(super) fn signal_policy(&mut self, input: &Input<'_>, suspended: bool) {
        if suspended != self.signal_detection_suspended {
            self.velocity_filter.clear();
            self.planned_stop.clear();
            self.stop_sign_count = 0;
            self.start_sign_count = 0;
        }
        self.signal_detection_suspended = suspended;
        if suspended
            && input.car.soft_hold_active == 0
            && matches!(
                self.x_state,
                XState::E2eStop | XState::E2eStopped | XState::E2eStopPrepare
            )
        {
            self.x_state = XState::E2eCruise;
            self.actual_stop_distance = 0.;
            self.stopping_count = 0;
        }
    }
    /// The model's red vetoes StopGo's departure behind a leaving lead. At a
    /// standstill that red only says that the planned path is short (1 km/h,
    /// 20 m), so a camera that looks now and sees no red overrules it. Every
    /// model red without a current observation still vetoes, and so does a
    /// confirmed red that no green has released yet (`start_guard`): the lead
    /// may hide the lamp. Camera red alone does not veto here, as before: it
    /// can be the lamp of another lane. The stop states and the stop line have
    /// their own veto.
    pub(crate) fn departure_red(&self) -> bool {
        self.traffic_state == TrafficState::Red
            && (!self.signal_observed
                || matches!(self.signal_observation_color, 1 | 3)
                || self.start_guard.holding())
    }

    pub(super) fn signal_start(
        &mut self,
        input: &Input<'_>,
        signals: Option<&StartRead>,
        lead_follow: bool,
        clock: &mut impl FnMut() -> f64,
    ) -> bool {
        self.signal_observation_color = 0;
        self.signal_observed = false;
        self.camera_looks = false;
        self.signal_green_active = false;
        let Some(s) = signals else {
            self.start_decision = None;
            return false;
        };
        let context = &s.context;
        // card samples the short press at 100 Hz. Consume its release once
        // on handover, never after another stop, brake or lead took priority.
        let tap = input.car.standstill_gas_tap_time;
        let mut standstill_tap_time = 0.;
        if tap.is_finite() && tap > self.last_signal_tap {
            let eligible = self.signal_stop_owned
                && self.x_state == XState::E2eStopped
                && self.soft_hold_active == 0
                && !self.carrot_stay_stop
                && !self.paddle.stop
                && !input.car.paddle_stop_active
                && !input.car.brake_pressed
                && !input.car.gas_pressed
                && !input.radar.lead_one.status
                && !input.radar.lead_two.status
                && !self.signal_detection_suspended
                && context.selfdrive_enabled
                && context.valid
                && context.drive
                && (0. ..=crate::signal::transport::SERVICE_MAX_AGE).contains(&(context.now - tap));
            // Don't decide from a frame captured before the release. Wait
            // at most one service freshness window for the next camera frame.
            let current_frame = s
                .observation
                .as_ref()
                .and_then(|o| o.get("timestamp"))
                .and_then(Value::as_f64)
                .is_some_and(|ts| ts >= tap && ts <= context.now);
            if !eligible || s.observation.is_none() {
                self.last_signal_tap = tap;
            } else if context.enabled && current_frame {
                self.last_signal_tap = tap;
                standstill_tap_time = tap;
            }
        }
        let request = start::Input {
            standstill_tap_time,
            now: context.now,
            observation: s.observation.clone(),
            enabled: context.enabled && !self.signal_detection_suspended,
            valid: context.valid,
            drive: context.drive,
            gas: input.car.gas_pressed,
            speed: input.car.v_ego,
            departure: self.traffic_state == TrafficState::Green
                || input.traffic_lead()
                || !self.stopping(),
            lead: input.traffic_lead() && input.radar.lead_one.d_rel < 15.,
            model_green: self.traffic_state == TrafficState::Green,
            turn_left: input.model.meta.desire_state.get(1).copied().unwrap_or(0.),
        };
        let color = start::observed_color(&request);
        self.signal_observed = color.is_some();
        self.signal_observation_color = color.unwrap_or(0);
        let seen = start::camera_color(context.now, s.observation.as_ref());
        self.camera_looks = seen.is_some();
        let since = |frames: u64, now: bool| if now { 0 } else { frames.saturating_add(1) };
        // Only a green: the light has changed, or the red was a tail lamp. A red beside it stays.
        self.frames_since_camera_red = if seen == Some(2) {
            u64::MAX
        } else {
            since(self.frames_since_camera_red, seen == Some(1))
        };
        let green = seen.is_some_and(|colors| colors & 2 != 0);
        if green {
            self.camera_green_frames = if self.frames_since_camera_green == 0 {
                self.camera_green_frames.saturating_add(1)
            } else {
                1
            };
        }
        self.frames_since_camera_green = since(self.frames_since_camera_green, green);
        let mut decision = self.start_guard.update_vehicle(
            &request,
            context.selfdrive_enabled
                && !self.signal_detection_suspended
                && !input.car.brake_pressed,
        );
        if lead_follow && decision.hold {
            self.start_guard.clear_unemitted_warning();
            decision = start::Decision {
                reason: "lead_follow".into(),
                ..start::Decision::default()
            };
        }
        if decision.driver_start {
            // The camera latch was retired. A model stop may still apply.
            self.signal_stop_owned = false;
        }
        if decision.green_confirmed
            && input.car.v_ego < 5. / 3.6
            && matches!(
                self.x_state,
                XState::E2eStop | XState::E2eStopped | XState::E2eCruise
            )
            && self.soft_hold_active == 0
            && !self.carrot_stay_stop
            && !(input.car.brake_pressed
                || input.car.gas_pressed
                || input.car.left_blinker
                || input.car.right_blinker)
            && self.config.traffic_light_mode == 2
            && self.driving_mode != DrivingMode::High
        {
            self.traffic_state = TrafficState::Green;
            self.signal_green_active = true;
            if decision.released
                && self.x_state == XState::E2eStopped
                && input.car.standstill
                && input.car.v_ego.abs() < 0.1
            {
                self.stopping_count = 0;
            }
        }
        if decision.warn {
            self.insert_signal_event(EventName::AudioRefuse);
        }
        if decision.arrow_began && !self.signal_lead_present {
            // Say it once: the start that may follow at once has the same sound.
            self.insert_event(EventName::TrafficSignGreen);
            self.last_arrow_time = clock();
        }
        // The inactive handover plan and its MPC input must agree about
        // ownership. The accelerator remains under the driver's control.
        let hold = decision.hold;
        self.start_decision = Some(decision);
        hold
    }
    pub(super) fn signal_prepare(&mut self, input: &Input<'_>, signals: Option<PrepareRead<'_>>) {
        let Some(s) = signals else {
            self.prepare_decision = None;
            self.prepare_control_active = false;
            self.course_frame = None;
            return;
        };
        self.course_frame = Some(s.course.clone());
        if s.mode_changed {
            self.stop_prepare.reset_mode();
        }
        let context = &s.context;
        let mut request = prepare::Input {
            now: context.now,
            observation: s.observation.clone(),
            enabled: context.enabled
                && self.driving_mode != DrivingMode::High
                && self.config.traffic_light_mode != 0,
            valid: context.valid,
            drive: context.drive,
            speed: input.car.v_ego,
            gas: input.car.gas_pressed,
            brake: input.car.brake_pressed,
            lead: crate::signal::prepare_lead_blocked(input.radar),
            turning: s.turning || input.car.left_blinker || input.car.right_blinker,
            model_stopping: matches!(self.x_state, XState::E2eStop | XState::E2eStopped),
            entry_allowed: !self.red_ignored()
                && self.mode == crate::types::PlannerMode::Acc
                && self.soft_hold_active == 0,
        };
        // This second, observation-only history consumes the same image and
        // geometry. Its only effect is to end the JC extension next cycle.
        if let Some(probe) = s.junction_probe {
            if s.mode_changed {
                probe.reset_mode();
            }
            probe.update(&request, &mut GeometryRef(s.geometry));
        }
        request.enabled &= !self.signal_detection_suspended;
        let decision = self
            .stop_prepare
            .update(&request, &mut GeometryRef(s.geometry));
        self.prepare_control_active = decision.active && s.actuate;
        if self.prepare_control_active {
            self.x_state = XState::E2eStopPrepare;
        }
        if decision.entered {
            self.insert_signal_event(EventName::TrafficSignChanged);
        }
        self.prepare_decision = Some(decision);
    }
    pub fn signal_snapshot(&self) -> Value {
        serde_json::json!({"start":self.start_guard.snapshot(),"prepare":self.stop_prepare.snapshot()})
    }
}
