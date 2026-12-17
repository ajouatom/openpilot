use crate::inputs::Inputs;
use openpilot_cereal::log_capnp::{jetlink_frame_status::Source, selfdrive_state::OpenpilotState};

#[derive(Default)]
enum State {
    #[default]
    Normal,
    AwaitingDisengagement,
    AwaitingEngagement,
}

#[derive(Default)]
pub(crate) struct Handoff {
    state: State,
    previous_source: Option<Source>,
    last_steering: Option<(Source, u64, SteeringSample)>,
    corner: Option<Corner>,
}

/// Compare each stage of a steering command, including the final actuator
/// request. Actuator direction is compared in its own units, never inferred
/// from the sign of a model curvature.
#[derive(Clone, Copy, Default)]
pub(crate) struct SteeringSample {
    pub model: f64,
    pub aim: f64,
    pub desired: f64,
    pub command: f64,
    pub measured: f64,
    pub actuator: f64,
}

impl SteeringSample {
    fn path(self) -> [f64; 4] {
        [self.model, self.aim, self.desired, self.command]
    }
    fn finite(self) -> bool {
        self.path().into_iter().all(f64::is_finite)
            && self.measured.is_finite()
            && self.actuator.is_finite()
    }
}

struct Corner {
    before: SteeringSample,
    start: u64,
    last: u64,
    straight_frames: u8,
}

fn opposite(a: f64, b: f64) -> bool {
    (a < 0. && b > 0.) || (a > 0. && b < 0.)
}

impl Corner {
    // A zero command or repeated 100 Hz control tick cannot clear the
    // direction of the last accepted frame. Never replay its torque.
    fn accepts(&mut self, current: SteeringSample, speed: f64, time: u64) -> bool {
        if !current.finite() || !self.before.finite() || !speed.is_finite() || time < self.last {
            return false;
        }
        let scale = speed.abs().max(5.).powi(2);
        let turning = |k: f64| k.abs() * scale > 0.1;
        let previous = self.before;
        for value in current.path() {
            if previous.path().into_iter().any(|old| opposite(old, value))
                || (turning(previous.measured) && opposite(previous.measured, value))
                || (turning(current.measured) && opposite(current.measured, value))
            {
                return false;
            }
        }
        // Keep actuator polarity until the same straight-road evidence that
        // clears the path guard. The USB deadline says nothing about a curve.
        if opposite(previous.actuator, current.actuator) {
            return false;
        }
        if previous.actuator == 0. {
            self.before.actuator = current.actuator;
        }
        if time != self.last {
            self.last = time;
            if !turning(current.measured) && !current.path().into_iter().any(turning) {
                self.straight_frames = self.straight_frames.saturating_add(1);
            } else {
                self.straight_frames = 0;
            }
        }
        true
    }
}

fn normal_engagement(input: &Inputs) -> bool {
    let drive = &input.selfdrive;
    drive.current && drive.enabled && drive.active && drive.state == Some(OpenpilotState::Enabled)
}

fn handoff_inputs_ready(input: &Inputs) -> bool {
    let car = &input.car;
    input.model_checks
        && input.model_fresh
        && input.model.desired_curvature.is_finite()
        && !input.model.jetlink_latched
        && input.startup.services.boundary.ready()
        && input.startup_inputs().ready()
        && input.selfdrive.fresh
        && !input.override_long
        && !input.vehicle_fault
        && car.driving_gear
        && car.can_valid
        && !car.can_timeout
        && !car.brake
        && !car.gas
        && !car.parking_brake
        && !car.brake_hold
        && !car.steering_pressed
}

impl Handoff {
    pub(crate) fn blocked(&self) -> bool {
        matches!(self.state, State::AwaitingDisengagement)
    }

    pub(crate) fn limit(&mut self, input: &Inputs, permitted: bool, rearm_allowed: bool) -> bool {
        let model = &input.model;
        let source = model.source;
        // controlsd starts with Model::default() until the first modelV2
        // update. Withhold steering without latching a false Jetlink loss.
        if source.is_none()
            && self.previous_source.is_none()
            && !input.startup.services.model.seen
            && !model.jetlink_lost
            && !model.jetlink_latched
            && matches!(self.state, State::Normal)
        {
            return false;
        }
        // This protocol cannot attest a same-frame standby prediction.
        // Only a healthy, planned bench transition may keep steering.
        let was_external = self.previous_source == Some(Source::Jetlink);
        let left_jetlink = was_external && source != Some(Source::Jetlink);
        self.previous_source = source;
        // Normal rolling-mean benching keeps the peer available for probes.
        // It is not evidence of an active loss or a verified fast handoff.
        let planned = source == Some(Source::Native)
            && model.preparing_with_peer
            && input.model_checks
            && input.model_fresh
            && !input.inhibit_handoff
            && (!permitted || (normal_engagement(input) && handoff_inputs_ready(input)));
        let loss = model.jetlink_latched
            || model.jetlink_lost
            || source.is_none()
            || (self.corner.is_some()
                && (!input.model_checks || !input.model_fresh || input.inhibit_handoff))
            || (left_jetlink && !planned)
            || (source == Some(Source::Jetlink)
                && (!input.model_checks
                    || !input.model_fresh
                    || !model.jetlink_validated
                    || !model.desired_curvature.is_finite()));
        if matches!(self.state, State::Normal) && !loss {
            return permitted;
        }

        let drive = &input.selfdrive;
        let safe = handoff_inputs_ready(input) && !input.inhibit_handoff;
        let engaged = safe && normal_engagement(input);
        let healthy_source = match source {
            Some(Source::Native) => true,
            Some(Source::Jetlink) => model.jetlink_validated,
            None => false,
        };

        match self.state {
            State::Normal => self.state = State::AwaitingDisengagement,
            State::AwaitingDisengagement | State::AwaitingEngagement => {
                // The state machine can enter Enabled from Disabled (possibly through
                // PreEnabled) only after it accepts an Enable event. A return from
                // SoftDisabling or a stale state becoming current cannot rearm us.
                use OpenpilotState::{Disabled, Enabled, PreEnabled};
                match (drive.current && drive.fresh, drive.state) {
                    (true, Some(Disabled)) if !drive.enabled && !drive.active => {
                        self.state = State::AwaitingEngagement;
                    }
                    (true, Some(PreEnabled))
                        if matches!(self.state, State::AwaitingEngagement)
                            && !loss
                            && drive.enabled
                            && !drive.active => {}
                    (true, Some(Enabled))
                        if matches!(self.state, State::AwaitingEngagement)
                            && !loss
                            && healthy_source
                            && rearm_allowed
                            && engaged =>
                    {
                        self.state = State::Normal;
                        return permitted;
                    }
                    _ => self.state = State::AwaitingDisengagement,
                }
            }
        }
        false
    }

    pub(crate) fn accept_steering(&mut self, input: &Inputs, sample: SteeringSample) -> bool {
        let Some(source) = input.model.source else {
            self.state = State::AwaitingDisengagement;
            return false;
        };
        if let Some((previous, time, before)) = self.last_steering {
            if previous != source {
                // Warm joins can also change direction. A rapid rejoin must
                // keep the pre-exit reference even if the interim command is zero.
                if input.model_time <= time {
                    self.state = State::AwaitingDisengagement;
                    return false;
                }
                let corner = self.corner.get_or_insert(Corner {
                    before,
                    start: input.model_time,
                    last: input.model_time,
                    straight_frames: 0,
                });
                corner.start = input.model_time;
                corner.straight_frames = 0;
            }
        }
        if let Some(corner) = &mut self.corner {
            if !corner.accepts(sample, input.car.speed, input.model_time) {
                self.state = State::AwaitingDisengagement;
                return false;
            }
            if input.model_time - corner.start >= 500_000_000 && corner.straight_frames >= 3 {
                self.corner = None;
            }
        }
        self.last_steering = Some((source, input.model_time, sample));
        true
    }

    pub(crate) fn record(&mut self, lateral: bool) {
        if !lateral {
            self.last_steering = None;
            self.corner = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_control_policy::lateral_readiness::{Service, Services};

    fn active_model() -> Inputs {
        let mut input = Inputs::default();
        let ready = Service {
            seen: true,
            valid: true,
            alive: true,
            checks: true,
        };
        input.startup.services = Services {
            boundary: ready,
            model: ready,
            live: ready,
            pose: ready,
            selfdrive: ready,
            events: ready,
            lane: ready,
        };
        input.startup.pose = [true; 3];
        input.live = crate::inputs::LiveParameters {
            stiffness: 1.,
            ratio: 15.,
            valid: true,
            sensor_valid: true,
            posenet_valid: true,
            ..Default::default()
        };
        input.car.can_valid = true;
        input.car.driving_gear = true;
        input.car.lat_enabled = true;
        input.selfdrive.current = true;
        input.selfdrive.fresh = true;
        selfdrive(&mut input, OpenpilotState::Enabled);
        input.model.source = Some(Source::Jetlink);

        input.model.jetlink_validated = true;
        input.model_checks = true;
        input.model_fresh = true;
        input.model_time = 1_000_000_000;
        input
    }

    fn selfdrive(input: &mut Inputs, state: OpenpilotState) {
        input.selfdrive.state = Some(state);
        input.selfdrive.enabled = state != OpenpilotState::Disabled;
        input.selfdrive.active = input.selfdrive.enabled && state != OpenpilotState::PreEnabled;
        input.selfdrive.soft_disabling = state == OpenpilotState::SoftDisabling;
    }

    fn step(handoff: &mut Handoff, input: &Inputs, permitted: bool) -> bool {
        let lateral = handoff.limit(input, permitted, true);
        handoff.record(lateral);
        lateral
    }

    fn planned_exit(input: &mut Inputs) {
        input.model.source = Some(Source::Native);
        input.model.preparing_with_peer = true;
        input.model_time += 50_000_000;
    }

    #[test]
    fn unexpected_exit_requires_fresh_disengagement_and_reengagement() {
        for lost in [false, true] {
            let mut input = active_model();
            let mut h = Handoff::default();
            assert!(step(&mut h, &input, true));
            input.model.source = Some(Source::Native);
            input.model.jetlink_lost = lost;
            assert!(!step(&mut h, &input, true));
            assert!(h.blocked());
            input.model.jetlink_lost = false;
            assert!(!step(&mut h, &input, true));
            selfdrive(&mut input, OpenpilotState::Disabled);
            input.selfdrive.fresh = false;
            assert!(!step(&mut h, &input, true));
            assert!(h.blocked());
            input.selfdrive.fresh = true;
            assert!(!step(&mut h, &input, true));
            assert!(!h.blocked());
            selfdrive(&mut input, OpenpilotState::Enabled);
            assert!(step(&mut h, &input, true));
        }
    }

    #[test]
    fn stale_or_unvalidated_peer_cannot_steer() {
        for stale in [false, true] {
            let mut input = active_model();
            input.model_fresh = !stale;
            input.model.jetlink_validated = stale;
            assert!(!step(&mut Handoff::default(), &input, true));
        }
    }

    fn curve(k: f64) -> SteeringSample {
        SteeringSample {
            model: k,
            aim: k,
            desired: k,
            command: k,
            measured: k,
            actuator: -10. * k,
        }
    }

    fn frame(handoff: &mut Handoff, input: &Inputs, sample: SteeringSample) -> bool {
        let lateral = handoff.limit(input, true, true) && handoff.accept_steering(input, sample);
        handoff.record(lateral);
        lateral
    }

    #[test]
    fn startup_before_first_model_does_not_require_a_jetlink_rearm() {
        let mut h = Handoff::default();
        let mut input = Inputs::default();
        for _ in 0..3 {
            assert!(!step(&mut h, &input, false));
            assert!(!h.blocked());
        }
        input.startup.services.model.seen = true;
        input.model.source = Some(Source::Native);
        assert!(h.limit(&input, true, false));
        assert!(h.accept_steering(&input, curve(0.002)));
        input.model.source = None;
        assert!(!step(&mut h, &input, true));
        assert!(h.blocked());
    }

    #[test]
    fn native_only_never_changes_ordinary_lateral_permission() {
        let mut h = Handoff::default();
        let mut input = Inputs::default();
        input.model.source = Some(Source::Native);
        for permitted in [true, true, false, true] {
            assert_eq!(h.limit(&input, permitted, false), permitted);
            if permitted {
                assert!(h.accept_steering(&input, curve(0.002)));
                assert!(h.accept_steering(&input, curve(-0.002)));
            }
            h.record(permitted);
            assert!(!h.blocked());
        }
    }

    #[test]
    fn planned_exit_requires_current_unobstructed_steering_inputs() {
        for fault in 0..5 {
            let mut h = Handoff::default();
            let mut input = active_model();
            assert!(frame(&mut h, &input, curve(0.002)));
            planned_exit(&mut input);
            match fault {
                0 => input.selfdrive.fresh = false,
                1 => input.car.steering_pressed = true,
                2 => input.startup.pose[0] = false,
                3 => input.car.brake = true,
                _ => selfdrive(&mut input, OpenpilotState::SoftDisabling),
            }
            assert!(!frame(&mut h, &input, curve(0.002)));
            assert!(h.blocked());
        }
    }

    #[test]
    fn warm_join_and_rejoin_reject_reversal_or_reused_timestamp() {
        for rejoin in [false, true] {
            for stale in [false, true] {
                let mut h = Handoff::default();
                let mut input = active_model();
                if rejoin {
                    assert!(frame(&mut h, &input, curve(0.003)));
                }
                planned_exit(&mut input);
                assert!(frame(
                    &mut h,
                    &input,
                    curve(if rejoin { 0. } else { 0.003 })
                ));
                input.model.source = Some(Source::Jetlink);
                if !stale {
                    input.model_time += 50_000_000;
                }
                assert!(!frame(
                    &mut h,
                    &input,
                    curve(if stale { 0.003 } else { -0.003 })
                ));
                assert!(h.blocked());
            }
        }
    }

    #[test]
    fn corner_rejects_reversal_at_each_stage_including_after_zero_and_mpc_update() {
        for k in [-0.003, 0.003] {
            let ok = curve(k);
            for opposite in [
                SteeringSample {
                    model: -k * 1e-9,
                    ..ok
                },
                SteeringSample { aim: -k, ..ok },
                SteeringSample { desired: -k, ..ok },
                SteeringSample { command: -k, ..ok },
                SteeringSample {
                    actuator: -ok.actuator,
                    ..ok
                },
                SteeringSample { measured: -k, ..ok },
                SteeringSample {
                    measured: f64::NAN,
                    ..ok
                },
            ] {
                let mut input = active_model();
                input.car.speed = 20.;
                let mut handoff = Handoff::default();
                assert!(frame(&mut handoff, &input, ok));
                planned_exit(&mut input);
                assert!(frame(&mut handoff, &input, curve(0.)));

                input.model_time += 50_000_000;
                assert!(!frame(&mut handoff, &input, opposite));
                assert!(handoff.blocked());
                assert!(!frame(&mut handoff, &input, ok));
            }
        }
    }
}
