use crate::inputs::Inputs;
use openpilot_cereal::log_capnp::{jetlink_frame_status::Source, selfdrive_state::OpenpilotState};

#[derive(Default)]
enum State {
    #[default]
    Normal,
    Continuing {
        first_native: u64,
    },
    Rejoined,
    AwaitingDisengagement,
    AwaitingEngagement,
}

#[derive(Default)]
pub(crate) struct Handoff {
    state: State,
    previous_source: Option<Source>,
    previous_normal_lateral: bool,
    last_handoff: u64,
    previous_active_lateral: bool,
    watching: bool,
    last_external: Option<SteeringSample>,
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
    // direction of the last accepted external frame. Never replay its torque.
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

    pub(crate) fn continuing(&self) -> bool {
        matches!(self.state, State::Continuing { .. })
    }

    pub(crate) fn waiting_for_plan(&self, input: &Inputs) -> bool {
        matches!(self.state, State::Continuing { first_native }
            if input.lateral.model_time < first_native)
    }

    pub(crate) fn limit(
        &mut self,
        input: &Inputs,
        permitted: bool,
        lane_required: bool,
        rearm_allowed: bool,
    ) -> bool {
        let model = &input.model;
        let source = model.source;
        // Disabled/incompatible configurations keep the old lateral policy.
        // Dropping the flag in the middle of a loss cannot release a block.
        if matches!(self.state, State::Normal)
            && !self.watching
            && !model.standby_guard
            && !model.native_standby
        {
            self.last_handoff = model.handoff_mono_time;
            return permitted;
        }
        self.watching = model.standby_guard;
        // A Native publication can replace the only LOST frame in the subscriber.
        let was_external = self.previous_source == Some(Source::Jetlink);
        let left_jetlink = was_external && source != Some(Source::Jetlink);
        self.previous_source = source;
        // Retained by modeld after the one-shot marker and LOST disappear.
        // A restarted subscriber must require re-engagement, never assume
        // it already approved the transition.
        let changed = model.handoff_mono_time != 0 && model.handoff_mono_time != self.last_handoff;
        if changed {
            self.last_handoff = model.handoff_mono_time;
        }
        // Normal rolling-mean benching keeps the peer available for probes.
        // It is not evidence of an active loss or a verified fast handoff.
        let planned = source == Some(Source::Native)
            && model.preparing_with_peer
            && input.model_checks
            && input.model_fresh
            && !input.inhibit_handoff
            && !changed;
        let loss = model.native_standby
            || model.jetlink_latched
            || model.jetlink_lost
            || changed
            || (left_jetlink && !planned)
            || (source == Some(Source::Jetlink) && (!input.model_checks || !input.model_fresh));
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
            State::Rejoined if !loss => {
                // The original, validated source is back. Ordinary steering
                // limits apply. AlwaysLateral cannot outlive this engagement.
                if drive.current && drive.fresh && drive.active && drive.enabled && healthy_source {
                    return permitted;
                }
                self.state = State::AwaitingDisengagement;
            }
            State::Normal | State::Continuing { .. } | State::Rejoined => {
                let new_handoff = !self.continuing() || left_jetlink || changed;
                let verified_standby = was_external
                    && model.standby_guard
                    && model.native_standby
                    && model.standby_frame_matches
                    && changed;
                let source_allowed = match source {
                    Some(Source::Native) => !new_handoff || verified_standby,
                    Some(Source::Jetlink) => !new_handoff && !loss && healthy_source,
                    None => false,
                };
                let first_native = match self.state {
                    State::Continuing { first_native } if !new_handoff => first_native,
                    _ => input.model_time,
                };
                // A plan cached before the source switch may still pass ordinary service checks.
                let plan_age = input.model_time.checked_sub(input.lateral.model_time);
                let waiting = input.lateral.model_time < first_native;
                let native_plan = !lane_required
                    || (input.lateral.model_time != 0
                        && plan_age.is_some_and(|age| {
                            age <= if waiting { 100_000_000 } else { 200_000_000 }
                        })
                        && (!waiting || input.model_time >= first_native));

                // The supervisor still owns the usual soft-disable window.
                // Never start steering from that state, use AlwaysLateral for it,
                // or continue through a driver override or a second fault.
                let existing_grace = self.previous_active_lateral
                    && drive.current
                    && drive.enabled
                    && drive.active
                    && drive.state == Some(OpenpilotState::SoftDisabling)
                    && input.link_soft_disable_only
                    && handoff_inputs_ready(input)
                    && source == Some(Source::Native)
                    && (verified_standby || self.continuing())
                    && (!model.native_standby || model.standby_frame_matches);
                if model.standby_guard
                    && ((self.previous_normal_lateral && engaged && source_allowed)
                        || existing_grace)
                    && permitted
                    && first_native != 0
                    && native_plan
                {
                    // PREPARING only means the peer can be probed. It has not
                    // taken over steering, even after an on-time drain.
                    self.state = if source == Some(Source::Jetlink) && model.jetlink_validated {
                        State::Rejoined
                    } else {
                        State::Continuing { first_native }
                    };
                    return true;
                }
                self.state = State::AwaitingDisengagement;
            }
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
        let external = input.model.source == Some(Source::Jetlink);
        if input.model.source == Some(Source::Native) {
            if let Some(before) = self.last_external.take() {
                self.corner = Some(Corner {
                    before,
                    start: input.model_time,
                    last: input.model_time,
                    straight_frames: 0,
                });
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
        if external && self.watching && input.model.jetlink_validated {
            self.last_external = Some(sample);
        }
        true
    }

    pub(crate) fn record(&mut self, input: &Inputs, lateral: bool) {
        if !lateral {
            self.last_external = None;
            self.corner = None;
        }
        let current = lateral
            && handoff_inputs_ready(input)
            && (input.model.source != Some(Source::Jetlink) || input.model.jetlink_validated);
        self.previous_normal_lateral =
            current && normal_engagement(input) && !input.inhibit_handoff;
        self.previous_active_lateral = self.previous_normal_lateral
            || (self.previous_active_lateral
                && current
                && input.selfdrive.active
                && input.selfdrive.enabled
                && input.selfdrive.soft_disabling
                && input.link_soft_disable_only);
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
        input.model.standby_guard = true;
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
        let lateral = handoff.limit(input, permitted, false, true);
        handoff.record(input, lateral);
        lateral
    }

    fn fall_back(input: &mut Inputs, lost_frame: bool) {
        input.model.source = Some(Source::Native);
        input.model.handoff_mono_time = input.model_time + 1;
        input.model.jetlink_lost = lost_frame;
        input.model.native_standby = true;
        input.model.standby_frame_matches = true;
        input.model_time += 50_000_000;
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
        let lateral =
            handoff.limit(input, true, false, true) && handoff.accept_steering(input, sample);
        handoff.record(input, lateral);
        lateral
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
                fall_back(&mut input, true);
                assert!(frame(&mut handoff, &input, curve(0.)));
                input.model.native_standby = false;
                input.model_time += 50_000_000;
                assert!(!frame(&mut handoff, &input, opposite));
                assert!(handoff.blocked());
                assert!(!frame(&mut handoff, &input, ok));
            }
        }
    }

    #[test]
    fn corner_accepts_turn_curvature_gain_and_still_rejects_its_reversal() {
        const SPEED: f64 = 5.;
        let boosted = |model: f64| {
            let aim = crate::turn_gain::apply(model, SPEED, 2.0);
            SteeringSample {
                model,
                aim,
                desired: aim,
                command: aim,
                measured: model,
                actuator: -10. * aim,
            }
        };
        for k in [-0.05, 0.05] {
            let mut input = active_model();
            input.car.speed = SPEED;
            let mut handoff = Handoff::default();
            assert!(frame(&mut handoff, &input, boosted(k)));
            fall_back(&mut input, true);
            assert!(frame(&mut handoff, &input, boosted(0.8 * k)));
            input.model.native_standby = false;
            // Full gain, fading gain, then no gain while the turn opens up.
            for share in [0.6, 0.3, 0.15] {
                input.model_time += 50_000_000;
                assert!(frame(&mut handoff, &input, boosted(share * k)));
            }
            input.model_time += 50_000_000;
            assert!(!frame(&mut handoff, &input, boosted(-k)));
            assert!(handoff.blocked());
        }
    }

    #[test]
    fn corner_does_not_expire_on_time_or_repeated_control_ticks_alone() {
        for straight in [false, true] {
            let mut input = active_model();
            input.car.speed = 15.;
            let mut handoff = Handoff::default();
            assert!(frame(&mut handoff, &input, curve(0.004)));
            fall_back(&mut input, true);
            assert!(frame(&mut handoff, &input, curve(0.003)));
            input.model.native_standby = false;
            for _ in 0..14 {
                input.model_time += 50_000_000;
                assert!(frame(&mut handoff, &input, curve(0.003)));
            }
            for _ in 0..3 {
                if straight {
                    input.model_time += 50_000_000;
                }
                assert!(frame(&mut handoff, &input, curve(0.)));
            }
            assert_eq!(frame(&mut handoff, &input, curve(-0.002)), straight);
        }
    }

    #[test]
    fn corner_is_opt_in_and_rejects_an_immediate_flip_even_after_smoothing() {
        for enabled in [false, true] {
            let mut input = active_model();
            input.model.standby_guard = enabled;
            input.car.speed = 20.;
            let mut handoff = Handoff::default();
            assert!(frame(&mut handoff, &input, curve(-0.003)));
            fall_back(&mut input, true);
            input.model.native_standby = enabled;
            let reversed = SteeringSample {
                aim: 0.001,
                ..curve(-0.002)
            };
            assert_eq!(frame(&mut handoff, &input, reversed), !enabled);
            assert_eq!(handoff.blocked(), enabled);
        }
    }

    #[test]
    fn native_fallback_only_continues_previous_normal_lateral_even_if_lost_was_missed() {
        for lost_frame in [false, true] {
            for (state, previously_permitted, expected) in [
                (OpenpilotState::Enabled, true, true),
                (OpenpilotState::Enabled, false, false),
                (OpenpilotState::Disabled, true, false),
                (OpenpilotState::Overriding, true, false),
                (OpenpilotState::SoftDisabling, true, false),
            ] {
                let mut input = active_model();
                let mut handoff = Handoff::default();
                selfdrive(&mut input, state);
                assert_eq!(
                    step(&mut handoff, &input, previously_permitted),
                    previously_permitted
                );
                fall_back(&mut input, lost_frame);
                // Even a normal active flag arriving with the loss cannot start steering.
                selfdrive(&mut input, OpenpilotState::Enabled);
                assert_eq!(step(&mut handoff, &input, true), expected);
                input.model.jetlink_lost = false;
                input.model.native_standby = false;
                assert_eq!(step(&mut handoff, &input, true), expected);
            }
        }
    }

    #[test]
    fn interruption_blocks_both_lateral_paths_until_fresh_reengagement() {
        let interruptions: [fn(&mut Inputs); 10] = [
            |input| input.car.brake = true,
            |input| input.car.gas = true,
            |input| input.car.steering_pressed = true,
            |input| input.car.can_timeout = true,
            |input| input.model_fresh = false,
            |input| input.model_checks = false,
            |input| input.inhibit_handoff = true,
            |input| selfdrive(input, OpenpilotState::Overriding),
            |input| selfdrive(input, OpenpilotState::SoftDisabling),
            |input| selfdrive(input, OpenpilotState::Disabled),
        ];
        for interrupt in interruptions {
            let mut handoff = Handoff::default();
            let mut input = active_model();
            assert!(step(&mut handoff, &input, true));
            fall_back(&mut input, true);
            assert!(step(&mut handoff, &input, true));

            let mut interrupted = active_model();
            fall_back(&mut interrupted, false);
            interrupted.model.native_standby = false;
            interrupt(&mut interrupted);
            assert!(!step(&mut handoff, &interrupted, true));

            input.model.jetlink_lost = false;
            input.model.native_standby = false;
            assert!(!step(&mut handoff, &input, true));
            selfdrive(&mut input, OpenpilotState::Disabled);
            assert!(!step(&mut handoff, &input, true));
            selfdrive(&mut input, OpenpilotState::PreEnabled);
            assert!(!step(&mut handoff, &input, true));
            selfdrive(&mut input, OpenpilotState::Enabled);
            assert!(step(&mut handoff, &input, true));
            selfdrive(&mut input, OpenpilotState::Disabled);
            assert!(step(&mut handoff, &input, true));
        }
    }

    #[test]
    fn invalid_engagement_state_and_denial_by_existing_checks_cannot_resume_lateral() {
        let mut input = active_model();
        let mut handoff = Handoff::default();
        assert!(step(&mut handoff, &input, true));
        fall_back(&mut input, true);
        assert!(step(&mut handoff, &input, true));
        assert!(!step(&mut handoff, &input, false));

        input.model.jetlink_lost = false;
        input.model.native_standby = false;
        selfdrive(&mut input, OpenpilotState::Disabled);
        assert!(!step(&mut handoff, &input, true));
        input.selfdrive.fresh = false;
        assert!(!step(&mut handoff, &input, true));
        input.selfdrive.fresh = true;
        selfdrive(&mut input, OpenpilotState::Enabled);
        assert!(!step(&mut handoff, &input, true));
    }

    #[test]
    fn cold_start_during_loss_has_no_steering_to_continue() {
        let mut input = active_model();
        fall_back(&mut input, true);
        let mut restarted = Handoff::default();
        assert!(!step(&mut restarted, &input, true));
        input.model.jetlink_lost = false;
        input.model.native_standby = false;
        assert!(!step(&mut restarted, &input, true));

        let mut ordinary_start = Handoff::default();
        input.model.handoff_mono_time = 0;
        selfdrive(&mut input, OpenpilotState::Disabled);
        assert!(step(&mut ordinary_start, &input, true));
        input.model.source = Some(Source::Jetlink);
        assert!(step(&mut ordinary_start, &input, true));
    }

    #[test]
    fn stale_jetlink_and_pre_handoff_lane_plans_cannot_continue_steering() {
        let mut input = active_model();
        let mut stale_jetlink = Handoff::default();
        assert!(step(&mut stale_jetlink, &input, true));
        input.model_fresh = false;
        assert!(!step(&mut stale_jetlink, &input, true));
        input.model_fresh = true;
        fall_back(&mut input, false);
        assert!(!step(&mut stale_jetlink, &input, true));

        for (plan_offset, expected) in [
            (-150_000_000, false),
            (-50_000_000, true),
            (0, true),
            (50_000_000, false),
        ] {
            let mut input = active_model();
            let mut handoff = Handoff::default();
            assert!(step(&mut handoff, &input, true));
            fall_back(&mut input, false);
            input.lateral.lane_lines = true;
            input.lateral.solution_valid = true;
            input.lateral.psis = vec![0.; 17];
            input.lateral.curvatures = vec![0.; 17];
            input.lateral.distances = vec![0.; 17];
            input.lateral.model_time = input.model_time.checked_add_signed(plan_offset).unwrap();
            assert_eq!(handoff.limit(&input, true, true, true), expected);
            if plan_offset == -50_000_000 {
                assert!(handoff.waiting_for_plan(&input));
                handoff.record(&input, true);
                input.lateral.model_time = input.model_time;
                assert!(handoff.limit(&input, true, true, true));
                assert!(!handoff.waiting_for_plan(&input));
            }
        }
    }

    #[test]
    fn ordinary_rolling_mean_exit_keeps_existing_permission_including_always_lateral() {
        for state in [OpenpilotState::Disabled, OpenpilotState::Enabled] {
            let mut input = active_model();
            let mut handoff = Handoff::default();
            selfdrive(&mut input, state);
            assert!(step(&mut handoff, &input, true));
            input.model.source = Some(Source::Native);
            input.model.preparing_with_peer = true;
            assert!(step(&mut handoff, &input, true));
            assert!(!step(&mut handoff, &input, false));
            assert!(step(&mut handoff, &input, true));
            assert!(!handoff.blocked());
        }
    }

    #[test]
    fn missed_marker_or_controller_restart_requires_a_new_engagement() {
        for restarted in [false, true] {
            let mut input = active_model();
            let mut h = Handoff::default();
            if !restarted {
                assert!(step(&mut h, &input, true));
            }
            fall_back(&mut input, false);
            input.model.native_standby = false;
            input.model.preparing_with_peer = true;
            assert!(!step(&mut h, &input, true));
            assert!(h.blocked());
            selfdrive(&mut input, OpenpilotState::Disabled);
            assert!(!step(&mut h, &input, true));
            assert!(!h.blocked());
            selfdrive(&mut input, OpenpilotState::Enabled);
            assert!(step(&mut h, &input, true));
        }
    }

    #[test]
    fn only_verified_active_rejoin_restores_normal_override_handling() {
        for peer in [false, true] {
            let mut input = active_model();
            let mut h = Handoff::default();
            assert!(step(&mut h, &input, true));
            fall_back(&mut input, false);
            assert!(step(&mut h, &input, true));
            assert!(h.continuing());
            input.model.native_standby = false;
            input.model_time += 50_000_000;
            input.model.preparing_with_peer = !peer;
            if peer {
                input.model.source = Some(Source::Jetlink);
            }
            assert!(step(&mut h, &input, true));
            assert_eq!(h.continuing(), !peer);
            input.car.steering_pressed = true;
            selfdrive(&mut input, OpenpilotState::Overriding);
            assert!(!step(&mut h, &input, false));
            input.car.steering_pressed = false;
            selfdrive(&mut input, OpenpilotState::Enabled);
            assert_eq!(step(&mut h, &input, true), peer);
            assert_eq!(h.blocked(), !peer);
            if !peer {
                selfdrive(&mut input, OpenpilotState::Disabled);
                assert!(!step(&mut h, &input, true));
                selfdrive(&mut input, OpenpilotState::Enabled);
                assert!(step(&mut h, &input, true));
            }
        }
    }

    #[test]
    fn preparing_peer_does_not_lift_driver_override_or_gas_brake_protection() {
        for interrupt in [
            (|i: &mut Inputs| i.car.steering_pressed = true) as fn(&mut Inputs),
            |i| i.car.brake = true,
            |i| i.car.gas = true,
            |i| selfdrive(i, OpenpilotState::Overriding),
        ] {
            let mut input = active_model();
            let mut h = Handoff::default();
            assert!(step(&mut h, &input, true));
            fall_back(&mut input, false);
            assert!(step(&mut h, &input, true));
            input.model.native_standby = false;
            input.model.preparing_with_peer = true;
            for _ in 0..20 {
                input.model_time += 50_000_000;
                assert!(step(&mut h, &input, true));
                assert!(h.continuing());
            }
            interrupt(&mut input);
            assert!(!step(&mut h, &input, true));
            assert!(h.blocked());
            assert!(!step(&mut h, &active_model(), true));
        }
    }

    #[test]
    fn actuator_must_not_reverse_late_in_a_corner_or_through_a_zero_sample() {
        for k in [-0.004, 0.004] {
            for tick in [4, 11, 80] {
                let mut input = active_model();
                let mut h = Handoff::default();
                input.car.speed = 16.;
                let keep = curve(k);
                assert!(frame(&mut h, &input, keep));
                fall_back(&mut input, false);
                assert!(frame(&mut h, &input, keep));
                input.model.native_standby = false;
                input.model.preparing_with_peer = true;
                for _ in 1..tick {
                    input.model_time += 50_000_000;
                    assert!(frame(
                        &mut h,
                        &input,
                        SteeringSample {
                            actuator: 0.,
                            ..keep
                        }
                    ));
                }
                input.model_time += 50_000_000;
                assert!(!frame(
                    &mut h,
                    &input,
                    SteeringSample {
                        actuator: -keep.actuator,
                        ..keep
                    }
                ));
                assert!(h.blocked());
            }
        }
    }

    #[test]
    fn comm_issue_may_only_preserve_an_existing_supervised_soft_disable() {
        for previous in [true, false] {
            let mut h = Handoff::default();
            let mut input = active_model();
            assert_eq!(step(&mut h, &input, previous), previous);
            fall_back(&mut input, true);
            input.inhibit_handoff = true;
            input.link_soft_disable_only = true;
            selfdrive(&mut input, OpenpilotState::SoftDisabling);
            assert_eq!(step(&mut h, &input, true), previous);
            input.model.native_standby = false;
            input.model.jetlink_lost = false;
            assert_eq!(step(&mut h, &input, true), previous);
            input.car.brake = true;
            assert!(!step(&mut h, &input, true));
            input.car.brake = false;
            assert!(!step(&mut h, &input, true));
            selfdrive(&mut input, OpenpilotState::Disabled);
            assert!(!step(&mut h, &input, true));
        }
    }

    #[test]
    fn unmarked_or_mismatched_native_frames_cannot_continue_steering() {
        for (standby, matching_id, explicit_loss) in [
            (false, true, true),
            (false, true, false),
            (true, false, true),
        ] {
            let mut input = active_model();
            let mut handoff = Handoff::default();
            assert!(step(&mut handoff, &input, true));
            fall_back(&mut input, explicit_loss);
            input.model.native_standby = standby;
            input.model.standby_frame_matches = matching_id;
            assert!(!step(&mut handoff, &input, true));
            input.model.jetlink_lost = false;
            input.model.native_standby = false;
            assert!(!step(&mut handoff, &input, true));
        }
    }

    #[test]
    fn validated_jetlink_return_preserves_only_unbroken_normal_lateral() {
        for validated in [false, true] {
            let mut input = active_model();
            let mut handoff = Handoff::default();
            assert!(step(&mut handoff, &input, true));
            fall_back(&mut input, true);
            assert!(step(&mut handoff, &input, true));
            input.model.source = Some(Source::Jetlink);
            input.model.jetlink_validated = validated;
            input.model.jetlink_lost = false;
            input.model.native_standby = false;
            input.model_time += 50_000_000;
            assert_eq!(step(&mut handoff, &input, true), validated);
            selfdrive(&mut input, OpenpilotState::Disabled);
            assert!(!step(&mut handoff, &input, true));
            assert!(!step(&mut handoff, &input, true));
            input.model.jetlink_validated = true;
            selfdrive(&mut input, OpenpilotState::Enabled);
            assert!(!step(&mut handoff, &input, false)); // Engaged while too slow to steer.
            assert!(step(&mut handoff, &input, true));
        }
    }
}
