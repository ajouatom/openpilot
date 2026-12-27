use super::{CarrotPlanner, Input, LongControlState, LongitudinalPlanner, Parameters};
use crate::{
    carrot::{TrafficState, XState},
    lead_obstacles, longitudinal_mpc,
    queue_follow::Queue,
    stop_go_assist,
    turn_accel::{self, TurnInput},
    types::{MpcSource, Personality, PlannerMode},
    Error,
};
use num_traits::ToPrimitive;
use openpilot_control_policy::math::{clip, maximum, minimum};

impl LongitudinalPlanner {
    pub fn update(
        &mut self,
        input: &Input<'_>,
        carrot: &mut CarrotPlanner,
        parameters: &mut impl Parameters,
        wall_clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
    ) -> Result<Option<i32>, Error> {
        self.update_with_signals(input, carrot, parameters, wall_clock, mono_clock, None)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update_with_signals(
        &mut self,
        input: &Input<'_>,
        carrot: &mut CarrotPlanner,
        parameters: &mut impl Parameters,
        wall_clock: &mut impl FnMut() -> f64,
        mono_clock: &mut impl FnMut() -> f64,
        signals: Option<&mut dyn crate::carrot::SignalSource>,
    ) -> Result<Option<i32>, Error> {
        let signal_owner = signals.is_some();
        self.coasting_param_time += self.dt;
        if self.coasting_param_time >= 1. {
            self.coasting_param_time = 0.;
            self.coasting_percent = parameters.integer("CruiseCoastingPercent")?.clamp(0, 10);
        }
        self.mpc.mode = if input.experimental {
            PlannerMode::Blended
        } else {
            PlannerMode::Acc
        };
        let car = input.carrot.car;
        let speed = car.v_ego;
        let cruise_kph = minimum(car.v_cruise, 145.);
        self.cruise_kph = carrot.update_with_signals(
            &input.carrot,
            cruise_kph,
            self.mpc.mode,
            parameters,
            wall_clock,
            mono_clock,
            signals,
        )?;
        self.mpc.mode = carrot.mode;
        let mut cruise = self.cruise_kph * (1. / 3.6);
        if car.v_clu_ratio > 0.5 {
            self.cluster_ratio = car.v_clu_ratio;
            cruise *= car.v_clu_ratio;
        }
        let reset = (if self.vehicle.longitudinal_control {
            input.control_state == LongControlState::Off
        } else {
            !input.enabled
        }) || car.v_cruise == 255.
            || carrot.soft_hold_active != 0;
        if let Some(stop) = &mut self.tesla_stop {
            let decision = stop.update(
                &input.tesla,
                input.boot_ns,
                input.enabled,
                !reset && input.long_active_checks,
            );
            if decision.fault {
                carrot.add_tesla_event(true, mono_clock);
            } else if decision.warn {
                carrot.add_tesla_event(false, mono_clock);
            }
            self.tesla_blended = self.mpc.mode == PlannerMode::Blended && decision.active;
            if decision.active {
                self.mpc.mode = PlannerMode::Acc;
            }
            self.stop_line_decision = Some(decision);
        } else if parameters.integer("NooSignalStop")? == 1 && input.noo.is_some() {
            // Non-Tesla cars: the NOO model's light and stop line (noo_signal_stop.rs:
            // gas releases this red only, newest line distance, NooSignalStop default 1).
            let car = input.noo.clone().unwrap_or_default();
            let mut decision = self.noo_stop.update(
                &car,
                input.boot_ns,
                input.enabled,
                !reset && input.long_active_checks,
            );
            if self.noo_stop.green_start(&car) && carrot.start_on_noo_green(mono_clock) {
                decision.reason = "green_start".into();
            }
            self.tesla_blended = self.mpc.mode == PlannerMode::Blended && decision.active;
            if decision.active {
                self.mpc.mode = PlannerMode::Acc;
            }
            self.stop_line_decision = Some(decision.clone());
            self.noo = Some((car, decision));
        } else {
            self.noo_stop = Default::default();
            self.noo = None;
            self.stop_line_decision = None;
            self.tesla_blended = false;
        }
        let tesla_stop_distance = self
            .stop_line_decision
            .as_ref()
            .filter(|d| d.active)
            .map(|d| maximum(0., d.distance - crate::tesla_traffic_stop::STOP_BUFFER));
        let previous_constraint = !(reset || car.standstill);
        let (limits, mut turn_limits) = if self.mpc.mode == PlannerMode::Acc {
            let limits = [-2., carrot.acceleration(speed)?];
            let future =
                turn_accel::future_curvature(input.carrot.model, input.desired_curvature, 1.)?;
            let turns = turn_accel::limit(
                &TurnInput {
                    speed,
                    curvature: future,
                    acceleration: limits,
                    lateral_maximum: 3.,
                    safety_ratio: 0.70,
                    minimum_speed: 0.1,
                    cruise_speed: Some(cruise),
                    current_curvature: input.curvature,
                },
                Some(input.carrot.model),
            )?;
            (limits, turns)
        } else {
            ([-4., 2.5], [-4., 2.5])
        };
        let turn_blocked = turn_limits[1] < limits[1] - 0.05;
        if reset {
            self.set_speed_filter(speed);
            self.desired_acceleration = clip(car.a_ego, limits[0], limits[1]);
            self.mpc
                .previous_acceleration
                .fill(self.desired_acceleration);
            self.reset_decel_timer = (2. / self.dt)
                .to_u64()
                .ok_or(Error::Contract("reset ramp duration"))?;
            self.reset_decel_start = self.desired_acceleration;
        } else if self.reset_decel_timer > 0 {
            let steps = (2. / self.dt)
                .to_u64()
                .ok_or(Error::Contract("reset ramp duration"))?
                .max(1);
            let time = clip(
                self.reset_decel_timer
                    .to_f64()
                    .ok_or(Error::Contract("reset ramp counter"))?
                    / steps.to_f64().ok_or(Error::Contract("reset ramp steps"))?,
                0.,
                1.,
            );
            self.reset_decel_timer -= 1;
            let soft = minimum(0., self.reset_decel_start - 0.05);
            let ramped = soft * time + turn_limits[0] * (1. - time);
            turn_limits[0] = maximum(turn_limits[0], minimum(0., ramped));
        }
        let filtered = self.desired_speed.update(speed);
        self.set_speed_filter(maximum(0., filtered));
        let reference = Self::parse_model(input.carrot.model)?;
        if input.force_deceleration {
            cruise = 0.;
        }
        let cutin = if !reset && !car.gas_pressed {
            lead_obstacles::predecel_limit(&input.carrot.radar.lead_cut_in_risk)
        } else {
            None
        };
        turn_limits[0] = minimum(turn_limits[0], self.desired_acceleration + 0.05);
        turn_limits[1] =
            lead_obstacles::apply_predecel(turn_limits[1], self.desired_acceleration, cutin);
        let observed = self.observe_tracks(
            input.carrot.radar,
            input.carrot.radar_ns,
            input.carrot.mode_checks && input.tesla.can_valid && !input.tesla.sensors_invalid,
        );
        let response_enabled = observed
            && !car.brake_pressed
            && carrot.lead_response > 0
            && !carrot.lane_change_active
            && !reset
            && !car.gas_pressed
            && !input.force_deceleration
            && turn_limits[1] > 0.
            && !self.should_stop;
        self.mpc.acceleration_limits(turn_limits[0], turn_limits[1]);
        self.mpc
            .current_state(self.desired_speed.value(), self.desired_acceleration)?;
        let change_cost_starting = carrot.config.change_cost_starting;
        let gap_enabled =
            !reset && !car.gas_pressed && !input.force_deceleration && !carrot.lane_change_active;
        let rolling_relief = self.rolling_relief(
            input,
            carrot,
            !reset && !input.force_deceleration && cutin.is_none() && turn_limits[1] > 0.,
        );
        let warning = self.mpc.update(
            longitudinal_mpc::Input {
                carrot,
                radar: input.carrot.radar,
                reset,
                cruise,
                reference,
                personality: input.carrot.personality,
                previous_accel_constraint: previous_constraint,
                change_cost_starting,
                response_enabled,
                gap_enabled,
                track_frames: self.track_frames,
                measured_acceleration: car.a_ego,
                cutout_enabled: observed
                    && !reset
                    && !car.gas_pressed
                    && !car.brake_pressed
                    && !input.force_deceleration
                    && !self.should_stop,
                tesla_stop_distance,
                rolling_relief,
            },
            mono_clock,
        )?;
        self.targets(input, carrot, reset, parameters)?;
        self.apply_lead_margin(
            input,
            carrot,
            reset || rolling_relief > 0.,
            turn_limits[0],
            mono_clock(),
        );
        self.apply_stop_go_assist(input, carrot, reset, turn_limits[1], cruise);
        self.update_coasting(
            input,
            carrot,
            super::coasting::Conditions {
                cruise_kph,
                cruise,
                reset,
                turn_blocked,
                cutin,
            },
            mono_clock,
        );
        if let Some(decision) = self.stop_line_decision.clone().filter(|d| d.active) {
            self.coasting_target = 0.;
            self.coasting.reset();
            if decision.hold {
                self.should_stop = true;
                self.target_speed = 0.;
                self.target_acceleration = minimum(self.target_acceleration, 0.);
                self.desired_acceleration = minimum(self.desired_acceleration, 0.);
            }
        }
        if signal_owner {
            // carrot-wip `apply_signal_stop_prepare`: the closed-course model
            // speed trial runs only when nothing else owns the target.
            let mut course = self.model_course.take();
            let traffic = self
                .stop_line_decision
                .as_ref()
                .is_some_and(|d| d.active || d.warn || d.fault);
            let planner_blocked = reset
                || self.fcw
                || self.mpc.mode != PlannerMode::Acc
                || traffic
                || self.mpc.solution_status != 0
                || self.mpc.source != MpcSource::Cruise;
            let now = mono_clock();
            let view = crate::signal::course::View {
                carrot,
                car,
                model: input.carrot.model,
                radar: input.carrot.radar,
                model_ns: input.carrot.model_ns,
                can_valid: input.tesla.can_valid,
                drive: input.tesla.drive,
                enabled: input.enabled,
                experimental: input.experimental,
                force_decel: input.force_deceleration,
                long_active: input.long_active_checks,
            };
            let mut switch = || parameters.integer("ModelVSignalDecel").ok().map(|v| v != 0);
            let step = |accel: f64, s: crate::signal::longitudinal::CourseStep| {
                let Some(session) = course.as_mut() else {
                    return accel;
                };
                let blocked = s.prepare_active
                    || planner_blocked
                    || s.should_stop
                    || s.coasting > 0.
                    || !(0. < s.elapsed && s.elapsed <= crate::signal::course::MAX_GAP_S);
                session.limit(&mut switch, &view, accel, s.previous, now, blocked)
            };
            self.apply_signal_constraints(
                &crate::signal::longitudinal::Input {
                    now,
                    dt: self.dt,
                    prepare_active: carrot.prepare_decision.as_ref().is_some_and(|d| d.active),
                    control_active: carrot.prepare_control_active,
                    hold: !crate::signal::start::departed_signal_stop(car.v_ego)
                        && carrot.start_decision.as_ref().is_some_and(|d| d.hold),
                    reset,
                    gas: car.gas_pressed,
                    brake: car.brake_pressed,
                    acc: self.mpc.mode == PlannerMode::Acc,
                    lead_one: input.carrot.radar.lead_one.status,
                    lead_two: input.carrot.radar.lead_two.status,
                    lead_one_distance: input.carrot.radar.lead_one.d_rel,
                    lead_two_distance: input.carrot.radar.lead_two.d_rel,
                    soft_hold_active: car.soft_hold_active,
                    ego_speed: car.v_ego,
                    ego_accel: car.a_ego,
                },
                step,
            );
            self.model_course = course;
        } else {
            self.model_course_active = false;
        }
        Ok(warning)
    }

    /// carrot-wip `queue_follow`: only on the shortest gap with the strongest
    /// response, behind one radar lead, with nothing else shaping the speed.
    fn rolling_relief(&mut self, input: &Input<'_>, carrot: &CarrotPlanner, clear: bool) -> f64 {
        let car = input.carrot.car;
        let radar = input.carrot.radar;
        let enabled = clear
            && carrot.config.lead_follow_refine
            && input.lead_follow.queue
            && carrot.lead_response == 5
            && input.carrot.personality == Personality::Aggressive
            && self.mpc.mode == PlannerMode::Acc
            && !carrot.lane_change_active
            && !self.fcw
            && self.mpc.solution_status == 0
            && carrot.soft_hold_active == 0
            && !radar.lead_two.status
            && !radar.lead_cut_in_risk.status
            && carrot.stop_distance >= 1000.
            && carrot.cruise_speed > 0.
            && carrot.x_state == XState::Lead
            && !carrot.carrot_stay_stop
            && carrot.user_stop_distance < 0.
            && !carrot.prepare_control_active
            && !carrot.start_decision.as_ref().is_some_and(|d| d.hold)
            && !matches!(carrot.signal_observation_color, 1 | 3)
            && !self.stop_line_decision.as_ref().is_some_and(|d| d.active);
        self.queue_follow.update(
            &Queue {
                enabled,
                stopping: self.should_stop,
                car_ready: input.lead_follow.released
                    && input.tesla.can_valid
                    && !car.gas_pressed
                    && !car.brake_pressed
                    && car.soft_hold_active == 0,
                standstill: car.standstill,
                ego_speed: car.v_ego,
                ego_accel: car.a_ego,
                now: input.carrot.radar_ns as f64 * 1e-9,
                stop_distance: carrot.config.stop_distance,
            },
            &radar.lead_one,
        )
    }

    /// carrot-wip `lead_margin`: deepen the braking target only. The MPC
    /// trajectory, the stop state and FCW stay untouched.
    fn apply_lead_margin(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        blocked: bool,
        minimum: f64,
        now: f64,
    ) {
        let car = input.carrot.car;
        let enabled = !blocked
            && carrot.config.lead_follow_refine
            && input.lead_follow.margin
            && self.vehicle.longitudinal_control
            && self.mpc.mode == PlannerMode::Acc
            && self.mpc.source == MpcSource::Lead0
            && self.mpc.solution_status == 0
            && !self.stop_line_decision.as_ref().is_some_and(|d| d.active)
            && !self.tesla_blended
            && !self.fcw
            && !self.should_stop
            && self.reset_decel_timer == 0
            && !input.force_deceleration
            && !carrot.lane_change_active
            && !car.gas_pressed
            && !car.brake_pressed
            && !car.standstill
            && !car.left_blinker
            && !car.right_blinker
            && input.tesla.can_valid
            && input.tesla.drive;
        self.target_acceleration = self.lead_margin.apply(
            now,
            self.target_acceleration,
            enabled,
            &input.carrot.radar.lead_one,
            car.v_ego,
            self.mpc.desired_distance,
            minimum,
        );
    }

    fn apply_stop_go_assist(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        reset: bool,
        accel_max: f64,
        v_cruise: f64,
    ) {
        let car = input.carrot.car;
        self.since_standstill = if car.standstill {
            0.0
        } else {
            self.since_standstill + self.dt
        };
        let mode = carrot.config.stop_go_assist;
        if mode <= 0
            || reset
            || self.mpc.mode != PlannerMode::Acc
            || car.gas_pressed
            || car.brake_pressed
            || carrot.soft_hold_active != 0
            || carrot.lane_change_active
        {
            return;
        }
        let lead = &input.carrot.radar.lead_one;
        let allow_relax = !input.force_deceleration
            && self.mpc.source == MpcSource::Lead0
            && !input.carrot.radar.lead_two.status;
        let stop_strength = carrot.config.stop_go_stop_strength.clamp(0, 10);
        let start_strength = carrot.config.stop_go_start_strength.clamp(0, 10);
        let mut a_target = self.target_acceleration;
        if mode >= 1 && stop_strength > 0 {
            a_target = stop_go_assist::stop_guard_scaled(
                a_target,
                car.v_ego,
                lead,
                carrot.config.stop_distance,
                stop_strength,
            );
        }
        if mode >= 3 && allow_relax {
            a_target = stop_go_assist::soft_stop(a_target, car.v_ego, lead);
        }
        if mode >= 2
            && start_strength > 0
            && allow_relax
            && v_cruise > car.v_ego
            && accel_max > 0.0
            && !matches!(carrot.x_state, XState::E2eStop | XState::E2eStopped)
            && carrot.traffic_state != TrafficState::Red
            // Neither may it cross a red stop line (Tesla CAN or the NOO model).
            && !self.stop_line_decision.as_ref().is_some_and(|d| d.active)
            && stop_go_assist::departure_go(
                car.v_ego,
                lead,
                self.since_standstill,
                self.track_frames[0] >= 3,
            )
        {
            self.should_stop = false;
            let cap = stop_go_assist::depart_accel(start_strength)
                .min(accel_max)
                .min((v_cruise - car.v_ego) / self.dt);
            a_target = a_target.max(cap);
        }
        if a_target != self.target_acceleration {
            let v_next = (car.v_ego + a_target * self.dt).max(0.0);
            if a_target < self.target_acceleration {
                self.target_speed = self.target_speed.min(v_next);
                self.desired_acceleration = self.desired_acceleration.min(a_target);
            } else {
                self.target_speed = self.target_speed.max(v_next);
                self.desired_acceleration = self.desired_acceleration.max(a_target);
            }
            self.target_acceleration = a_target;
        }
    }
}
