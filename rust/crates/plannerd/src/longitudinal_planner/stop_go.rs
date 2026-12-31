//! What the planner tells `StopGoLongAssist` before the MPC solves.
use super::{Input, LongitudinalPlanner};
use crate::{
    carrot::{CarrotPlanner, XState},
    stop_go_assist::Hook,
    types::PlannerMode,
};

/// This cycle's planner state, before the MPC runs.
struct Gate {
    acc: bool,
    reset: bool,
    stop_line: bool,
    v_cruise: f64,
    a_target: f64,
    since_standstill: f64,
    track_stable: bool,
}

fn hook<'a>(input: &Input<'a>, carrot: &CarrotPlanner, gate: &Gate) -> Hook<'a> {
    let car = input.carrot.car;
    let radar = input.carrot.radar;
    Hook {
        mode: carrot.config.stop_go_assist,
        stop_strength: carrot.config.stop_go_stop_strength.clamp(0, 10),
        start_strength: carrot.config.stop_go_start_strength.clamp(0, 10),
        blocked: gate.reset
            || !gate.acc
            || car.gas_pressed
            || car.brake_pressed
            || carrot.soft_hold_active != 0
            || carrot.lane_change_active,
        lead_one_only: !input.force_deceleration && !radar.lead_two.status,
        // Neither may it cross a red stop line (Tesla CAN or the NOO model).
        signal_stop: matches!(carrot.x_state, XState::E2eStop | XState::E2eStopped)
            || carrot.departure_red()
            || gate.stop_line,
        lead: &radar.lead_one,
        v_ego: car.v_ego,
        a_target: gate.a_target,
        stop_distance: carrot.config.stop_distance,
        v_cruise: gate.v_cruise,
        since_standstill: gate.since_standstill,
        track_stable: gate.track_stable,
    }
}

impl LongitudinalPlanner {
    pub(super) fn stop_go_hook<'a>(
        &mut self,
        input: &Input<'a>,
        carrot: &CarrotPlanner,
        reset: bool,
        v_cruise: f64,
    ) -> Hook<'a> {
        self.since_standstill = if input.carrot.car.standstill {
            0.
        } else {
            self.since_standstill + self.dt
        };
        let gate = Gate {
            acc: self.mpc.mode == PlannerMode::Acc,
            reset,
            stop_line: self.stop_line_decision.as_ref().is_some_and(|d| d.active),
            v_cruise,
            a_target: self.target_acceleration,
            since_standstill: self.since_standstill,
            track_stable: self.track_frames[0] >= 3,
        };
        hook(input, carrot, &gate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        car_state::CarState, carrot::TrafficState, model::Model, parameters::Parameters,
        radar::Radar, types::Personality, Error,
    };
    use openpilot_cereal::car_capnp::car_control::actuators::LongControlState;

    struct Settings;
    impl Parameters for Settings {
        fn integer(&mut self, _: &'static str) -> Result<i32, Error> {
            Ok(3)
        }
        fn float(&mut self, _: &'static str) -> Result<f64, Error> {
            Ok(0.)
        }
    }

    struct Scene {
        carrot: CarrotPlanner,
        car: CarState,
        radar: Radar,
        gate: Gate,
        force_deceleration: bool,
    }

    /// `blocked`, `lead_one_only` and `signal_stop` after `change`.
    fn told(change: fn(&mut Scene)) -> [bool; 3] {
        let mut carrot = CarrotPlanner::new(&mut Settings).unwrap();
        carrot.x_state = XState::Lead;
        let mut scene = Scene {
            carrot,
            car: CarState::default(),
            radar: Radar::default(),
            gate: Gate {
                acc: true,
                reset: false,
                stop_line: false,
                v_cruise: 8.,
                a_target: 0.,
                since_standstill: 0.,
                track_stable: true,
            },
            force_deceleration: false,
        };
        change(&mut scene);
        let model = Model::default();
        let input = Input {
            carrot: crate::carrot::Input {
                car: &scene.car,
                model: &model,
                radar: &scene.radar,
                personality: Personality::Standard,
                navigation: None,
                navigation_receive_time: None,
                mode_checks: true,
                lane_valid: true,
                model_ns: 1,
                radar_ns: 1,
                pose_ns: 1,
                pose_valid: true,
                yaw_rate: 0.,
            },
            enabled: true,
            experimental: false,
            control_state: LongControlState::Pid,
            force_deceleration: scene.force_deceleration,
            desired_curvature: 0.,
            curvature: 0.,
            coasting_checks: true,
            pitch: None,
            navigation_seen: false,
            tesla: Default::default(),
            noo: None,
            long_active_checks: true,
            queue_radar_ok: true,
            moving_lead_checks: true,
            boot_ns: 1,
        };
        let hook = hook(&input, &scene.carrot, &scene.gate);
        [hook.blocked, hook.lead_one_only, hook.signal_stop]
    }

    #[test]
    fn pedals_other_leads_and_red_lights_reach_the_assist() {
        assert_eq!(told(|_| ()), [false, true, false]);
        let blocks: [fn(&mut Scene); 6] = [
            |s| s.gate.reset = true,
            |s| s.gate.acc = false,
            |s| s.car.gas_pressed = true,
            |s| s.car.brake_pressed = true,
            |s| s.carrot.soft_hold_active = 1,
            |s| s.carrot.lane_change_active = true,
        ];
        for (index, change) in blocks.into_iter().enumerate() {
            assert_eq!(told(change), [true, true, false], "block {index}");
        }
        let others: [fn(&mut Scene); 2] = [
            |s| s.radar.lead_two.status = true,
            |s| s.force_deceleration = true,
        ];
        for (index, change) in others.into_iter().enumerate() {
            assert_eq!(told(change), [false, false, false], "other {index}");
        }
        let stops: [fn(&mut Scene); 4] = [
            |s| s.carrot.x_state = XState::E2eStop,
            |s| s.carrot.x_state = XState::E2eStopped,
            |s| s.carrot.traffic_state = TrafficState::Red,
            |s| s.gate.stop_line = true,
        ];
        for (index, change) in stops.into_iter().enumerate() {
            assert_eq!(told(change), [false, true, true], "stop {index}");
        }
    }
}
