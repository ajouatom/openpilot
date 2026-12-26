//! When the planner lets `QueueFollow` run (carrot `bb2e1232b`, `queue_enabled`).
use super::{Input, LongitudinalPlanner};
use crate::{
    carrot::{CarrotPlanner, XState},
    queue_follow::Sample,
    types::{Personality, PlannerMode},
};
use num_traits::ToPrimitive;

/// This cycle's planner state, before the MPC runs.
struct Gate {
    acc: bool,
    reset: bool,
    fcw: bool,
    solved: bool,
    stop_line: bool,
    cutin: bool,
    maximum_accel: f64,
}

fn enabled(input: &Input<'_>, carrot: &CarrotPlanner, gate: &Gate) -> bool {
    carrot.lead_response == 5
        && input.carrot.personality == Personality::Aggressive
        && gate.acc
        && !gate.reset
        && !input.force_deceleration
        && !carrot.lane_change_active
        && !gate.fcw
        && gate.solved
        && carrot.soft_hold_active == 0
        && !input.carrot.radar.lead_two.status
        && !input.carrot.radar.lead_cut_in_risk.status
        && !gate.cutin
        && gate.maximum_accel > 0.
        && carrot.stop_distance >= 1000.
        && carrot.cruise_speed > 0.
        // vCruise 0 is a paddle stop. PaddleSignalPriority replaces that
        // cruise speed with its own easing, so the line above cannot see it.
        && input.carrot.car.v_cruise > 0.
        && carrot.x_state == XState::Lead
        && !carrot.carrot_stay_stop
        && carrot.user_stop_distance < 0.
        && !carrot.prepare_control_active
        && !carrot.start_decision.as_ref().is_some_and(|d| d.hold)
        && !matches!(carrot.signal_observation_color, 1 | 3)
        && !gate.stop_line
        // carControl.longActive and the checks of all six inputs, radar errors included.
        && input.long_active_checks
        && input.coasting_checks
        && input.queue_radar_ok
}

impl LongitudinalPlanner {
    pub(super) fn rolling_relief(
        &mut self,
        input: &Input<'_>,
        carrot: &CarrotPlanner,
        reset: bool,
        cutin: Option<f64>,
        maximum_accel: f64,
    ) -> f64 {
        let gate = Gate {
            acc: self.mpc.mode == PlannerMode::Acc,
            reset,
            fcw: self.fcw,
            solved: self.mpc.solution_status == 0,
            stop_line: self.stop_line_decision.as_ref().is_some_and(|d| d.active),
            cutin: cutin.is_some(),
            maximum_accel,
        };
        self.queue_follow.update(Sample {
            car: input.carrot.car,
            lead: &input.carrot.radar.lead_one,
            parking_brake: input.tesla.parking_brake,
            can_valid: input.tesla.can_valid,
            now: input.carrot.radar_ns.to_f64().unwrap_or(0.) * 1e-9,
            stop_distance: carrot.config.stop_distance,
            enabled: enabled(input, carrot, &gate),
            stopping: self.should_stop,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{car_state::CarState, model::Model, parameters::Parameters, radar::Radar, Error};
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

    struct Scene<'a> {
        input: Input<'a>,
        carrot: CarrotPlanner,
        gate: Gate,
        radar: Radar,
        car: CarState,
    }

    #[test]
    fn every_condition_is_needed() {
        fn check(change: Option<fn(&mut Scene<'_>)>) -> bool {
            let mut carrot = CarrotPlanner::new(&mut Settings).unwrap();
            carrot.lead_response = 5;
            carrot.stop_distance = 1000.;
            carrot.cruise_speed = 8.;
            carrot.x_state = XState::Lead;
            let car = CarState {
                v_cruise: 30.,
                ..CarState::default()
            };
            let (model, radar) = (Model::default(), Radar::default());
            let mut scene = Scene {
                input: Input {
                    carrot: crate::carrot::Input {
                        car: &car,
                        model: &model,
                        radar: &radar,
                        personality: Personality::Aggressive,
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
                    force_deceleration: false,
                    desired_curvature: 0.,
                    curvature: 0.,
                    coasting_checks: true,
                    pitch: None,
                    navigation_seen: false,
                    tesla: Default::default(),
                    noo: None,
                    long_active_checks: true,
                    queue_radar_ok: true,
                    boot_ns: 1,
                },
                carrot,
                gate: Gate {
                    acc: true,
                    reset: false,
                    fcw: false,
                    solved: true,
                    stop_line: false,
                    cutin: false,
                    maximum_accel: 1.,
                },
                radar,
                car: car.clone(),
            };
            if let Some(change) = change {
                change(&mut scene);
            }
            let input = Input {
                carrot: crate::carrot::Input {
                    car: &scene.car,
                    radar: &scene.radar,
                    ..scene.input.carrot
                },
                ..scene.input
            };
            enabled(&input, &scene.carrot, &scene.gate)
        }
        assert!(check(None));
        let blocks: [fn(&mut Scene<'_>); 27] = [
            |s| s.carrot.lead_response = 4,
            |s| s.input.carrot.personality = Personality::Standard,
            |s| s.gate.acc = false,
            |s| s.gate.reset = true,
            |s| s.input.force_deceleration = true,
            |s| s.carrot.lane_change_active = true,
            |s| s.gate.fcw = true,
            |s| s.gate.solved = false,
            |s| s.carrot.soft_hold_active = 1,
            |s| s.radar.lead_two.status = true,
            |s| s.radar.lead_cut_in_risk.status = true,
            |s| s.gate.cutin = true,
            |s| s.gate.maximum_accel = 0.,
            |s| s.carrot.stop_distance = 999.,
            |s| s.carrot.cruise_speed = 0.,
            |s| s.car.v_cruise = 0.,
            |s| s.carrot.x_state = XState::E2eStop,
            |s| s.carrot.carrot_stay_stop = true,
            |s| s.carrot.user_stop_distance = 0.,
            |s| s.carrot.prepare_control_active = true,
            |s| {
                s.carrot.start_decision = Some(crate::signal::start::Decision {
                    hold: true,
                    ..Default::default()
                })
            },
            |s| s.carrot.signal_observation_color = 1,
            |s| s.carrot.signal_observation_color = 3,
            |s| s.gate.stop_line = true,
            |s| s.input.long_active_checks = false,
            |s| s.input.coasting_checks = false,
            |s| s.input.queue_radar_ok = false,
        ];
        for (index, change) in blocks.into_iter().enumerate() {
            assert!(!check(Some(change)), "condition {index}");
        }
        assert!(check(Some(|s| s.carrot.signal_observation_color = 2)));
    }
}
