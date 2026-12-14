//! joongyu01 4ba04e786: the planner's own braking assumption is the lead's 2.5.
use crate::{
    car_state::CarState,
    carrot::{CarrotPlanner, Input, XState},
    model::Model,
    parameters::Parameters,
    radar::Radar,
    types::{Personality, PlannerMode},
    Error,
};

struct Settings(i32);
impl Parameters for Settings {
    fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
        Ok(match key {
            "MyDrivingMode" => self.0,
            "TrafficLightDetectMode" => 2,
            _ => 0,
        })
    }
    fn float(&mut self, _: &'static str) -> Result<f64, Error> {
        Ok(0.)
    }
}

/// 10 m/s with the set speed at 80 km/h; the model plans `end_speed` over `distance`.
fn run(driving_mode: i32, distance: f64, end_speed: f64, frames: usize) -> CarrotPlanner {
    let mut settings = Settings(driving_mode);
    let mut planner = CarrotPlanner::new(&mut settings).unwrap();
    let mut model = Model::default();
    model.position.x = (0..33).map(|i| distance * f64::from(i) / 32.).collect();
    model.position.y = vec![0.; 33];
    model.velocity.x = vec![end_speed; 33];
    model.velocity.x[0] = 10.;
    let car = CarState {
        v_ego: 10.,
        v_ego_cluster: 10.,
        v_clu_ratio: 1.,
        ..CarState::default()
    };
    let radar = Radar::default();
    let input = Input {
        car: &car,
        model: &model,
        radar: &radar,
        personality: Personality::Standard,
        navigation: None,
        navigation_receive_time: None,
        mode_checks: false,
        lane_valid: false,
        model_ns: 0,
        radar_ns: 0,
        pose_ns: 0,
        pose_valid: false,
        yaw_rate: 0.,
    };
    for _ in 0..frames {
        planner
            .update(
                &input,
                80.,
                PlannerMode::Acc,
                &mut settings,
                &mut || 0.,
                &mut || 0.,
            )
            .unwrap();
    }
    planner
}

#[test]
fn own_braking_assumption_is_the_leads() {
    assert_eq!(run(3, 150., 15., 1).comfort_brake, 2.5);
    // Safe mode keeps its 0.9 factor.
    assert_eq!(run(2, 150., 15., 1).comfort_brake, 2.5 * 0.9);
}

#[test]
fn red_light_approach_keeps_the_gentler_cap() {
    let planner = run(3, 40., 0., 20);
    assert_eq!(planner.x_state, XState::E2eStop);
    assert_eq!(planner.comfort_brake, 2.4 * 0.9);
}
