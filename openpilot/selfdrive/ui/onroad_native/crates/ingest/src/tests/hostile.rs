//! 깨진 수가 와도 화면 값에는 유한한 수만 나간다.

use capnp::primitive_list;

use super::Bench;
use crate::Service;
use crate::log_capnp::{radar_state, x_y_z_t_data};

const BROKEN: [f32; 5] = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::MAX, f32::MIN];

/// 씨앗이 같으면 늘 같은 수. 넷에 하나는 깨진 수다.
struct Dice(u32);

impl Dice {
    fn roll(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        let pick = (self.0 >> 8) as usize;
        if pick.is_multiple_of(4) { BROKEN[pick / 4 % BROKEN.len()] } else { (pick % 100) as f32 }
    }

    fn fill(&mut self, mut list: primitive_list::Builder<f32>) {
        // 목록은 한 개만 깨져도 버려지므로 성한 목록도 섞는다.
        let sound = self.roll() < 50.0;
        for i in 0..list.len() {
            list.set(i, if sound { i as f32 } else { self.roll() });
        }
    }

    fn line(&mut self, mut line: x_y_z_t_data::Builder) {
        self.fill(line.reborrow().init_x(33));
        self.fill(line.reborrow().init_y(33));
        self.fill(line.init_z(33));
    }

    fn lead(&mut self, mut lead: radar_state::lead_data::Builder) {
        lead.set_status(true);
        lead.set_d_rel(self.roll());
        lead.set_y_rel(self.roll());
        lead.set_v_rel(self.roll());
        lead.set_v_lead_k(self.roll());
        lead.set_v_lat(self.roll());
    }
}

fn drive(bench: &mut Bench, dice: &mut Dice) {
    bench.car_state(|mut m| {
        m.set_v_ego(dice.roll());
        m.set_v_ego_cluster(dice.roll());
        m.set_v_cruise_cluster(dice.roll());
        m.set_steering_angle_deg(dice.roll());
        m.init_tpms().set_fl(dice.roll());
    });
    bench.send(Service::CarOutput, |e| {
        e.init_car_output().init_actuators_output().set_torque(dice.roll());
    });
    bench.send(Service::CarParams, |e| e.init_car_params().set_max_lateral_accel(dice.roll()));
    bench.send(Service::ControlsState, |e| {
        let mut m = e.init_controls_state();
        m.set_curvature(dice.roll());
        m.set_desired_curvature(dice.roll());
        m.set_active_lane_line(dice.roll() < 50.0);
        m.init_deprecated().set_v_cruise(dice.roll());
    });
    bench.send(Service::LongitudinalPlan, |e| {
        let mut m = e.init_longitudinal_plan();
        m.set_cruise_target(dice.roll());
        m.set_desired_distance(dice.roll());
    });
    bench.send(Service::LiveParameters, |e| {
        let mut m = e.init_live_parameters();
        m.set_roll(dice.roll());
        m.set_steer_ratio(dice.roll());
    });
    bench.send(Service::CarrotMan, |e| {
        e.init_carrot_man().set_vehicle_navi_curve_current_speed(dice.roll());
    });
}

fn road(bench: &mut Bench, dice: &mut Dice) {
    bench.send(Service::ModelV2, |e| {
        let mut m = e.init_model_v2();
        dice.line(m.reborrow().init_position());
        let mut lanes = m.reborrow().init_lane_lines(4);
        (0..4).for_each(|i| dice.line(lanes.reborrow().get(i)));
        let mut edges = m.reborrow().init_road_edges(2);
        (0..2).for_each(|i| dice.line(edges.reborrow().get(i)));
        dice.fill(m.reborrow().init_lane_line_probs(4));
        dice.fill(m.reborrow().init_road_edge_stds(2));
        let mut soon = m.reborrow().init_meta().init_disengage_predictions();
        dice.fill(soon.reborrow().init_brake_disengage_probs(5));
        dice.fill(soon.init_steer_override_probs(5));
        m.set_parallax_head("V4.1.0");
        let mut scene = m.init_parallax_scene();
        dice.fill(scene.reborrow().init_x(5));
        dice.fill(scene.reborrow().init_lane_lines_y(20));
        dice.fill(scene.reborrow().init_road_edges_y(10));
        dice.fill(scene.reborrow().init_lane_line_probs(4));
        dice.fill(scene.init_road_edge_stds(10));
    });
    bench.send(Service::LateralPlan, |e| dice.line(e.init_lateral_plan().init_position()));
    bench.send(Service::LiveCalibration, |e| {
        let mut m = e.init_live_calibration();
        m.set_cal_status(crate::log_capnp::live_calibration_data::Status::Calibrated);
        dice.fill(m.reborrow().init_rpy_calib(3));
        dice.fill(m.init_wide_from_device_euler(3));
    });
    bench.send(Service::RadarState, |e| {
        let mut m = e.init_radar_state();
        dice.lead(m.reborrow().init_lead_one());
        dice.lead(m.reborrow().init_lead_two());
        let mut around = m.init_leads_left(8);
        (0..8).for_each(|i| dice.lead(around.reborrow().get(i)));
    });
}

fn device(bench: &mut Bench, dice: &mut Dice) {
    bench.send(Service::WideRoadCameraState, |e| {
        e.init_wide_road_camera_state().set_exposure_val_percent(dice.roll());
    });
    bench.send(Service::DeviceState, |e| {
        let mut m = e.init_device_state();
        m.set_started(true);
        m.set_free_space_percent(dice.roll());
        dice.fill(m.init_cpu_temp_c(4));
    });
}

#[test]
fn only_finite_numbers_reach_the_screen() {
    let mut bench = Bench::driving();
    let inputs = bench.builder.inputs_mut();
    inputs.sky = Some(0.5);
    inputs.files.settings.show_radar_info = 1;
    let mut dice = Dice(1);
    let mut lines = 0;
    for _ in 0..300 {
        drive(&mut bench, &mut dice);
        road(&mut bench, &mut dice);
        device(&mut bench, &mut dice);
        let snapshot = bench.next();
        lines += usize::from(!snapshot.road.path.is_empty());
        let shown = format!("{snapshot:?}");
        let mut words = shown.split(|c: char| !c.is_alphanumeric());
        assert!(!words.any(|word| matches!(word, "NaN" | "inf")), "{shown}");
    }
    assert!(lines > 0, "성한 줄까지 버리지는 않는다");
}
