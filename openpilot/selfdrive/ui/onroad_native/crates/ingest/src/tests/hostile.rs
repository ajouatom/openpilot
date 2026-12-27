//! 깨진 수가 와도 화면 값에는 유한한 수만 나간다.

use capnp::message::{AllocationStrategy, Builder, HeapAllocator};
use capnp::primitive_list;
use capnp::serialize::write_message_to_words;

use super::{Bench, encode};
use crate::log_capnp::{event, radar_state, x_y_z_t_data};
use crate::{Brightness, Service};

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
    let seen_ns = bench.now_ns;
    bench.send(Service::ModelV2, |e| {
        let mut m = e.init_model_v2();
        // 이어지는 장면이어야 앞의 선과 섞는다.
        m.set_timestamp_eof(seen_ns);
        let moving = |mut axes: x_y_z_t_data::Builder, x: f32| {
            axes.set_x(&[x; 33][..]).unwrap();
            axes.set_y(&[0.0; 33][..]).unwrap();
            axes.set_z(&[0.02; 33][..]).unwrap();
        };
        moving(m.reborrow().init_velocity(), dice.roll().min(30.0));
        moving(m.reborrow().init_orientation_rate(), 0.02);
        let mut path = m.reborrow().init_position();
        path.set_t(&[1.0; 33][..]).unwrap();
        dice.line(path);
        let mut leads = m.reborrow().init_leads_v3(2);
        for i in 0..2 {
            let mut lead = leads.reborrow().get(i);
            lead.set_prob(dice.roll());
            dice.fill(lead.reborrow().init_x(6));
            dice.fill(lead.reborrow().init_y(6));
            dice.fill(lead.init_x_std(6));
        }
        let mut lanes = m.reborrow().init_lane_lines(4);
        (0..4).for_each(|i| dice.line(lanes.reborrow().get(i)));
        let mut edges = m.reborrow().init_road_edges(2);
        (0..2).for_each(|i| dice.line(edges.reborrow().get(i)));
        dice.fill(m.reborrow().init_lane_line_probs(4));
        dice.fill(m.reborrow().init_road_edge_stds(2));
        let mut soon = m.reborrow().init_meta().init_disengage_predictions();
        dice.fill(soon.reborrow().init_brake_disengage_probs(5));
        dice.fill(soon.init_steer_override_probs(5));
        let mut scene = m.init_parallax().init_scene();
        dice.fill(scene.reborrow().init_x(5));
        dice.fill(scene.reborrow().init_lane_lines_y(20));
        dice.fill(scene.reborrow().init_road_edges_y(10));
        dice.fill(scene.reborrow().init_lane_line_probs(4));
        dice.fill(scene.init_road_edge_stds(10));
    });
    bench.send(Service::LivePose, |e| {
        let mut m = e.init_live_pose();
        m.set_timestamp(seen_ns);
        let mut turning = m.init_angular_velocity_device();
        turning.set_x(dice.roll() * 0.01);
        turning.set_y(dice.roll() * 0.01);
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
        let mut lead = m.reborrow().init_lead_one();
        lead.set_radar(true);
        lead.set_radar_track_id(0);
        dice.lead(lead);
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

/// 스키마가 넓어져 사이가 벌어진 목록과, 셋 넘게 조각난 메시지도 같은 줄로 읽는다.
#[test]
fn unusual_layouts_read_the_same_line() {
    let path = |bench: &mut Bench| -> Vec<f32> {
        bench.next().road.path.iter().flat_map(|point| [point.x, point.y, point.z]).collect()
    };
    let fill = |e: event::Builder| {
        let mut line = e.init_model_v2().init_position();
        line.set_x(&[1.0, 9.0, 2.0, 9.0, 3.0, 9.0][..]).unwrap();
        line.set_y(&[4.0, 5.0][..]).unwrap();
    };
    let mut bench = Bench::driving();
    let mut bytes = encode(bench.now_ns, true, fill);
    // 4바이트 여섯 개라는 목록 표시를 8바이트 세 개로 바꾼다.
    let sizes: Vec<_> =
        (0..bytes.len() / 8).filter(|i| bytes[i * 8 + 4..][..4] == [6 << 3 | 4, 0, 0, 0]).collect();
    assert_eq!(sizes.len(), 1);
    bytes[sizes[0] * 8 + 4] = 3 << 3 | 5;
    bench.builder.apply(Service::ModelV2, &bytes, bench.now_ns).unwrap();
    assert_eq!(path(&mut bench), [1.0, 4.0, 0.0, 2.0, 5.0, 0.0, 3.0, 0.0, 0.0]);

    let mut whole = Vec::new();
    for first_words in [1024, 1] {
        let pieces = HeapAllocator::new().first_segment_words(first_words);
        let mut message = Builder::new(pieces.allocation_strategy(AllocationStrategy::FixedSize));
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(bench.now_ns);
        root.set_valid(true);
        fill(root);
        let count = message.get_segments_for_output().len();
        assert_eq!(count == 1, first_words == 1024);
        assert!(count == 1 || count > 4, "{count}");
        bench.builder.apply(Service::ModelV2, &write_message_to_words(&message), bench.now_ns).unwrap();
        whole.push(path(&mut bench));
    }
    assert!(whole[0].len() == 18 && whole[0] == whole[1]);
}

#[test]
fn only_finite_numbers_reach_the_screen() {
    let mut bench = Bench::driving();
    let inputs = bench.builder.inputs_mut();
    inputs.brightness = Some(Brightness { sky: 0.5, ground: 0.5 });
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
