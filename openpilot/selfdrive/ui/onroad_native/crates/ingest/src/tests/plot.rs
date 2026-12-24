use model::Device;

use super::{Bench, FRAME_NS};
use crate::Service;

/// 그래프에 쓰는 메시지를 저마다 다른 값으로 한 번씩 보낸다.
fn send_all(bench: &mut Bench) {
    bench.car_state(|mut m| {
        m.set_v_ego(20.0);
        m.set_a_ego(0.5);
        m.set_steering_angle_deg(12.5);
    });
    bench.send(Service::CarControl, |e| {
        let mut m = e.init_car_control().init_actuators();
        m.set_accel(-0.25);
        m.set_steering_angle_deg(13.0);
        m.set_curvature(0.0078125);
    });
    bench.send(Service::LongitudinalPlan, |e| {
        let mut m = e.init_longitudinal_plan();
        m.set_accels(&[0.75, 9.0][..]).unwrap();
        m.set_speeds(&[21.0, 9.0][..]).unwrap();
    });
    bench.send(Service::ModelV2, |e| {
        let line: Vec<f32> = (0..33).map(|i| i as f32).collect();
        let mut m = e.init_model_v2();
        m.reborrow().init_position().set_x(&line[..]).unwrap();
        m.init_velocity().set_x(&line.iter().map(|x| x + 0.5).collect::<Vec<_>>()[..]).unwrap();
    });
    lead(bench, true);
    bench.send(Service::ControlsState, |e| {
        let mut m = e.init_controls_state().init_lateral_control_state().init_torque_state();
        m.set_actual_lateral_accel(0.5);
        m.set_desired_lateral_accel(0.75);
        m.set_output(-0.25);
    });
    bench.send(Service::LiveParameters, |e| e.init_live_parameters().set_angle_offset_deg(-0.5));
}

fn lead(bench: &mut Bench, present: bool) {
    bench.send(Service::RadarState, |e| {
        let mut m = e.init_radar_state().init_lead_one();
        m.set_status(present);
        m.set_a_lead_k(1.5);
        m.set_v_rel(-3.0);
        m.set_a_lead(1.25);
        m.set_j_lead(0.125);
    });
}

fn plotting(mode: i32) -> Bench {
    let mut bench = Bench::driving();
    bench.builder.inputs_mut().files.settings.show_plot_mode = mode;
    bench.next();
    bench
}

fn values(bench: &mut Bench) -> Option<[Option<f32>; 3]> {
    bench.next().plot.map(|plot| plot.values)
}

#[test]
fn every_graph_shows_the_values_of_the_legacy_one() {
    for (mode, expected) in [
        (1, [Some(0.5), Some(0.75), Some(-0.25)]),
        (2, [Some(21.0), Some(20.0), Some(0.5)]),
        (3, [Some(32.0), Some(32.5), Some(0.5)]),
        (4, [Some(0.75), Some(1.5), Some(-3.0)]),
        (5, [Some(0.5), Some(1.25), Some(0.125)]),
        (6, [Some(5.0), Some(7.5), Some(-2.5)]),
        (7, [Some(12.5), Some(13.0), Some(-5.0)]),
        (8, [Some(78.125), None, None]),
    ] {
        let mut bench = plotting(mode);
        send_all(&mut bench);
        let plot = bench.next().plot.unwrap();
        assert_eq!((plot.mode, plot.values), (mode, expected));
    }
}

#[test]
fn a_graph_that_is_off_or_unknown_reads_nothing() {
    for mode in [0, -1, 9] {
        let mut bench = plotting(mode);
        send_all(&mut bench);
        assert_eq!(values(&mut bench), None, "{mode}");
    }
}

#[test]
fn another_graph_forgets_the_values_of_the_last() {
    let mut bench = plotting(1);
    send_all(&mut bench);
    assert_eq!(values(&mut bench).unwrap()[0], Some(0.5));
    bench.builder.inputs_mut().files.settings.show_plot_mode = 7;
    assert_eq!(values(&mut bench), Some([None; 3]));
    send_all(&mut bench);
    assert_eq!(values(&mut bench).unwrap()[0], Some(12.5));
}

#[test]
fn unknown_values_are_empty_and_not_zero() {
    let mut bench = plotting(5);
    send_all(&mut bench);
    lead(&mut bench, false);
    assert_eq!(values(&mut bench), Some([Some(0.5), None, None]), "앞차가 없다");
    bench.car_state(|mut m| m.set_a_ego(f32::NAN));
    assert_eq!(values(&mut bench).unwrap()[0], None);

    let mut bench = plotting(1);
    send_all(&mut bench);
    bench.send(Service::LongitudinalPlan, |e| {
        e.init_longitudinal_plan();
    });
    assert_eq!(values(&mut bench).unwrap()[1], None, "계획이 비어 있다");

    let mut bench = plotting(6);
    send_all(&mut bench);
    bench.send(Service::ControlsState, |e| {
        e.init_controls_state().init_lateral_control_state().init_angle_state();
    });
    assert_eq!(values(&mut bench), Some([None; 3]), "토크로 조향하지 않는다");
}

#[test]
fn a_silent_service_leaves_its_line_empty() {
    let mut bench = plotting(1);
    send_all(&mut bench);
    bench.next();
    let quiet = bench.after(40 * FRAME_NS).plot.unwrap();
    assert_eq!(quiet.values, [None; 3]);
    bench.car_state(|mut m| m.set_a_ego(1.0));
    assert_eq!(values(&mut bench), Some([Some(1.0), None, None]));
}

#[test]
fn only_the_small_screen_rests_while_the_cluster_is_connected() {
    for (device, shown) in [(Device::C3, true), (Device::C4, false)] {
        let mut bench = plotting(1);
        let inputs = bench.builder.inputs_mut();
        (inputs.device, inputs.files.cluster_connected) = (device, true);
        assert_eq!(bench.next().plot.is_some(), shown, "{device:?}");
    }
}
