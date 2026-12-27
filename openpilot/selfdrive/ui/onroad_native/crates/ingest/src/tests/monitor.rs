use model::MonitorState;

use super::Bench;
use crate::Service;
use crate::log_capnp::driver_monitoring_state::{Builder, MonitoringPolicy};
use crate::log_capnp::driver_state_v2::{self, driver_data};

/// 선글라스 · 왼눈 확신 · 왼눈 깜박임 · 오른눈 확신 · 오른눈 깜박임
type Eyes = [f32; 5];
const SEEN: Eyes = [0.0, 0.9, 0.1, 0.9, 0.1];

fn see(mut m: driver_data::Builder, [glasses, left, left_blink, right, right_blink]: Eyes) {
    m.set_sunglasses_prob(glasses);
    m.set_left_eye_prob(left);
    m.set_left_blink_prob(left_blink);
    m.set_right_eye_prob(right);
    m.set_right_blink_prob(right_blink);
}

fn camera(bench: &mut Bench, frame_id: u32, fill: impl FnOnce(driver_state_v2::Builder)) {
    bench.send(Service::DriverStateV2, |e| {
        let mut m = e.init_driver_state_v2();
        m.set_frame_id(frame_id);
        fill(m);
    });
}

fn watch(bench: &mut Bench, frame_id: u32, fill: impl FnOnce(Builder)) -> MonitorState {
    camera(bench, frame_id, |eyes| see(eyes.init_left_driver_data(), SEEN));
    bench.send(Service::DriverMonitoringState, |e| {
        let mut m = e.init_driver_monitoring_state();
        m.set_active_policy(MonitoringPolicy::Vision);
        m.reborrow().init_vision_policy_state().set_face_detected(true);
        fill(m);
    });
    bench.next().monitor.state
}

#[test]
fn states_follow_the_legacy_order() {
    let mut bench = Bench::driving();
    bench.next();
    assert_eq!(watch(&mut bench, 1, |_| {}), MonitorState::None);
    bench.builder.inputs_mut().files.always_on_monitor = true;
    assert_eq!(watch(&mut bench, 2, |_| {}), MonitorState::Tracking);
    assert_eq!(
        watch(&mut bench, 3, |m| m.get_vision_policy_state().unwrap().set_is_distracted(true)),
        MonitorState::Warning
    );
    assert_eq!(
        watch(&mut bench, 4, |m| m.get_vision_policy_state().unwrap().set_face_detected(false)),
        MonitorState::Searching
    );
    assert_eq!(watch(&mut bench, 5, |mut m| m.set_camera_unavailable(true)), MonitorState::Wheel);
    assert_eq!(watch(&mut bench, 6, |mut m| m.set_always_on_lockout(true)), MonitorState::Lockout);
    assert_eq!(watch(&mut bench, 7, |mut m| m.set_lockout(true)), MonitorState::Lockout);
    assert_eq!(
        watch(&mut bench, 8, |mut m| m.set_active_policy(MonitoringPolicy::Wheeltouch)),
        MonitorState::Wheel
    );
}

#[test]
fn a_monitor_that_is_switched_off_does_not_look_like_waiting() {
    let mut bench = Bench::driving();
    bench.next();
    bench.builder.inputs_mut().files.always_on_monitor = true;
    let mut state = |disabled| {
        // 꺼 두면 운전자 카메라 모델의 소식은 오지 않는다.
        bench.send(Service::DriverMonitoringState, |e| {
            let mut m = e.init_driver_monitoring_state();
            m.set_dm2_disabled(disabled);
            m.set_active_policy(MonitoringPolicy::Wheeltouch);
        });
        bench.next().monitor.state
    };
    assert_eq!(state(true), MonitorState::None);
    assert_eq!(state(false), MonitorState::Waiting);
}

#[test]
fn one_known_eye_of_the_driver_is_enough() {
    let mut bench = Bench::driving();
    bench.next();
    bench.builder.inputs_mut().files.always_on_monitor = true;
    let mut frame_id = 0;
    let mut state = |right_hand_drive, left_seat, right_seat| {
        frame_id += 1;
        camera(&mut bench, frame_id, |mut m| {
            see(m.reborrow().init_left_driver_data(), left_seat);
            see(m.init_right_driver_data(), right_seat);
        });
        bench.send(Service::DriverMonitoringState, |e| {
            let mut m = e.init_driver_monitoring_state();
            m.set_is_r_h_d(right_hand_drive);
            m.set_active_policy(MonitoringPolicy::Vision);
            m.init_vision_policy_state().set_face_detected(true);
        });
        bench.next().monitor.state
    };
    const NAN: f32 = f32::NAN;
    const BLIND: Eyes = [0.0; 5];
    for (eyes, known) in [
        (SEEN, true),
        ([0.0, 0.0, 0.1, 0.9, 0.1], true),
        ([0.0, 0.9, 0.1, 0.0, 0.1], true),
        (BLIND, false),
        // 0.65 는 넘어야 하고, 선글라스는 0.9 보다 작아야 한다. 단정밀도 0.9 는 0.9 보다 작다.
        ([0.0, 0.65, 0.1, 0.65, 0.1], false),
        ([0.89, 0.66, 1.0, 0.0, 0.0], true),
        ([0.9, 1.0, 0.0, 0.0, 0.0], true),
        ([0.91, 0.9, 0.1, 0.9, 0.1], false),
        ([-0.1, 0.9, 0.1, 0.9, 0.1], false),
        ([0.0, 1.1, 0.1, 0.9, 1.1], false),
        ([NAN, 0.9, 0.1, 0.9, 0.1], false),
        ([0.0, NAN, 0.1, 0.9, NAN], false),
    ] {
        let expected = if known { MonitorState::Tracking } else { MonitorState::EyesUnknown };
        assert_eq!(state(false, eyes, BLIND), expected, "{eyes:?}");
        assert_eq!(state(true, BLIND, eyes), expected, "{eyes:?}");
    }
    assert_eq!(state(true, SEEN, BLIND), MonitorState::EyesUnknown);
}

#[test]
fn a_frozen_driver_camera_is_not_trusted() {
    let mut bench = Bench::driving();
    bench.next();
    bench.builder.inputs_mut().files.always_on_monitor = true;
    assert_eq!(watch(&mut bench, 9, |_| {}), MonitorState::Tracking);
    let last = (0..12).map(|_| watch(&mut bench, 9, |_| {})).last();
    assert_eq!(last, Some(MonitorState::Waiting));
    assert_eq!(watch(&mut bench, 10, |_| {}), MonitorState::Tracking);
    assert_eq!(bench.after(600_000_000).monitor.state, MonitorState::Waiting);
}
