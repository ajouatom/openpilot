use model::MonitorState;

use super::Bench;
use crate::Service;
use crate::log_capnp::driver_monitoring_state::{Builder, MonitoringPolicy};

fn watch(bench: &mut Bench, frame_id: u32, fill: impl FnOnce(Builder)) -> MonitorState {
    bench.send(Service::DriverStateV2, |e| e.init_driver_state_v2().set_frame_id(frame_id));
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
    assert_eq!(watch(&mut bench, 6, |mut m| m.set_always_on_lockout(true)), MonitorState::Warning);
    assert_eq!(
        watch(&mut bench, 7, |mut m| m.set_active_policy(MonitoringPolicy::Wheeltouch)),
        MonitorState::Wheel
    );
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
