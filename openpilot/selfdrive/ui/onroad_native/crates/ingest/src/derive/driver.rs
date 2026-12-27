use model::MonitorState;

use super::Frame;
use crate::decode::Messages;
use crate::link::{Links, seconds_between};
use crate::service::Service as S;

/// 이보다 오래된 소식으로는 운전자를 보고 있다고 하지 않는다(초).
const MAX_AGE: f64 = 0.5;

/// 운전자 카메라의 프레임이 앞으로 나아가는지 지켜본다.
#[derive(Debug, Default)]
pub(crate) struct DriverCameraWatch {
    frame_id: u32,
    moved_ns: u64,
}

impl DriverCameraWatch {
    /// `onroad/driver_preview.py` `_render`. 같은 프레임을 되풀이해 보내면 멈춘 것이다.
    pub fn update(&mut self, msg: &Messages, link: &Links) {
        if link.updated(S::DriverStateV2) && msg.driver_camera.frame_id != self.frame_id {
            self.frame_id = msg.driver_camera.frame_id;
            self.moved_ns = link.now_ns();
        }
    }
}

/// `onroad/driver_preview.py` `draw_onroad` · `dm_preview.py` `preview_state`
pub(crate) fn monitor(frame: &Frame, watch: &DriverCameraWatch) -> MonitorState {
    let seen = &frame.msg.monitoring;
    let wanted = frame.msg.selfdrive.enabled || frame.inputs.files.always_on_monitor;
    if !frame.session.started || !wanted {
        return MonitorState::None;
    }
    let camera_moving = young(seconds_between(frame.link.now_ns(), watch.moved_ns));
    if !fresh(frame, S::DriverMonitoringState) {
        MonitorState::Waiting
    } else if seen.disabled {
        // 꺼 두면 카메라 모델도 멎는다. 기다리는 것처럼 보이면 안 된다.
        MonitorState::None
    } else if seen.lockout || seen.always_on_lockout {
        MonitorState::Lockout
    } else if seen.camera_unavailable {
        MonitorState::Wheel
    } else if !fresh(frame, S::DriverStateV2) || !camera_moving {
        MonitorState::Waiting
    } else if !seen.face_detected {
        MonitorState::Searching
    } else if seen.distracted {
        MonitorState::Warning
    } else if seen.wheel_policy {
        MonitorState::Wheel
    } else if knows_the_eyes(frame.msg) {
        MonitorState::Tracking
    } else {
        MonitorState::EyesUnknown
    }
}

/// 운전석에 앉은 사람의 눈을 하나라도 알아보았다.
fn knows_the_eyes(msg: &Messages) -> bool {
    let eyes = msg.driver_camera.eyes_known;
    if msg.monitoring.right_hand_drive { eyes.right } else { eyes.left }
}

fn fresh(frame: &Frame, service: S) -> bool {
    frame.link.healthy(service)
        && frame.link.after(service, frame.session.started_frame)
        && young(frame.link.logged_age(service))
}

fn young(age: f64) -> bool {
    (0.0..MAX_AGE).contains(&age)
}
