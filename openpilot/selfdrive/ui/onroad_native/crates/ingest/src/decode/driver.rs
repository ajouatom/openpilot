use capnp::Result;
use model::Sides;

use crate::log_capnp::{driver_monitoring_state, driver_state_v2};

#[derive(Debug, Default)]
pub(crate) struct DriverMonitoring {
    /// 설정이나 CANCEL 세 번으로 꺼 두었다
    pub disabled: bool,
    pub lockout: bool,
    pub always_on_lockout: bool,
    pub camera_unavailable: bool,
    pub face_detected: bool,
    pub distracted: bool,
    /// 얼굴이 아니라 핸들을 잡았는지로 살피는 중
    pub wheel_policy: bool,
    /// 운전석이 오른쪽
    pub right_hand_drive: bool,
}

impl DriverMonitoring {
    pub fn read(&mut self, m: driver_monitoring_state::Reader) -> Result<()> {
        use driver_monitoring_state::MonitoringPolicy;
        let vision = m.get_vision_policy_state()?;
        self.disabled = m.get_dm2_disabled();
        self.lockout = m.get_lockout();
        self.always_on_lockout = m.get_always_on_lockout();
        self.camera_unavailable = m.get_camera_unavailable();
        self.face_detected = vision.get_face_detected();
        self.distracted = vision.get_is_distracted();
        self.wheel_policy = m.get_active_policy() == Ok(MonitoringPolicy::Wheeltouch);
        self.right_hand_drive = m.get_is_r_h_d();
        Ok(())
    }
}

/// 운전자 카메라 모델이 본 것.
#[derive(Debug, Default)]
pub(crate) struct DriverCamera {
    pub frame_id: u32,
    /// 왼쪽 자리와 오른쪽 자리 사람의 눈을 하나라도 알아보았다
    pub eyes_known: Sides<bool>,
}

impl DriverCamera {
    pub fn read(&mut self, m: driver_state_v2::Reader) -> Result<()> {
        self.frame_id = m.get_frame_id();
        self.eyes_known =
            Sides::new(knows_an_eye(m.get_left_driver_data()?), knows_an_eye(m.get_right_driver_data()?));
        Ok(())
    }
}

/// `dm_preview.py` `eye_expression`. 경계에 걸린 값도 파이썬과 같도록 배정밀도로 견준다.
fn knows_an_eye(m: driver_state_v2::driver_data::Reader) -> bool {
    let glasses = f64::from(m.get_sunglasses_prob());
    let known = |confidence: f32, blink: f32| {
        let (confidence, blink) = (f64::from(confidence), f64::from(blink));
        (0.0..0.9).contains(&glasses)
            && confidence > 0.65
            && confidence <= 1.0
            && (0.0..=1.0).contains(&blink)
    };
    known(m.get_left_eye_prob(), m.get_left_blink_prob())
        || known(m.get_right_eye_prob(), m.get_right_blink_prob())
}
