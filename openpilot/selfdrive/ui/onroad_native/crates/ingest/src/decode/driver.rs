use capnp::Result;

use crate::log_capnp::{driver_monitoring_state, driver_state_v2};

#[derive(Debug, Default)]
pub(crate) struct DriverMonitoring {
    pub lockout: bool,
    pub always_on_lockout: bool,
    pub camera_unavailable: bool,
    pub face_detected: bool,
    pub distracted: bool,
    /// 얼굴이 아니라 핸들을 잡았는지로 살피는 중
    pub wheel_policy: bool,
}

impl DriverMonitoring {
    pub fn read(&mut self, m: driver_monitoring_state::Reader) -> Result<()> {
        use driver_monitoring_state::MonitoringPolicy;
        let vision = m.get_vision_policy_state()?;
        self.lockout = m.get_lockout();
        self.always_on_lockout = m.get_always_on_lockout();
        self.camera_unavailable = m.get_camera_unavailable();
        self.face_detected = vision.get_face_detected();
        self.distracted = vision.get_is_distracted();
        self.wheel_policy = m.get_active_policy() == Ok(MonitoringPolicy::Wheeltouch);
        Ok(())
    }
}

/// 운전자 카메라 모델이 마지막으로 본 프레임.
#[derive(Debug, Default)]
pub(crate) struct DriverCamera {
    pub frame_id: u32,
}

impl DriverCamera {
    pub fn read(&mut self, m: driver_state_v2::Reader) {
        self.frame_id = m.get_frame_id();
    }
}
