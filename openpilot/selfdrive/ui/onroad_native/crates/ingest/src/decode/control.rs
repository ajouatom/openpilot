use capnp::Result;
use model::{AlertStatus, Line};

use super::model::read_line;
use super::{finite, number_at, read_text};
use crate::car_capnp::car_control::h_u_d_control::{AudibleAlert, VisualAlert};
use crate::log_capnp::{
    controls_state, lateral_plan, live_parameters_data, longitudinal_plan, selfdrive_state,
};

#[derive(Debug, Default)]
pub(crate) struct ControlsState {
    pub curvature: Option<f32>,
    pub desired_curvature: Option<f32>,
    /// 차가 따로 알리지 않을 때 쓰는 설정속도
    pub v_cruise: f32,
    pub active_lane_line: bool,
    pub angle_control: bool,
    /// 패럴랙스가 고른 조향을 쓰는 중
    pub parallax_steering: bool,
}

impl ControlsState {
    pub fn read(&mut self, m: controls_state::Reader) -> Result<()> {
        use controls_state::lateral_control_state::Which;
        self.curvature = finite(m.get_curvature());
        self.desired_curvature = finite(m.get_desired_curvature());
        self.v_cruise = finite(m.get_deprecated().get_v_cruise()).unwrap_or_default();
        self.active_lane_line = m.get_active_lane_line();
        self.parallax_steering = m.get_parallax_steering_active();
        self.angle_control = matches!(m.get_lateral_control_state().which()?, Which::AngleState(_));
        Ok(())
    }
}

#[derive(Debug, Default)]
pub(crate) struct SelfdriveState {
    /// 켜지기 직전이거나 운전자가 개입하는 중
    pub overriding: bool,
    pub enabled: bool,
    pub active: bool,
    pub engageable: bool,
    pub experimental_mode: bool,
    /// 차간 성향 번호. 0 부터
    pub personality: u16,
    /// 0 없음 · 1 작게 · 2 중간 · 3 화면 전체
    pub alert_size: u16,
    pub alert_status: AlertStatus,
    pub alert_kind: String,
    pub alert_text1: String,
    pub alert_text2: String,
    pub steer_required: bool,
    /// 소리나 계기판으로도 알리는 것이 없다
    pub quiet: bool,
}

impl SelfdriveState {
    pub fn read(&mut self, m: selfdrive_state::Reader) -> Result<()> {
        use selfdrive_state::OpenpilotState as S;
        self.overriding = matches!(m.get_state()?, S::PreEnabled | S::Overriding);
        self.enabled = m.get_enabled();
        self.active = m.get_active();
        self.engageable = m.get_engageable();
        self.experimental_mode = m.get_experimental_mode();
        self.personality = m.get_personality()? as u16;
        self.alert_size = m.get_alert_size()? as u16;
        self.alert_status = match m.get_alert_status()? {
            selfdrive_state::AlertStatus::Normal => AlertStatus::Normal,
            selfdrive_state::AlertStatus::UserPrompt => AlertStatus::UserPrompt,
            selfdrive_state::AlertStatus::Critical => AlertStatus::Critical,
        };
        let (visual, sound) = (m.get_alert_hud_visual(), m.get_alert_sound());
        self.steer_required = visual == Ok(VisualAlert::SteerRequired);
        self.quiet = visual == Ok(VisualAlert::None) && sound == Ok(AudibleAlert::None);
        read_text(&mut self.alert_kind, m.get_alert_type()?);
        read_text(&mut self.alert_text1, m.get_alert_text1()?);
        read_text(&mut self.alert_text2, m.get_alert_text2()?);
        Ok(())
    }
}

#[derive(Debug, Default)]
pub(crate) struct LongitudinalPlan {
    pub x_state: i32,
    pub traffic_state: i32,
    pub cruise_target: f32,
    pub desired_distance: f32,
    pub driving_mode: i32,
    pub signal_suspended: bool,
    /// 0 없음 · 1 출발 막기 · 2 준비 · 3 초록 확인
    pub assist_action: u8,
    /// 2.5초 뒤의 속도(m/s)
    pub speed_ahead: Option<f32>,
}

/// 계획의 속도 17칸 가운데 2.5초 뒤인 마지막 칸.
const AHEAD: u32 = 16;

impl LongitudinalPlan {
    pub fn read(&mut self, m: longitudinal_plan::Reader) -> Result<()> {
        self.x_state = m.get_x_state();
        self.traffic_state = m.get_traffic_state();
        self.cruise_target = finite(m.get_cruise_target()).unwrap_or_default();
        self.desired_distance = finite(m.get_desired_distance()).unwrap_or_default();
        self.driving_mode = m.get_my_driving_mode();
        self.signal_suspended = m.get_signal_detection_suspended();
        self.assist_action = m.get_signal_assist_action();
        self.speed_ahead = number_at(m.get_speeds()?, AHEAD);
        Ok(())
    }
}

#[derive(Debug, Default)]
pub(crate) struct LateralPlan {
    pub path: Line,
}

impl LateralPlan {
    pub fn read(&mut self, m: lateral_plan::Reader) -> Result<()> {
        read_line(&mut self.path, m.get_position()?)
    }
}

#[derive(Debug, Default)]
pub(crate) struct LiveParameters {
    pub roll: f32,
    pub steer_ratio: Option<f32>,
}

impl LiveParameters {
    pub fn read(&mut self, m: live_parameters_data::Reader) {
        self.roll = finite(m.get_roll()).unwrap_or_default();
        self.steer_ratio = finite(m.get_steer_ratio());
    }
}
