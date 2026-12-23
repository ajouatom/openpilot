/// openpilot 이 지금 운전에 얼마나 관여하는지.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ControlState {
    #[default]
    Disengaged,
    Engaged,
    /// 운전자가 페달이나 핸들로 개입하는 중
    Override,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Drive {
    /// 주행 화면을 쓰는 상태
    pub started: bool,
    /// 시동. 시동은 켜졌는데 `started`가 아니면 시작을 막는 이유가 있다
    pub ignition: bool,
    pub engaged: bool,
    pub state: ControlState,
    pub engageable: bool,
    pub lat_active: bool,
    pub long_active: bool,
    pub experimental_mode: bool,
    /// 종방향 계획의 상태 번호
    pub x_state: i32,
    pub alert: Option<Alert>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AlertSize {
    #[default]
    Small,
    Mid,
    Full,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AlertStatus {
    #[default]
    Normal,
    UserPrompt,
    Critical,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Alert {
    pub text1: String,
    pub text2: String,
    pub size: AlertSize,
    pub status: AlertStatus,
    /// `이벤트이름/종류`
    pub kind: String,
    /// 핸들을 잡으라는 경고
    pub steer_required: bool,
}

/// 설정속도와 다르게 달리는 까닭의 종류.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SpeedOverrideKind {
    #[default]
    Normal,
    Eco,
    Slowdown,
    VehicleNavi,
    ExternalNavi,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SpeedOverride {
    pub label: String,
    pub speed_kph: Option<f32>,
    pub kind: SpeedOverrideKind,
}

/// 조향이 힘을 얼마나 쓰는지 셈할 값.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lateral {
    /// 각도로 조향하는 차
    pub angle_control: bool,
    pub torque: f32,
    pub curvature: Option<f32>,
    pub desired_curvature: Option<f32>,
    pub roll: f32,
    pub steer_ratio: Option<f32>,
    /// 운전자가 곧 브레이크를 밟을 가능성
    pub brake_disengage: Option<f32>,
    /// 운전자가 곧 핸들로 개입할 가능성
    pub steer_override: Option<f32>,
}
