use arrayvec::ArrayVec;

/// 카메라가 본 신호.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Signal {
    #[default]
    None,
    Red,
    Green,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AssistColor {
    #[default]
    None,
    Red,
    Green,
    Amber,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AssistAction {
    #[default]
    None,
    Stop,
    Caution,
    Go,
}

/// 신호 보조가 본 색과 하려는 동작.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SignalAssist {
    pub color: AssistColor,
    pub action: AssistAction,
    pub stale: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpeedLimits {
    /// 단속 카메라 제한속도. 없으면 0
    pub camera_kph: f32,
    pub camera_kind: i32,
    /// 도로 제한속도. 없으면 0
    pub road_kph: f32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TurnGuide {
    /// 다음 회전 종류 번호. 없으면 0
    pub turn: i32,
    pub turn_distance: f32,
    pub goal_distance: f32,
    pub goal_seconds: f32,
    pub atc: String,
    pub camera_text: String,
    pub road_name: String,
    pub main_text: String,
}

/// 차로마다 갈 수 있는 방향(비트). 1 유턴 · 2 좌회전 · 4 왼쪽 앞 · 8 직진 · 16 오른쪽 앞 · 32 우회전
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LaneGuide {
    pub count: u8,
    pub turns: ArrayVec<i32, 16>,
    pub open: ArrayVec<i32, 16>,
    pub flags: ArrayVec<i32, 16>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum IndicatorStatus {
    #[default]
    Pending,
    Confirmed,
    Ended,
}

/// 자동 방향지시등 안내.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Indicator {
    pub text1: String,
    pub text2: String,
    pub status: IndicatorStatus,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ActiveCarrot {
    #[default]
    Off,
    Apm,
    Apn,
}

/// 길 안내와 신호.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Navigation {
    pub signal: Signal,
    /// 당근 쪽이 따로 본 신호. 카메라 신호가 없을 때 쓴다.
    /// 디자인 시스템의 프레임(`trafficStateCarrot`)에만 있고, 기기의 메시지에는 없어 늘 비어 있다
    pub carrot_signal: Signal,
    pub signal_paused: bool,
    pub signal_assist: Option<SignalAssist>,
    pub speed_limits: SpeedLimits,
    pub turn: Option<TurnGuide>,
    pub lanes: Option<LaneGuide>,
    pub indicator: Option<Indicator>,
    pub junction: String,
    /// 연결된 내비 이름(NAVI, vNAVI)
    pub source: String,
    pub vehicle_navi: bool,
    pub route_active: bool,
    pub active_carrot: ActiveCarrot,
    /// 지금 달리는 길 이름
    pub road_name: String,
    /// 곡선이나 램프 때문에 정한 속도
    pub curve_speed_kph: Option<f32>,
    pub curve_is_ramp: bool,
    pub speed_override: Option<crate::SpeedOverride>,
}
