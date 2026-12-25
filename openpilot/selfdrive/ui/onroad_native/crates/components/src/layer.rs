/// 화면을 이루는 컴포넌트. 디자인 시스템의 이름과 같다.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Layer {
    Camera,
    Scrim,
    RoadEdge,
    LaneLine,
    Path,
    CurveWall,
    CutIn,
    TireTrajectory,
    LeadBox,
    SecondLead,
    RadarTarget,
    FollowLine,
    StopCone,
    PhaseLabel,
    Speed,
    SetSpeed,
    SpeedReason,
    DriveMode,
    GapBar,
    StateGlow,
    CarrotMark,
    LaneGuide,
    LaneMode,
    TurnGuide,
    SpeedLimit,
    TrafficLight,
    JunctionBadge,
    Alert,
    AutoSignal,
    Blindspot,
    SideLight,
    DriverMonitor,
    Clock,
    DeviceStatus,
    LinkStatus,
    TirePressure,
    ComputeBadge,
    Plot,
    SideColumn,
    Standby,
}

impl Layer {
    pub const ALL: [(Self, &'static str); 40] = [
        (Self::Camera, "camera"),
        (Self::Scrim, "scrim"),
        (Self::RoadEdge, "road-edge"),
        (Self::LaneLine, "lane-line"),
        (Self::Path, "path"),
        (Self::CurveWall, "curve-wall"),
        (Self::CutIn, "cut-in"),
        (Self::TireTrajectory, "tire-trajectory"),
        (Self::LeadBox, "lead-box"),
        (Self::SecondLead, "second-lead"),
        (Self::RadarTarget, "radar-target"),
        (Self::FollowLine, "follow-line"),
        (Self::StopCone, "stop-cone"),
        (Self::PhaseLabel, "phase-label"),
        (Self::Speed, "speed"),
        (Self::SetSpeed, "set-speed"),
        (Self::SpeedReason, "speed-reason"),
        (Self::DriveMode, "drive-mode"),
        (Self::GapBar, "gap-bar"),
        (Self::StateGlow, "state-glow"),
        (Self::CarrotMark, "carrot-mark"),
        (Self::LaneGuide, "lane-guide"),
        (Self::LaneMode, "lane-mode"),
        (Self::TurnGuide, "turn-guide"),
        (Self::SpeedLimit, "speed-limit"),
        (Self::TrafficLight, "traffic-light"),
        (Self::JunctionBadge, "junction-badge"),
        (Self::Alert, "alert"),
        (Self::AutoSignal, "auto-signal"),
        (Self::Blindspot, "blindspot"),
        (Self::SideLight, "side-light"),
        (Self::DriverMonitor, "driver-monitor"),
        (Self::Clock, "clock"),
        (Self::DeviceStatus, "device-status"),
        (Self::LinkStatus, "link-status"),
        (Self::TirePressure, "tire-pressure"),
        (Self::ComputeBadge, "compute-badge"),
        (Self::Plot, "plot"),
        (Self::SideColumn, "side-column"),
        (Self::Standby, "standby"),
    ];

    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.iter().find(|(_, known)| *known == name).map(|(layer, _)| *layer)
    }
}

/// 그릴 컴포넌트들. 하나만 떼어 비교하거나 시험할 때 줄인다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layers {
    bits: u64,
    /// 따로 고른 것만 그리는 중. 글자가 없으므로 도로 그림을 덜어내지 않는다
    pub picked: bool,
}

impl Default for Layers {
    fn default() -> Self {
        Self { bits: u64::MAX, picked: false }
    }
}

impl Layers {
    pub fn only(layers: impl IntoIterator<Item = Layer>) -> Self {
        Self { bits: layers.into_iter().fold(0, |bits, layer| bits | 1 << layer as u8), picked: true }
    }

    pub fn without(self, layers: impl IntoIterator<Item = Layer>) -> Self {
        Self { bits: layers.into_iter().fold(self.bits, |bits, layer| bits & !(1 << layer as u8)), ..self }
    }

    pub fn has(&self, layer: Layer) -> bool {
        self.bits & 1 << layer as u8 != 0
    }
}
