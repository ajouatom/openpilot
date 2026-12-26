//! 화면이 읽는 값의 모양.
//!
//! `ingest`(기기)와 `replay`(PC)가 [`UiSnapshot`]을 채우고 `components`가 읽는다.
//! 메시지 이름이나 파일 형식은 여기에 들어오지 않는다. 값이 없으면 `None`이고, 화면이 정한 기본값은 넣지 않는다.

#![forbid(unsafe_code)]

mod car;
mod device;
mod drive;
mod guide;
mod road;
mod shell;
mod snapshot;

pub use car::{Blindspot, Car, CarrotCruiseState, DrivingMode, Obd, ObdProfile, TirePressure, TireReading};
pub use device::{Clock, Compute, ComputeState, DeviceStatus, Monitor, MonitorState, Vision};
pub use drive::{
    Alert, AlertSize, AlertStatus, ControlState, Drive, Lateral, SpeedOverride, SpeedOverrideKind,
    SystemAlert,
};
pub use guide::{
    ActiveCarrot, AssistAction, AssistColor, Indicator, IndicatorStatus, LaneGuide, Navigation, Signal,
    SignalAssist, SpeedLimits, TurnGuide,
};
pub use road::{
    Calibration, Curve, CutIn, Lead, LeadSource, Light, Line, Plan, Point3, RadarTarget, Road, RoadSensor,
    Vehicle, between,
};
pub use shell::{
    BridgeLink, ImpactFeedback, ImpactNotice, ImpactReply, ImpactToken, Network, ServerLink, Shell,
    SidebarStatus, Thermal,
};
pub use snapshot::{PlotSample, Settings, UiSnapshot};

/// 왼쪽과 오른쪽 한 쌍.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Sides<T> {
    pub left: T,
    pub right: T,
}

impl<T> Sides<T> {
    pub const fn new(left: T, right: T) -> Self {
        Self { left, right }
    }

    /// 왼쪽부터.
    pub fn each(&self) -> [&T; 2] {
        [&self.left, &self.right]
    }
}

/// 켜질 수 있는 화면. 모양은 `components`의 배치가 정한다.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Device {
    /// C3·C3X, 2160 × 1080
    #[default]
    C3,
    /// C4, 536 × 240
    C4,
}
