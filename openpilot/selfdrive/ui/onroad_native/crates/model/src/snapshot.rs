use crate::{
    Car, Clock, Compute, DeviceStatus, Drive, Lateral, Light, Monitor, Navigation, Plan, Road, Shell,
    Vehicle, Vision,
};

/// 사용자가 고른 표시 설정. 이름은 기존 Params 와 같다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// 속도를 km/h 로. 아니면 mph
    pub metric: bool,
    pub show_device_state: i32,
    /// 0 끔 · 1 시각과 날짜 · 2 시각 · 3 날짜
    pub show_date_time: i32,
    pub show_tpms: i32,
    /// 0 끔 · 1 속도 · 2 속도와 거리 · 3 멈춘 물체까지
    pub show_radar_info: i32,
    /// C4: 0 영상과 도로 표시 · 1 영상만 · 2 도로 표시만 · 3 둘 다 없음
    pub show_model_view: i32,
    pub show_debug_ui: bool,
    /// 디버그 그래프. 0 끔 · 1 ~ 8 그래프의 종류
    pub show_plot_mode: i32,
    pub show_tire_trajectory: bool,
    /// OBD 장치를 골라 둠
    pub obd_paired: bool,
    pub share_data: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            metric: true,
            show_device_state: 1,
            show_date_time: 1,
            show_tpms: 1,
            show_radar_info: 0,
            show_model_view: 0,
            show_debug_ui: true,
            show_plot_mode: 0,
            show_tire_trajectory: false,
            obd_paired: false,
            share_data: false,
        }
    }
}

/// 디버그 그래프에 한 번에 더하는 값.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlotSample {
    /// 설정 `ShowPlotMode`의 1 ~ 8
    pub mode: i32,
    /// 지금 모르는 값은 비운다. 줄의 뜻은 그래프마다 다르다
    pub values: [Option<f32>; 3],
}

/// 한 순간의 차와 길과 기기. 화면은 이것과 시각만 보고 그린다.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UiSnapshot {
    pub drive: Drive,
    pub car: Car,
    pub lateral: Lateral,
    pub road: Road,
    pub plan: Plan,
    pub navigation: Navigation,
    pub monitor: Monitor,
    pub device: Option<DeviceStatus>,
    pub compute: Option<Compute>,
    pub vision: Option<Vision>,
    pub gps_fix: bool,
    pub recording: bool,
    pub light: Option<Light>,
    pub clock: Clock,
    pub vehicle: Vehicle,
    pub settings: Settings,
    pub shell: Shell,
    /// 디버그 그래프를 켰을 때만 있다
    pub plot: Option<PlotSample>,
}
