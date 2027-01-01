use arrayvec::ArrayString;

use crate::Sides;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DrivingMode {
    Eco,
    Safe,
    #[default]
    Normal,
    High,
}

/// 당근 크루즈가 지금 하는 일.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CarrotCruiseState {
    #[default]
    None,
    /// 구간을 기다리거나, 구간이 정해졌지만 제어가 아직 쓰지 않음
    Waiting,
    Active,
    /// 실제로 조향까지 적용한 상태
    Steering,
}

/// 옆 차를 무엇이 잡았는지.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Blindspot {
    /// 차량 센서
    pub oem: bool,
    /// 카메라
    pub vision: bool,
}

impl Blindspot {
    pub const fn any(self) -> bool {
        self.oem || self.vision
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Car {
    pub speed_kph: f32,
    pub set_speed_kph: Option<f32>,
    pub v_ego_mps: f32,
    /// 차에서 오던 소식이 끊겼다. 나머지 값은 끊기기 전의 것이라 지금의 조향으로 보이면 안 된다
    pub lost: bool,
    pub gear: ArrayString<4>,
    pub steering_angle_deg: f32,
    pub steering_pressed: bool,
    pub blinker: Sides<bool>,
    pub blindspot: Sides<Blindspot>,
    /// 코너 레이더가 차로변경을 막는 쪽. 차량 BSD 경보와 분리한다.
    pub corner_blocked: [bool; 2],
    /// 당근이 차선을 옮기는 중. 옮기려고 기다리는 동안은 거짓이다
    pub lane_changing: bool,
    pub brake_lights: bool,
    pub brake_hold: bool,
    pub soft_hold: bool,
    pub carrot_cruise_state: CarrotCruiseState,
    /// 아직 정해지지 않았으면 없다
    pub driving_mode: Option<DrivingMode>,
    /// 차간 단계 1 ~ 4
    pub gap: Option<u8>,
    pub tires: Option<TirePressure>,
    pub obd: Option<Obd>,
}

/// 바퀴별 공기압(psi). 센서 값을 그대로 둔다.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TirePressure {
    pub front: Sides<f32>,
    pub rear: Sides<f32>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ObdProfile {
    #[default]
    Other,
    Electric,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TireReading {
    pub pressure_psi: Option<f32>,
    pub temperature_c: Option<f32>,
}

/// OBD 장치가 읽은 값.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Obd {
    pub profile: ObdProfile,
    pub pack_voltage: Option<f32>,
    pub pack_power_kw: Option<f32>,
    pub available_charge_kw: Option<f32>,
    pub available_discharge_kw: Option<f32>,
    pub battery_temp_c: Option<f32>,
    /// 앞 왼쪽 · 앞 오른쪽 · 뒤 왼쪽 · 뒤 오른쪽
    pub tires: [TireReading; 4],
}
