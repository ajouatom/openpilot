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
    pub gear: ArrayString<4>,
    pub steering_angle_deg: f32,
    pub steering_pressed: bool,
    pub blinker: Sides<bool>,
    pub blindspot: Sides<Blindspot>,
    pub brake_lights: bool,
    pub brake_hold: bool,
    pub soft_hold: bool,
    pub carrot_cruise: bool,
    pub driving_mode: DrivingMode,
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
