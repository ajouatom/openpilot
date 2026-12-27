use capnp::{Result, struct_list};
use model::{Network, RoadSensor, Thermal};

use super::{finite, read_three};
use crate::log_capnp::live_calibration_data::{self, Status};
use crate::log_capnp::panda_state::{self, PandaType};
use crate::log_capnp::{device_state, frame_data, gps_location_data, peripheral_state};

#[derive(Debug, Default)]
pub(crate) struct DeviceState {
    pub started: bool,
    pub free_space_pct: Option<f32>,
    pub memory_pct: i8,
    /// 코어 온도의 평균. 온도를 못 읽으면 없다
    pub cpu_temp_c: Option<f32>,
    pub network: Network,
    /// 켤 점의 수 0 ~ 5
    pub signal: u8,
    pub thermal: Thermal,
    /// comma 서버가 마지막으로 답한 단조 시각. 답한 적이 없으면 0
    pub last_ping_ns: u64,
}

impl DeviceState {
    pub fn read(&mut self, m: device_state::Reader) -> Result<()> {
        use device_state::{NetworkType as N, ThermalStatus as T};
        self.started = m.get_started();
        self.free_space_pct = finite(m.get_free_space_percent());
        self.memory_pct = m.get_memory_usage_percent();
        let cores = m.get_cpu_temp_c()?;
        // 코어가 하나도 없으면 0 을 0 으로 나눠 NaN 이 된다.
        self.cpu_temp_c = finite(cores.iter().sum::<f32>() / cores.len() as f32);
        self.network = match m.get_network_type() {
            Ok(N::None) => Network::None,
            Ok(N::Wifi) => Network::Wifi,
            Ok(N::Ethernet) => Network::Ethernet,
            Ok(N::Cell2G) => Network::Cell2G,
            Ok(N::Cell3G) => Network::Cell3G,
            Ok(N::Cell4G) => Network::Cell4G,
            Ok(N::Cell5G) => Network::Cell5G,
            Err(_) => Network::Unknown,
        };
        self.signal = match m.get_network_strength() {
            Ok(strength) if strength as u8 > 0 => (strength as u8 + 1).min(5),
            _ => 0,
        };
        self.thermal = match m.get_thermal_status() {
            Ok(T::Green) => Thermal::Good,
            Ok(T::Yellow) => Thermal::Warm,
            _ => Thermal::Hot,
        };
        self.last_ping_ns = m.get_last_athena_ping_time();
        Ok(())
    }
}

/// 판다가 본 시동.
#[derive(Debug, Default)]
pub(crate) struct Ignition {
    pub on: bool,
    pub panda_known: bool,
}

impl Ignition {
    /// 판다가 아직 정해지지 않은 동안은 앞의 값을 그대로 둔다.
    pub fn read(&mut self, pandas: struct_list::Reader<panda_state::Owned>) {
        let Some(first) = pandas.try_get(0) else { return };
        self.panda_known = !matches!(first.get_panda_type(), Ok(PandaType::Unknown));
        if self.panda_known {
            self.on = pandas.iter().any(|p| p.get_ignition_line() || p.get_ignition_can());
        }
    }
}

#[derive(Debug, Default)]
pub(crate) struct Peripheral {
    pub millivolts: u32,
}

impl Peripheral {
    pub fn read(&mut self, m: peripheral_state::Reader) {
        self.millivolts = m.get_voltage();
    }
}

#[derive(Debug, Default)]
pub(crate) struct Gps {
    pub fix: bool,
}

impl Gps {
    pub fn read(&mut self, m: gps_location_data::Reader) {
        self.fix = m.get_has_fix();
    }
}

#[derive(Debug, Default)]
pub(crate) struct RoadCamera {
    pub sensor: RoadSensor,
}

impl RoadCamera {
    pub fn read(&mut self, m: frame_data::Reader) {
        use frame_data::ImageSensor as S;
        self.sensor = match m.get_sensor() {
            Ok(S::Ar0231) => RoadSensor::Ar0231,
            Ok(S::Ox03c10) => RoadSensor::Ox03c10,
            Ok(S::Os04c10) => RoadSensor::Os04c10,
            Ok(S::Unknown) | Err(_) => RoadSensor::Unknown,
        };
    }
}

/// 광각 카메라의 노출값.
#[derive(Debug, Default)]
pub(crate) struct Exposure {
    pub percent: Option<f32>,
}

impl Exposure {
    pub fn read(&mut self, m: frame_data::Reader) {
        self.percent = finite(m.get_exposure_val_percent());
    }
}

#[derive(Debug, Default)]
pub(crate) struct Calibration {
    pub calibrated: bool,
    pub rpy: Option<[f32; 3]>,
    pub wide_from_device: Option<[f32; 3]>,
    /// 바닥에서 카메라까지(m)
    pub height: Option<f32>,
}

impl Calibration {
    pub fn read(&mut self, m: live_calibration_data::Reader) -> Result<()> {
        self.calibrated = m.get_cal_status() == Ok(Status::Calibrated);
        self.rpy = read_three(m.get_rpy_calib()?);
        self.wide_from_device = read_three(m.get_wide_from_device_euler()?);
        self.height = m.get_height()?.iter().next().filter(|height| (0.5..3.0).contains(height));
        Ok(())
    }
}
