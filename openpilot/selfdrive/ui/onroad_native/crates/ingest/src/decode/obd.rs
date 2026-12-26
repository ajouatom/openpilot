use arrayvec::ArrayVec;
use capnp::Result;
use model::TireReading;

use super::finite;
use crate::custom_capnp::obd_data;

#[derive(Debug, Default)]
pub(crate) struct Obd {
    pub electric: bool,
    pub pack_voltage: Option<f32>,
    pub pack_power_kw: Option<f32>,
    pub available_charge_kw: Option<f32>,
    pub available_discharge_kw: Option<f32>,
    pub battery_temp_c: Option<f32>,
    pub tires: ArrayVec<TireReading, 4>,
    /// 타이어를 마지막으로 읽은 시각
    pub tires_ns: u64,
}

impl Obd {
    /// 장치가 아직 읽지 못한 값은 NaN 으로 온다.
    pub fn read(&mut self, m: obd_data::Reader) -> Result<()> {
        self.electric = m.get_profile()?.as_bytes() == b"ev";
        self.pack_voltage = finite(m.get_pack_voltage());
        self.pack_power_kw = finite(m.get_pack_power());
        self.available_charge_kw = finite(m.get_avail_charge_power());
        self.available_discharge_kw = finite(m.get_avail_discharge_power());
        self.battery_temp_c = finite(m.get_batt_temp_max());
        self.tires_ns = m.get_tires_mono_time();
        self.tires.clear();
        self.tires.extend(m.get_tires()?.iter().take(4).map(|tire| TireReading {
            pressure_psi: finite(tire.get_pressure_psi()),
            temperature_c: finite(tire.get_temperature_c()),
        }));
        Ok(())
    }
}
