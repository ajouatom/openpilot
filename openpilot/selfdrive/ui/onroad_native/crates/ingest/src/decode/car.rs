use capnp::Result;
use model::Sides;

use super::finite;
use crate::car_capnp::{car_control, car_output, car_params, car_state};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Gear {
    #[default]
    Unknown,
    Park,
    Drive,
    Neutral,
    Reverse,
    Sport,
    Low,
    Brake,
    Eco,
    Manual,
}

#[derive(Debug, Default)]
pub(crate) struct CarState {
    pub v_ego: f32,
    pub v_ego_cluster: f32,
    pub v_cruise_cluster: f32,
    pub gear: Gear,
    pub gear_step: i16,
    pub steering_angle_deg: f32,
    pub steering_pressed: bool,
    pub gas_pressed: bool,
    pub brake_pressed: bool,
    pub brake_lights: bool,
    pub brake_hold: bool,
    pub soft_hold: bool,
    pub carrot_cruise: bool,
    /// 자동 당근 크루즈가 고른 구간 번호. 뜻은 `car/parallax_auto.py`
    pub carrot_section: u8,
    pub can_valid: bool,
    pub can_timeout: bool,
    pub blinker: Sides<bool>,
    /// 차량 센서와 카메라를 합친 값
    pub blindspot: Sides<bool>,
    /// 둘을 나눠 적은 값을 믿을 수 있다
    pub blindspot_split: bool,
    pub blindspot_oem: Sides<bool>,
    pub blindspot_vision: Sides<bool>,
    pub lane_kinds: [i32; 2],
    /// 앞 왼쪽 · 앞 오른쪽 · 뒤 왼쪽 · 뒤 오른쪽
    pub tires: [Option<f32>; 4],
}

impl CarState {
    pub fn read(&mut self, m: car_state::Reader) -> Result<()> {
        self.v_ego = finite(m.get_v_ego()).unwrap_or_default();
        self.v_ego_cluster = finite(m.get_v_ego_cluster()).unwrap_or_default();
        self.v_cruise_cluster = finite(m.get_v_cruise_cluster()).unwrap_or_default();
        self.gear = m.get_gear_shifter().map_or(Gear::Unknown, gear);
        self.gear_step = m.get_gear_step();
        self.steering_angle_deg = finite(m.get_steering_angle_deg()).unwrap_or_default();
        self.steering_pressed = m.get_steering_pressed();
        self.gas_pressed = m.get_gas_pressed();
        self.brake_pressed = m.get_brake_pressed();
        self.brake_lights = m.get_brake_lights();
        self.brake_hold = m.get_brake_hold_active();
        self.soft_hold = m.get_soft_hold_active() != 0;
        self.carrot_cruise = m.get_carrot_cruise() != 0;
        self.carrot_section = m.get_parallax_auto_state();
        self.can_valid = m.get_can_valid();
        self.can_timeout = m.get_can_timeout();
        self.blinker = Sides::new(m.get_left_blinker(), m.get_right_blinker());
        self.blindspot = Sides::new(m.get_left_blindspot(), m.get_right_blindspot());
        self.blindspot_split = m.get_blindspot_split_sources_valid();
        self.blindspot_oem = Sides::new(m.get_left_blindspot_oem(), m.get_right_blindspot_oem());
        self.blindspot_vision = Sides::new(m.get_left_blindspot_onnx(), m.get_right_blindspot_onnx());
        self.lane_kinds = [m.get_left_lane_line().into(), m.get_right_lane_line().into()];
        let tires = m.get_tpms()?;
        self.tires = [tires.get_fl(), tires.get_fr(), tires.get_rl(), tires.get_rr()].map(finite);
        Ok(())
    }
}

const fn gear(raw: car_state::GearShifter) -> Gear {
    use car_state::GearShifter as G;
    match raw {
        G::Unknown => Gear::Unknown,
        G::Park => Gear::Park,
        G::Drive => Gear::Drive,
        G::Neutral => Gear::Neutral,
        G::Reverse => Gear::Reverse,
        G::Sport => Gear::Sport,
        G::Low => Gear::Low,
        G::Brake => Gear::Brake,
        G::Eco => Gear::Eco,
        G::Manumatic => Gear::Manual,
    }
}

#[derive(Debug, Default)]
pub(crate) struct CarControl {
    pub enabled: bool,
    pub lat_active: bool,
    pub long_active: bool,
    /// 신호에 서려고 멈춘 물체를 만들어 달라고 한 요청
    pub stop_object_requested: bool,
    /// 이번 명령에 당근 크루즈의 판단을 썼다
    pub carrot_applied: bool,
}

impl CarControl {
    pub fn read(&mut self, m: car_control::Reader) -> Result<()> {
        self.enabled = m.get_enabled();
        self.lat_active = m.get_lat_active();
        self.long_active = m.get_long_active();
        self.stop_object_requested = m.get_hud_control()?.get_signal_stop_object();
        self.carrot_applied = m.get_actuators()?.get_parallax_active();
        Ok(())
    }
}

#[derive(Debug, Default)]
pub(crate) struct CarOutput {
    pub torque: f32,
    pub stop_object_sent: bool,
}

impl CarOutput {
    pub fn read(&mut self, m: car_output::Reader) -> Result<()> {
        let output = m.get_actuators_output()?;
        self.torque = finite(output.get_torque()).unwrap_or_default();
        self.stop_object_sent = output.get_stop_object_active();
        Ok(())
    }
}

#[derive(Debug, Default)]
pub(crate) struct CarParams {
    pub max_lateral_accel: f32,
}

impl CarParams {
    pub fn read(&mut self, m: car_params::Reader) {
        self.max_lateral_accel = finite(m.get_max_lateral_accel()).unwrap_or_default();
    }
}
