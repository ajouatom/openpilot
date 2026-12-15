//! Decode only the StripNet inputs with the target's generated cereal schema.
use event::Which;
use openpilot_cereal::{car_capnp::car_state, log_capnp::event};

pub const SERVICE: &str = "customReservedRawData2";
pub const LANE_CHANGE_STATES: [&str; 4] = [
    "off",
    "preLaneChange",
    "laneChangeStarting",
    "laneChangeFinishing",
];
pub const DEVICE_TYPES: [&str; 8] = [
    "unknown",
    "neo",
    "chffrAndroid",
    "chffrIos",
    "tici",
    "pc",
    "tizi",
    "mici",
];
pub const IMAGE_SENSORS: [&str; 4] = ["unknown", "ar0231", "ox03c10", "os04c10"];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Line {
    pub x: Vec<f32>,
    pub y: Vec<f32>,
    pub z: Vec<f32>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModelV2 {
    pub frame_id: u32,
    pub timestamp_eof: u64,
    pub lane_lines: Vec<Line>,
    pub lane_line_probs: Vec<f32>,
    pub lane_change_state: u16,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CarState {
    pub v_ego: f32,
    pub left_blinker: bool,
    pub right_blinker: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Calibration {
    pub cal_status: u16,
    pub rpy_calib: Vec<f32>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DeviceState {
    pub started: bool,
    pub device_type: u16,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RadarState {
    pub lead_status: bool,
    pub lead_d_rel: f32,
}

pub enum Payload {
    ModelV2(ModelV2),
    Calibration(Calibration),
    CarState(Option<CarState>),
    DeviceState(DeviceState),
    RoadCameraState { sensor: Option<u16> },
    RadarState(RadarState),
}

pub struct Event {
    pub log_mono_time: u64,
    pub valid: bool,
    pub payload: Payload,
}

pub fn parse(bytes: &[u8]) -> Option<Event> {
    let message = capnp::serialize::read_message_from_flat_slice(
        &mut &bytes[..],
        capnp::message::ReaderOptions::new(),
    )
    .ok()?;
    let event = message.get_root::<event::Reader<'_>>().ok()?;
    let valid = event.get_valid();
    let payload = match event.which().ok()? {
        Which::ModelV2(Ok(model)) if valid => {
            let lane_lines = model
                .get_lane_lines()
                .ok()?
                .iter()
                .take(3)
                .map(|line| {
                    Some(Line {
                        x: line.get_x().ok()?.iter().collect(),
                        y: line.get_y().ok()?.iter().collect(),
                        z: line.get_z().ok()?.iter().collect(),
                    })
                })
                .collect::<Option<Vec<_>>>()?;
            Payload::ModelV2(ModelV2 {
                frame_id: model.get_frame_id(),
                timestamp_eof: model.get_timestamp_eof(),
                lane_lines,
                lane_line_probs: model.get_lane_line_probs().ok()?.iter().take(3).collect(),
                lane_change_state: model.get_meta().ok()?.get_lane_change_state().ok()?.into(),
            })
        }
        Which::LiveCalibration(Ok(cal)) => Payload::Calibration(Calibration {
            cal_status: cal.get_cal_status().ok()?.into(),
            rpy_calib: cal.get_rpy_calib().ok()?.iter().collect(),
        }),
        Which::CarState(Ok(car)) => Payload::CarState(
            (valid
                && car.get_can_valid()
                && car.get_v_ego().is_finite()
                && car.get_gear_shifter().ok() != Some(car_state::GearShifter::Reverse))
            .then(|| CarState {
                v_ego: car.get_v_ego(),
                left_blinker: car.get_left_blinker(),
                right_blinker: car.get_right_blinker(),
            }),
        ),
        Which::DeviceState(Ok(device)) => Payload::DeviceState(DeviceState {
            started: valid && device.get_started(),
            device_type: device.get_device_type().ok()?.into(),
        }),
        Which::RoadCameraState(Ok(camera)) => Payload::RoadCameraState {
            sensor: if valid {
                camera.get_sensor().ok().map(u16::from)
            } else {
                None
            },
        },
        Which::RadarState(Ok(radar)) => {
            let lead = radar.get_lead_one().ok()?;
            Payload::RadarState(RadarState {
                lead_status: valid && lead.get_status() && lead.get_d_rel().is_finite(),
                lead_d_rel: lead.get_d_rel(),
            })
        }
        _ => return None,
    };
    Some(Event {
        log_mono_time: event.get_log_mono_time(),
        valid,
        payload,
    })
}

pub fn encode(packet: &[u8], stamp: u64) -> Vec<u8> {
    let mut message = capnp::message::Builder::new_default();
    let mut event = message.init_root::<event::Builder<'_>>();
    event.set_log_mono_time(stamp);
    event.set_valid(true);
    event.set_custom_reserved_raw_data2(packet);
    capnp::serialize::write_message_to_words(&message)
}
