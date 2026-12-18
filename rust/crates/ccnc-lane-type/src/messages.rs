//! Decode only the StripNet inputs with the target's generated cereal schema.
use event::Which;
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{event, jetlink_frame_status},
};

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
    pub active_generation: Option<[u8; 32]>,
    pub lane_lines: Vec<Line>,
    pub lane_line_probs: Vec<f32>,
    pub lane_change_state: u16,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CarState {
    pub v_ego: f32,
    pub left_blinker: bool,
    pub right_blinker: bool,
    pub parked: bool,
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

// An auxiliary socket can already be live while the driving model is still
// qualifying. Missing or bad status only inhibits synthetic warmup.
fn active_generation(link: jetlink_frame_status::Reader<'_>) -> Option<[u8; 32]> {
    let ms = link.get_execution_ms();
    if link.get_source().ok()? != jetlink_frame_status::Source::Jetlink
        || link.get_phase().ok()?.as_bytes() != b"ACTIVE"
        || !link.get_validated()
        || link.get_loss_latched()
        || !(ms > 0.0 && ms < 50.0)
    {
        return None;
    }
    let generation = link.get_generation().ok()?.as_bytes();
    generation.iter().all(u8::is_ascii_hexdigit).then_some(())?;
    generation.try_into().ok()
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
                active_generation: model.get_jetlink().ok().and_then(active_generation),
                lane_lines,
                lane_line_probs: model.get_lane_line_probs().ok()?.iter().take(3).collect(),
                lane_change_state: model.get_meta().ok()?.get_lane_change_state().ok()?.into(),
            })
        }
        Which::LiveCalibration(Ok(cal)) => Payload::Calibration(Calibration {
            cal_status: cal.get_cal_status().ok()?.into(),
            rpy_calib: cal.get_rpy_calib().ok()?.iter().collect(),
        }),
        Which::CarState(Ok(car)) => {
            let gear = car.get_gear_shifter().ok();
            let v_ego = car.get_v_ego();
            Payload::CarState(
                (valid
                    && car.get_can_valid()
                    && v_ego.is_finite()
                    && gear != Some(car_state::GearShifter::Reverse))
                .then(|| CarState {
                    v_ego,
                    left_blinker: car.get_left_blinker(),
                    right_blinker: car.get_right_blinker(),
                    parked: gear == Some(car_state::GearShifter::Park)
                        && car.get_standstill()
                        && v_ego.abs() < 0.01,
                }),
            )
        }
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

#[cfg(test)]
mod tests {
    use super::*;
    use car_state::GearShifter::{Drive, Neutral, Park, Reverse, Unknown};
    use jetlink_frame_status::Source;

    #[test]
    fn only_a_valid_stationary_park_message_allows_warmup() {
        let read = |gear, standstill, speed, valid, can_valid| {
            let mut msg = capnp::message::Builder::new_default();
            let mut event = msg.init_root::<event::Builder<'_>>();
            event.set_log_mono_time(123_456_789);
            event.set_valid(valid);
            let mut car = event.init_car_state();
            car.set_gear_shifter(gear);
            car.set_standstill(standstill);
            car.set_v_ego(speed);
            car.set_can_valid(can_valid);
            let event = parse(&capnp::serialize::write_message_to_words(&msg)).unwrap();
            assert_eq!(event.log_mono_time, 123_456_789);
            let Payload::CarState(car) = event.payload else {
                panic!()
            };
            car.map(|c| c.parked)
        };
        assert_eq!(read(Park, true, 0.0, true, true), Some(true));
        assert_eq!(read(Park, true, -0.009, true, true), Some(true));
        for speed in [-0.01, 0.01, 5.0] {
            assert_eq!(read(Park, true, speed, true, true), Some(false));
        }
        for gear in [Drive, Neutral, Unknown] {
            assert_eq!(read(gear, true, 0.0, true, true), Some(false));
        }
        assert_eq!(read(Park, false, 0.0, true, true), Some(false));
        assert_eq!(read(Reverse, true, 0.0, true, true), None);
        assert_eq!(read(Park, true, 0.0, false, true), None);
        assert_eq!(read(Park, true, 0.0, true, false), None);
        assert_eq!(read(Park, true, f32::NAN, true, true), None);
    }

    #[test]
    fn only_a_healthy_active_primary_identifies_the_warmup_session() {
        let read = |source, phase: &str, validated, lost, ms, generation: &str| {
            let mut msg = capnp::message::Builder::new_default();
            let mut event = msg.init_root::<event::Builder<'_>>();
            event.set_valid(true);
            let mut status = event.init_model_v2().init_jetlink();
            status.set_source(source);
            status.set_phase(phase);
            status.set_validated(validated);
            status.set_loss_latched(lost);
            status.set_execution_ms(ms);
            status.set_generation(generation);
            let event = parse(&capnp::serialize::write_message_to_words(&msg)).unwrap();
            let Payload::ModelV2(model) = event.payload else {
                panic!()
            };
            model.active_generation
        };
        let id = "0123456789abcdef0123456789abcdef";
        assert_eq!(
            read(Source::Jetlink, "ACTIVE", true, false, 35., id).unwrap(),
            id.as_bytes()
        );
        for (source, phase, valid, lost, ms, generation) in [
            (Source::Native, "ACTIVE", true, false, 35., id),
            (Source::Jetlink, "READY", true, false, 35., id),
            (Source::Jetlink, "ACTIVE", false, false, 35., id),
            (Source::Jetlink, "ACTIVE", true, true, 35., id),
            (Source::Jetlink, "ACTIVE", true, false, 50., id),
            (Source::Jetlink, "ACTIVE", true, false, f32::NAN, id),
            (Source::Jetlink, "ACTIVE", true, false, 35., ""),
        ] {
            assert_eq!(read(source, phase, valid, lost, ms, generation), None);
        }
    }
}
