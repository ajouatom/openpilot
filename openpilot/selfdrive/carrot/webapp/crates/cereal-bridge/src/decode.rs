use std::sync::OnceLock;

use capnp::introspect::{Introspect, TypeVariant};
use capnp::message::{Reader, ReaderOptions, ReaderSegments};
use capnp::raw::get_struct_data_section;
use capnp::schema_capnp::field::Slot;
use capnp::serialize::read_message_from_flat_slice;
use capnp::traits::IntoInternalStructReader;
use carrot_protocol::stream::{Cluster, Reading};
use serde::{Deserialize, Serialize};

use crate::MAX_FRAME_BYTES;
use crate::car_capnp::car_control;
use crate::car_capnp::car_control::h_u_d_control::AudibleAlert;
use crate::car_capnp::car_state;
use crate::car_capnp::car_state::{GearShifter, button_event, cruise_state};
use crate::custom_capnp::carrot_man;
use crate::log_capnp::frame_data::ImageSensor;
use crate::log_capnp::live_calibration_data::Status;
use crate::log_capnp::{
    controls_state, device_state, event, frame_data, live_calibration_data, longitudinal_plan,
    model_data_v2, radar_state, selfdrive_state, sensor_event_data, u_i_debug,
};
use crate::scene;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Service {
    CarState,
    ControlsState,
    DeviceState,
    RoadCameraState,
    LiveCalibration,
    UiDebug,
    SelfdriveState,
    CarrotMan,
    ModelV2,
    RadarState,
    CarControl,
    LongitudinalPlan,
    Accelerometer,
}

#[derive(Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sample {
    pub log_mono_time: u64,
    pub valid: bool,
    pub value: Value,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Value {
    // Accepted from older collectors. New captures use Car.
    SpeedMps(f32),
    Car {
        v_ego: f32,
        a_ego: Option<f32>,
        steering_angle_deg: Option<f32>,
        gear_shifter: Option<String>,
        cruise_speed_mps: Option<f32>,
        #[serde(default)]
        cluster: Option<Cluster>,
        // Consumed in queue order before coalescing. Never leave the collector.
        #[serde(skip)]
        main_cruise: Vec<bool>,
    },
    UiDebug {
        recording: bool,
    },
    SelfdriveState {
        alert: u16,
        enabled: bool,
        prompt_sequence: u32,
        gap: Option<u8>,
    },
    CarrotMan {
        countdown: i32,
        speed_limit_kph: Option<i32>,
        desired_speed_kph: Option<i32>,
        desired_source: Option<String>,
        traffic_light: u8,
    },
    Controls {
        curvature: f32,
        lateral_output: Option<f32>,
        active_lane_line: Option<bool>,
    },
    CarControl {
        lat_active: bool,
        long_active: bool,
    },
    Plan {
        driving_mode: Option<u8>,
        traffic_light: u8,
        cruise_target_kph: Option<f32>,
    },
    /// Model and radar geometry, already in its browser form.
    Scene(Reading),
    Device {
        memory_usage_percent: Option<i8>,
        free_space_percent: Option<f32>,
        cpu_temp_c: Vec<Option<f32>>,
        device_type: String,
        started: bool,
    },
    RoadCamera {
        frame_id: u32,
        timestamp_sof: u64,
        timestamp_eof: u64,
        sensor: Option<String>,
    },
    LiveCalibration {
        calibrated: bool,
        /// A finished calibration whose angles are beyond the model's limits.
        #[serde(default)]
        out_of_range: bool,
        /// Roll, pitch and yaw in radians, without display rounding.
        rpy_calib: [f32; 3],
    },
    Accelerometer {
        /// Specific force forward, right and down of the device, in m/s².
        acceleration: [f32; 3],
        /// Largest change of one axis within the merged samples.
        shake: f32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DecodeError {
    TooLarge,
    Malformed,
    WrongService,
    SchemaMismatch,
    NonFinite,
}

impl From<capnp::Error> for DecodeError {
    fn from(_: capnp::Error) -> Self {
        Self::Malformed
    }
}

// Cap'n Proto defaults absent scalars to zero. Derive the required data
// length from the generated schema, including bit-packed flags.
pub(super) fn scalar_end<T: Introspect, S: Introspect>(name: &str) -> Option<usize> {
    let TypeVariant::Struct(schema) = T::introspect().which() else {
        return None;
    };
    let field = capnp::schema::StructSchema::new(schema)
        .get_field_by_name(name)
        .ok()?;
    if field.get_type() != S::introspect() {
        return None;
    }
    let Slot(slot) = field.get_proto().which().ok()? else {
        return None;
    };
    let offset = slot.get_offset() as usize;
    Some(if S::introspect() == bool::introspect() {
        offset / 8 + 1
    } else {
        (offset + 1) * size_of::<S>()
    })
}

impl Service {
    fn required_bytes(self) -> Result<usize, DecodeError> {
        static SPEED: OnceLock<Option<usize>> = OnceLock::new();
        static CURVATURE: OnceLock<Option<usize>> = OnceLock::new();
        static FREE_SPACE: OnceLock<Option<usize>> = OnceLock::new();
        static CAMERA: OnceLock<Option<usize>> = OnceLock::new();
        static STATUS: OnceLock<Option<usize>> = OnceLock::new();
        static RECORDING: OnceLock<Option<usize>> = OnceLock::new();
        static ALERT: OnceLock<Option<usize>> = OnceLock::new();
        static COUNTDOWN: OnceLock<Option<usize>> = OnceLock::new();
        static MODEL: OnceLock<Option<usize>> = OnceLock::new();
        static RADAR: OnceLock<Option<usize>> = OnceLock::new();
        static ACTIVE: OnceLock<Option<usize>> = OnceLock::new();
        static MODE: OnceLock<Option<usize>> = OnceLock::new();
        static STAMP: OnceLock<Option<usize>> = OnceLock::new();
        match self {
            Self::CarState => SPEED.get_or_init(|| scalar_end::<car_state::Owned, f32>("vEgo")),
            Self::ControlsState => {
                CURVATURE.get_or_init(|| scalar_end::<controls_state::Owned, f32>("curvature"))
            }
            Self::DeviceState => FREE_SPACE
                .get_or_init(|| scalar_end::<device_state::Owned, f32>("freeSpacePercent")),
            Self::RoadCameraState => CAMERA.get_or_init(|| {
                Some(
                    scalar_end::<frame_data::Owned, u32>("frameId")?
                        .max(scalar_end::<frame_data::Owned, u64>("timestampSof")?)
                        .max(scalar_end::<frame_data::Owned, u64>("timestampEof")?),
                )
            }),
            Self::LiveCalibration => STATUS
                .get_or_init(|| scalar_end::<live_calibration_data::Owned, Status>("calStatus")),
            Self::UiDebug => {
                RECORDING.get_or_init(|| scalar_end::<u_i_debug::Owned, bool>("recording"))
            }
            Self::SelfdriveState => ALERT.get_or_init(|| {
                Some(
                    scalar_end::<selfdrive_state::Owned, AudibleAlert>("alertSound")?
                        .max(scalar_end::<selfdrive_state::Owned, bool>("enabled")?),
                )
            }),
            Self::CarrotMan => {
                COUNTDOWN.get_or_init(|| scalar_end::<carrot_man::Owned, i32>("leftSec"))
            }
            Self::ModelV2 => {
                MODEL.get_or_init(|| scalar_end::<model_data_v2::Owned, u32>("frameId"))
            }
            Self::RadarState => {
                RADAR.get_or_init(|| scalar_end::<radar_state::Owned, u64>("mdMonoTime"))
            }
            Self::CarControl => {
                ACTIVE.get_or_init(|| scalar_end::<car_control::Owned, bool>("longActive"))
            }
            Self::LongitudinalPlan => {
                MODE.get_or_init(|| scalar_end::<longitudinal_plan::Owned, i32>("myDrivingMode"))
            }
            Self::Accelerometer => {
                STAMP.get_or_init(|| scalar_end::<sensor_event_data::Owned, i64>("timestamp"))
            }
        }
        .ok_or(DecodeError::SchemaMismatch)
    }

    fn check_data<'a>(self, payload: impl IntoInternalStructReader<'a>) -> Result<(), DecodeError> {
        if get_struct_data_section(payload).len() < self.required_bytes()? {
            return Err(DecodeError::SchemaMismatch);
        }
        Ok(())
    }
}

fn measurement<'a, T: IntoInternalStructReader<'a> + Copy>(
    payload: T,
    service: Service,
    read: impl FnOnce(T) -> f32,
) -> Result<f32, DecodeError> {
    service.check_data(payload)?;
    let value = read(payload);
    if !value.is_finite() {
        return Err(DecodeError::NonFinite);
    }
    Ok(value)
}

// Preserve the wire spelling (including camelCase) of the pinned enum.
fn enum_name(value: capnp::dynamic_value::Reader<'_>) -> Result<String, DecodeError> {
    let capnp::dynamic_value::Reader::Enum(kind) = value else {
        return Err(DecodeError::SchemaMismatch);
    };
    let name = kind
        .get_enumerant()?
        .ok_or(DecodeError::SchemaMismatch)?
        .get_proto()
        .get_name()?;
    if name.len() > 32 {
        return Err(DecodeError::TooLarge);
    }
    Ok(name
        .to_str()
        .map_err(|_| DecodeError::SchemaMismatch)?
        .to_owned())
}

fn car_value(car: car_state::Reader<'_>) -> Result<Value, DecodeError> {
    static ACCEL: OnceLock<Option<usize>> = OnceLock::new();
    static STEERING: OnceLock<Option<usize>> = OnceLock::new();
    static CRUISE: OnceLock<Option<usize>> = OnceLock::new();
    let v_ego = measurement(car, Service::CarState, |c| c.get_v_ego())?;
    let len = get_struct_data_section(car).len();
    let a_ego = ACCEL
        .get_or_init(|| scalar_end::<car_state::Owned, f32>("aEgo"))
        .filter(|end| len >= *end)
        .map(|_| car.get_a_ego())
        .filter(|v| v.is_finite());
    let steering_angle_deg = STEERING
        .get_or_init(|| scalar_end::<car_state::Owned, f32>("steeringAngleDeg"))
        .filter(|end| len >= *end && !car.get_vehicle_sensors_invalid())
        .map(|_| car.get_steering_angle_deg())
        .filter(|v| v.is_finite());
    // The enum's default for an absent slot is Unknown.
    let gear_shifter = match car.get_gear_shifter() {
        Ok(GearShifter::Unknown) | Err(_) => None,
        Ok(gear) => Some(enum_name(gear.into())?),
    };
    let cruise_speed_mps = if car.has_cruise_state() {
        let cruise = car.get_cruise_state()?;
        CRUISE
            .get_or_init(|| scalar_end::<cruise_state::Owned, f32>("speed"))
            .filter(|end| cruise.get_enabled() && get_struct_data_section(cruise).len() >= *end)
            .map(|_| cruise.get_speed())
            .filter(|v| v.is_finite() && *v >= 0.0)
    } else {
        None
    };
    let events = car.get_button_events()?;
    if events.len() > 32 {
        return Err(DecodeError::TooLarge);
    }
    let main_cruise = events
        .iter()
        .filter(|event| event.get_type() == Ok(button_event::Type::MainCruise))
        .map(|event| event.get_pressed())
        .collect();
    Ok(Value::Car {
        v_ego,
        a_ego,
        steering_angle_deg,
        gear_shifter,
        cruise_speed_mps,
        cluster: scene::cluster(car)?,
        main_cruise,
    })
}

fn device_value(device: device_state::Reader<'_>) -> Result<Value, DecodeError> {
    static MEMORY: OnceLock<Option<usize>> = OnceLock::new();
    let free = measurement(device, Service::DeviceState, |d| d.get_free_space_percent())?;
    let memory_end = MEMORY
        .get_or_init(|| scalar_end::<device_state::Owned, i8>("memoryUsagePercent"))
        .ok_or(DecodeError::SchemaMismatch)?;
    let memory_usage_percent = (get_struct_data_section(device).len() >= memory_end)
        .then(|| device.get_memory_usage_percent())
        .filter(|v| (0..=100).contains(v));
    let kind = device
        .get_device_type()
        .map_err(|_| DecodeError::SchemaMismatch)?;
    let device_type = enum_name(kind.into())?;
    let temperatures = device.get_cpu_temp_c()?;
    if temperatures.len() > 32 {
        return Err(DecodeError::TooLarge);
    }
    Ok(Value::Device {
        memory_usage_percent,
        free_space_percent: (0.0..=100.0).contains(&free).then_some(free),
        cpu_temp_c: temperatures
            .iter()
            .map(|v| v.is_finite().then_some(v))
            .collect(),
        device_type,
        started: device.get_started(),
    })
}

fn camera_value(camera: frame_data::Reader<'_>, log_mono_time: u64) -> Result<Value, DecodeError> {
    Service::RoadCameraState.check_data(camera)?;
    let timestamp_sof = camera.get_timestamp_sof();
    let timestamp_eof = camera.get_timestamp_eof();
    if timestamp_sof == 0 || timestamp_sof > timestamp_eof || timestamp_eof > log_mono_time {
        return Err(DecodeError::Malformed);
    }
    Ok(Value::RoadCamera {
        frame_id: camera.get_frame_id(),
        timestamp_sof,
        timestamp_eof,
        // An older camera without the field reads as the unknown sensor.
        sensor: match camera.get_sensor() {
            Ok(ImageSensor::Unknown) | Err(_) => None,
            Ok(sensor) => Some(enum_name(sensor.into())?),
        },
    })
}

fn calibration_value(calibration: live_calibration_data::Reader<'_>) -> Result<Value, DecodeError> {
    Service::LiveCalibration.check_data(calibration)?;
    let status = calibration
        .get_cal_status()
        .map_err(|_| DecodeError::SchemaMismatch)?;
    let angles = calibration.get_rpy_calib()?;
    if angles.len() != 3 {
        return Err(DecodeError::SchemaMismatch);
    }
    let rpy_calib = [angles.get(0), angles.get(1), angles.get(2)];
    if !rpy_calib.into_iter().all(f32::is_finite) {
        return Err(DecodeError::NonFinite);
    }
    Ok(Value::LiveCalibration {
        calibrated: status == Status::Calibrated,
        out_of_range: status == Status::Invalid,
        rpy_calib,
    })
}

// The chip axes in the device frame, as locationd reads them.
fn acceleration_value(event: sensor_event_data::Reader<'_>) -> Result<Value, DecodeError> {
    Service::Accelerometer.check_data(event)?;
    let Ok(sensor_event_data::Acceleration(sample)) = event.which() else {
        return Err(DecodeError::SchemaMismatch);
    };
    let chip = sample?.get_v()?;
    if chip.len() != 3 {
        return Err(DecodeError::SchemaMismatch);
    }
    let acceleration = [-chip.get(2), -chip.get(1), -chip.get(0)];
    if !acceleration.into_iter().all(f32::is_finite) {
        return Err(DecodeError::NonFinite);
    }
    Ok(Value::Accelerometer {
        acceleration,
        shake: 0.,
    })
}

pub(super) fn read_frame(bytes: &[u8]) -> Result<Reader<impl ReaderSegments>, DecodeError> {
    read_bounded_frame(bytes, MAX_FRAME_BYTES)
}

pub(super) fn read_bounded_frame(
    mut bytes: &[u8],
    limit: usize,
) -> Result<Reader<impl ReaderSegments>, DecodeError> {
    if bytes.len() > limit {
        return Err(DecodeError::TooLarge);
    }
    let options = ReaderOptions {
        // Validate the entire tree once before visiting the selected payload.
        traversal_limit_in_words: Some(2 * limit / 8),
        nesting_limit: 16,
    };
    let message = read_message_from_flat_slice(&mut bytes, options)?;
    if !bytes.is_empty() {
        return Err(DecodeError::Malformed);
    }
    Ok(message)
}

pub fn decode(service: Service, bytes: &[u8]) -> Result<Sample, DecodeError> {
    decode_capture(service, bytes, false)
}

pub(super) fn decode_capture(
    service: Service,
    bytes: &[u8],
    require_started: bool,
) -> Result<Sample, DecodeError> {
    let message = read_frame(bytes)?;
    let root = message.get_root::<event::Reader>()?;
    let log_mono_time = root.get_log_mono_time();
    if log_mono_time == 0 {
        return Err(DecodeError::Malformed);
    }
    root.total_size()?;
    let mut valid = root.get_valid();
    let payload = root.which().map_err(|_| DecodeError::SchemaMismatch)?;
    let value = match (service, payload) {
        (Service::CarState, event::CarState(car)) => car_value(car?)?,
        (Service::ControlsState, event::ControlsState(controls)) => {
            let controls = controls?;
            let curvature = measurement(controls, service, |c| c.get_curvature())?;
            scene::controls(controls, curvature)?
        }
        (Service::DeviceState, event::DeviceState(device)) => {
            let device = device?;
            if require_started {
                // A legacy payload can have free space but no started bit.
                // Invalidate immediately rather than projecting offroad.
                let end = scalar_end::<device_state::Owned, bool>("started")
                    .ok_or(DecodeError::SchemaMismatch)?;
                valid &= get_struct_data_section(device).len() >= end;
            }
            device_value(device)?
        }
        (Service::RoadCameraState, event::RoadCameraState(camera)) => {
            camera_value(camera?, log_mono_time)?
        }
        (Service::LiveCalibration, event::LiveCalibration(calibration)) => {
            calibration_value(calibration?)?
        }
        (Service::UiDebug, event::UiDebug(ui)) => {
            let ui = ui?;
            service.check_data(ui)?;
            Value::UiDebug {
                recording: ui.get_recording(),
            }
        }
        (Service::SelfdriveState, event::SelfdriveState(state)) => {
            let state = state?;
            service.check_data(state)?;
            Value::SelfdriveState {
                alert: state
                    .get_alert_sound()
                    .map_err(|_| DecodeError::SchemaMismatch)? as u16,
                enabled: state.get_enabled(),
                prompt_sequence: 0,
                gap: state.get_personality().ok().map(|v| v as u8 + 1),
            }
        }
        (Service::CarrotMan, event::CarrotMan(carrot)) => {
            let carrot = carrot?;
            service.check_data(carrot)?;
            scene::carrot_man(carrot)?
        }
        (Service::ModelV2, event::ModelV2(model)) => {
            let model = model?;
            service.check_data(model)?;
            scene::model(model)?
        }
        (Service::RadarState, event::RadarState(radar)) => {
            let radar = radar?;
            service.check_data(radar)?;
            scene::radar(radar)?
        }
        (Service::CarControl, event::CarControl(control)) => {
            let control = control?;
            service.check_data(control)?;
            Value::CarControl {
                lat_active: control.get_lat_active(),
                long_active: control.get_long_active(),
            }
        }
        (Service::LongitudinalPlan, event::LongitudinalPlan(plan)) => {
            let plan = plan?;
            service.check_data(plan)?;
            scene::plan(plan)
        }
        (Service::Accelerometer, event::Accelerometer(event)) => acceleration_value(event?)?,
        _ => return Err(DecodeError::WrongService),
    };
    Ok(Sample {
        log_mono_time,
        valid,
        value,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log_capnp::init_data::DeviceType;
    use capnp::traits::HasStructSize;
    use capnp::{message::Builder, serialize::write_message_to_words};

    const TIME: u64 = 9_876_543_210;
    // Single-segment fixture: segment table, root pointer, Event data, union pointer.
    const PAYLOAD: usize = 16 + event::Builder::STRUCT_SIZE.data as usize * 8;

    fn frame(service: Service, value: f32, valid: bool) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(TIME);
        root.set_valid(valid);
        match service {
            Service::CarState => root.init_car_state().set_v_ego(value),
            Service::ControlsState => root.init_controls_state().set_curvature(value),
            Service::DeviceState => root.init_device_state().set_free_space_percent(value),
            Service::RoadCameraState => {
                let mut camera = root.init_road_camera_state();
                camera.set_frame_id(0);
                camera.set_timestamp_sof(TIME - 2);
                camera.set_timestamp_eof(TIME - 1);
                camera.set_sensor(ImageSensor::Os04c10);
            }
            Service::LiveCalibration => {
                let mut calibration = root.init_live_calibration();
                calibration.set_cal_status(Status::Calibrated);
                calibration.set_rpy_calib(&[value, 0., -0.03][..]).unwrap();
            }
            Service::UiDebug => root.init_ui_debug().set_recording(value != 0.),
            Service::SelfdriveState => {
                let mut state = root.init_selfdrive_state();
                state.set_alert_sound(AudibleAlert::WarningImmediate);
                state.set_enabled(value != 0.);
            }
            Service::CarrotMan => root.init_carrot_man().set_left_sec(value as i32),
            Service::ModelV2 => scene_model(root.init_model_v2(), value),
            Service::RadarState => scene_radar(root.init_radar_state(), value),
            Service::CarControl => root.init_car_control().set_lat_active(value != 0.),
            Service::LongitudinalPlan => {
                let mut plan = root.init_longitudinal_plan();
                plan.set_my_driving_mode(value as i32);
                plan.set_traffic_state(1);
                plan.set_cruise_target(72.);
            }
            Service::Accelerometer => {
                let mut event = root.init_accelerometer();
                event.set_timestamp(TIME as i64);
                event
                    .init_acceleration()
                    .set_v(&[9.8, 0.2, value][..])
                    .unwrap();
            }
        }
        write_message_to_words(&message)
    }

    /// Seven straight lines with the model's own 33 points, up to 192 m ahead.
    fn scene_model(mut model: model_data_v2::Builder<'_>, value: f32) {
        let fill = |mut line: crate::log_capnp::x_y_z_t_data::Builder<'_>, y: f32| {
            let points: Vec<_> = (0..33).map(|i| 192. * (i as f32 / 32.).powi(2)).collect();
            line.set_x(&points[..]).unwrap();
            line.set_y(&[y; 33][..]).unwrap();
            line.set_z(&[1.2204; 33][..]).unwrap();
        };
        model.set_frame_id(7);
        fill(model.reborrow().init_position(), value);
        let mut lanes = model.reborrow().init_lane_lines(4);
        for (i, y) in [-5.4, -1.8, 1.8, 5.4].into_iter().enumerate() {
            fill(lanes.reborrow().get(i as u32), y);
        }
        model
            .set_lane_line_probs(&[0.1, 0.9, 0.8, 0.05][..])
            .unwrap();
        let mut edges = model.reborrow().init_road_edges(2);
        fill(edges.reborrow().get(0), -7.);
        fill(edges.reborrow().get(1), 7.);
        model.set_road_edge_stds(&[0.2, 0.4][..]).unwrap();
        let mut lead = model.init_leads_v3(1).get(0);
        lead.set_prob(0.75);
        lead.set_x(&[41.5, 42.][..]).unwrap();
    }

    fn scene_radar(mut radar: radar_state::Builder<'_>, value: f32) {
        radar.set_md_mono_time(TIME);
        let fill = |mut lead: radar_state::lead_data::Builder<'_>, d_rel: f32, status| {
            lead.set_d_rel(d_rel);
            lead.set_y_rel(0.5);
            lead.set_v_lead_k(value);
            lead.set_radar(true);
            lead.set_radar_track_id(4);
            lead.set_status(status);
        };
        fill(radar.reborrow().init_lead_one(), 40., true);
        fill(radar.reborrow().init_lead_two(), 60., false);
        let mut left = radar.reborrow().init_leads_left(2);
        fill(left.reborrow().get(0), 30., true);
        fill(left.reborrow().get(1), f32::NAN, true);
        fill(radar.init_leads_center(1).get(0), 20., true);
    }

    fn parked() -> Cluster {
        Cluster {
            speed_mps: Some(0.),
            set_speed_kph: None,
            gear_step: None,
            left_blinker: false,
            right_blinker: false,
            left_blindspot: false,
            right_blindspot: false,
            brake_lights: false,
            left_lane_line: 0,
            right_lane_line: 0,
            lane_mode: false,
            fuel: None,
            urea: None,
            tires_psi: [None; 4],
            ev_active: false,
        }
    }

    fn controls(curvature: f32, active_lane_line: Option<bool>) -> Value {
        Value::Controls {
            curvature,
            lateral_output: None,
            active_lane_line,
        }
    }

    #[test]
    fn a_full_model_frame_fits_one_datagram_and_stops_at_the_drawn_distance() {
        let decoded = |value| decode(Service::ModelV2, &frame(Service::ModelV2, value, true));
        let sample = decoded(-0.12345).unwrap();
        let Value::Scene(Reading::Model {
            frame_id,
            path,
            lane_lines,
            lane_line_probs,
            road_edges,
            road_edge_stds,
            lead,
        }) = &sample.value
        else {
            panic!()
        };
        assert_eq!(*frame_id, 7);
        assert_eq!((path.y[0], path.z[0]), (-0.123, 1.22));
        let last = path.x.len() - 1;
        assert!(path.x[last] > 100. && path.x[last - 1] <= 100.);
        assert_eq!(lane_lines.len(), 4);
        assert_eq!(lane_line_probs, &[0.1, 0.9, 0.8, 0.05]);
        assert_eq!((road_edges.len(), road_edge_stds.len()), (2, 2));
        assert_eq!(lead.as_ref().map(|v| (v.prob, v.x)), Some((0.75, 41.5)));
        let json = serde_json::to_vec(&crate::Capture {
            received_ns: u64::MAX,
            sample,
        })
        .unwrap();
        assert!(json.len() < crate::MAX_CAPTURE_BYTES / 2, "{}", json.len());
        assert_eq!(decoded(f32::NAN), Err(DecodeError::NonFinite));
    }

    #[test]
    fn a_line_with_missing_coordinates_or_scores_is_refused() {
        for short in ["y", "probs"] {
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_log_mono_time(TIME);
            let mut model = root.init_model_v2();
            let mut line = model.reborrow().init_lane_lines(1).get(0);
            line.set_x(&[1., 2.][..]).unwrap();
            line.set_y(&[0.; 2][..if short == "y" { 1 } else { 2 }])
                .unwrap();
            line.set_z(&[1.2; 2][..]).unwrap();
            if short != "probs" {
                model.set_lane_line_probs(&[1.][..]).unwrap();
            }
            assert_eq!(
                decode(Service::ModelV2, &write_message_to_words(&message)),
                Err(DecodeError::SchemaMismatch)
            );
        }
    }

    #[test]
    fn radar_keeps_only_tracked_vehicles_nearest_first() {
        let sample = decode(Service::RadarState, &frame(Service::RadarState, 12., true)).unwrap();
        let Value::Scene(Reading::Radar {
            lead_one,
            lead_two,
            tracks,
        }) = sample.value
        else {
            panic!()
        };
        assert_eq!(lead_one.map(|v| (v.d_rel, v.v_lead)), Some((40., 12.)));
        assert_eq!(lead_two, None);
        let distances: Vec<_> = tracks.iter().map(|v| v.d_rel).collect();
        assert_eq!(distances, [20., 30.]);
    }

    #[test]
    fn cluster_reads_the_set_speed_the_driver_sees_and_ignores_absent_sensors() {
        for (available, shown, cruise, expected) in [
            (true, 80., 20., Some(80.)),
            (true, 255., 20., Some(72.)),
            (false, 80., 20., None),
        ] {
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_log_mono_time(TIME);
            let mut car = root.init_car_state();
            car.set_v_cruise_cluster(shown);
            car.set_v_ego_cluster(12.);
            car.set_gear_shifter(GearShifter::Drive);
            car.set_gear_step(3);
            car.set_fuel_gauge(0.4);
            car.set_left_lane_line(21);
            let mut tires = car.reborrow().init_tpms();
            tires.set_fl(35.4);
            tires.set_rr(255.);
            let mut state = car.init_cruise_state();
            state.set_available(available);
            state.set_speed(cruise);
            let bytes = write_message_to_words(&message);
            let Value::Car { cluster, .. } = decode(Service::CarState, &bytes).unwrap().value
            else {
                panic!()
            };
            assert_eq!(
                cluster,
                Some(Cluster {
                    speed_mps: Some(12.),
                    set_speed_kph: expected,
                    gear_step: Some(3),
                    fuel: Some(0.4),
                    left_lane_line: 21,
                    tires_psi: [Some(35.4), None, None, None],
                    ..parked()
                })
            );
        }
    }

    #[test]
    fn carrot_limits_prefer_the_camera_and_skip_speed_bumps() {
        for (kind, limit, expected) in [(1, 60, Some(60)), (22, 30, Some(80)), (1, 0, Some(80))] {
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_log_mono_time(TIME);
            let mut carrot = root.init_carrot_man();
            carrot.set_x_spd_type(kind);
            carrot.set_x_spd_limit(limit);
            carrot.set_n_road_limit_speed(80);
            carrot.set_desired_speed(50);
            carrot.set_desired_source("cam");
            carrot.set_traffic_state(2);
            assert_eq!(
                decode(Service::CarrotMan, &write_message_to_words(&message))
                    .unwrap()
                    .value,
                Value::CarrotMan {
                    countdown: 0,
                    speed_limit_kph: expected,
                    desired_speed_kph: Some(50),
                    desired_source: Some("cam".into()),
                    traffic_light: 2,
                }
            );
        }
    }

    fn device_frame(memory: i8, free: f32, temperatures: &[f32]) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_log_mono_time(TIME);
        let mut device = root.init_device_state();
        device.set_free_space_percent(free);
        device.set_memory_usage_percent(memory);
        device.set_device_type(DeviceType::ChffrAndroid);
        device.set_started(true);
        device.set_cpu_temp_c(temperatures).unwrap();
        write_message_to_words(&message)
    }

    fn basic_device(free: f32, memory: Option<i8>) -> Value {
        Value::Device {
            memory_usage_percent: memory,
            free_space_percent: Some(free),
            cpu_temp_c: vec![],
            device_type: "unknown".into(),
            started: false,
        }
    }

    #[test]
    fn car_sensors_keep_units_and_drop_invalid_or_disabled_values_independently() {
        for (enabled, speed, expected_speed) in [
            (true, 20., Some(20.)),
            (true, 0., Some(0.)),
            (false, 20., None),
            (true, f32::INFINITY, None),
            (true, -1., None),
        ] {
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_log_mono_time(TIME);
            let mut car = root.init_car_state();
            car.set_v_ego(12.5);
            car.set_a_ego(if enabled { -1.25 } else { f32::NAN });
            car.set_steering_angle_deg(15.5);
            car.set_vehicle_sensors_invalid(!enabled);
            car.set_gear_shifter(GearShifter::Drive);
            let mut cruise = car.init_cruise_state();
            cruise.set_enabled(enabled);
            cruise.set_speed(speed);
            let bytes = write_message_to_words(&message);
            assert_eq!(
                decode(Service::CarState, &bytes).unwrap().value,
                Value::Car {
                    v_ego: 12.5,
                    a_ego: enabled.then_some(-1.25),
                    steering_angle_deg: enabled.then_some(15.5),
                    gear_shifter: Some("drive".into()),
                    cruise_speed_mps: expected_speed,
                    // The set speed needs an available cruise, like the car's own.
                    // A moving car with an unset cluster speed must not read as standing.
                    cluster: Some(Cluster {
                        speed_mps: None,
                        ..parked()
                    }),
                    main_cruise: vec![],
                }
            );
        }
    }

    #[test]
    fn main_cruise_edges_stay_ordered_and_private() {
        let read = |count| {
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_log_mono_time(TIME);
            let mut events = root.init_car_state().init_button_events(count);
            for i in [0, 2, 3] {
                let mut event = events.reborrow().get(i);
                event.set_type(button_event::Type::MainCruise);
                event.set_pressed(i != 2);
            }
            decode(Service::CarState, &write_message_to_words(&message))
        };
        let sample = read(4).unwrap();
        let Value::Car { main_cruise, .. } = &sample.value else {
            panic!()
        };
        assert_eq!(main_cruise, &[true, false, true]);
        let json = serde_json::to_value(sample).unwrap();
        assert!(json["value"]["Car"].get("main_cruise").is_none());
        assert_eq!(read(33), Err(DecodeError::TooLarge));
    }

    #[test]
    fn missing_drive_tool_fields_cannot_report_idle() {
        for service in [
            Service::UiDebug,
            Service::SelfdriveState,
            Service::CarrotMan,
            Service::ModelV2,
            Service::RadarState,
            Service::CarControl,
            Service::LongitudinalPlan,
            Service::Accelerometer,
        ] {
            let mut bytes = frame(service, 1., true);
            bytes[PAYLOAD..PAYLOAD + 8].fill(0);
            assert_eq!(decode(service, &bytes), Err(DecodeError::SchemaMismatch));
        }
        let service = Service::SelfdriveState;
        let mut bytes = frame(service, 1., true);
        let start = PAYLOAD + event::Builder::STRUCT_SIZE.pointers as usize * 8;
        let end = start + scalar_end::<selfdrive_state::Owned, AudibleAlert>("alertSound").unwrap();
        bytes[end - 2..end].fill(0xff);
        assert_eq!(decode(service, &bytes), Err(DecodeError::SchemaMismatch));
    }

    #[test]
    fn reads_each_service_and_preserves_validity() {
        for (service, value, expected) in [
            (
                Service::CarState,
                0.0,
                Value::Car {
                    v_ego: 0.0,
                    a_ego: Some(0.0),
                    steering_angle_deg: Some(0.0),
                    gear_shifter: None,
                    cruise_speed_mps: None,
                    cluster: Some(parked()),
                    main_cruise: vec![],
                },
            ),
            (Service::UiDebug, 1., Value::UiDebug { recording: true }),
            (
                Service::SelfdriveState,
                1.,
                Value::SelfdriveState {
                    alert: 5,
                    enabled: true,
                    prompt_sequence: 0,
                    gap: Some(1),
                },
            ),
            (
                Service::CarrotMan,
                -1.,
                Value::CarrotMan {
                    countdown: -1,
                    speed_limit_kph: None,
                    desired_speed_kph: None,
                    desired_source: None,
                    traffic_light: 0,
                },
            ),
            (
                Service::CarControl,
                1.,
                Value::CarControl {
                    lat_active: true,
                    long_active: false,
                },
            ),
            (
                Service::LongitudinalPlan,
                4.,
                Value::Plan {
                    driving_mode: Some(4),
                    traffic_light: 1,
                    cruise_target_kph: Some(72.),
                },
            ),
            (
                Service::ControlsState,
                -0.125,
                controls(-0.125, Some(false)),
            ),
            (Service::DeviceState, 34.5, basic_device(34.5, Some(0))),
            (
                Service::RoadCameraState,
                0.,
                Value::RoadCamera {
                    frame_id: 0,
                    timestamp_sof: TIME - 2,
                    timestamp_eof: TIME - 1,
                    sensor: Some("os04c10".into()),
                },
            ),
            (
                Service::LiveCalibration,
                0.01,
                Value::LiveCalibration {
                    calibrated: true,
                    out_of_range: false,
                    rpy_calib: [0.01, 0., -0.03],
                },
            ),
            (
                Service::Accelerometer,
                -0.5,
                Value::Accelerometer {
                    acceleration: [0.5, -0.2, -9.8],
                    shake: 0.,
                },
            ),
        ] {
            for valid in [false, true] {
                let mut bytes = vec![0];
                bytes.extend(frame(service, value, valid));
                let sample = decode(service, &bytes[1..]).unwrap();
                assert_eq!(sample.log_mono_time, TIME);
                assert_eq!(sample.valid, valid);
                assert_eq!(sample.value, expected);
            }
        }
    }

    #[test]
    fn rejects_incomplete_or_inconsistent_camera_times() {
        let service = Service::RoadCameraState;
        for (sof, eof) in [(0, TIME), (TIME, TIME - 1), (TIME, TIME + 1)] {
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_log_mono_time(TIME);
            let mut camera = root.init_road_camera_state();
            camera.set_timestamp_sof(sof);
            camera.set_timestamp_eof(eof);
            assert_eq!(
                decode(service, &write_message_to_words(&message)),
                Err(DecodeError::Malformed)
            );
        }
        let mut bytes = frame(service, 0., true);
        bytes[PAYLOAD..PAYLOAD + 8].fill(0);
        assert_eq!(decode(service, &bytes), Err(DecodeError::SchemaMismatch));
    }

    #[test]
    fn live_calibration_requires_a_known_status_and_three_finite_radians() {
        let service = Service::LiveCalibration;
        let read = |status, angles: &[f32]| {
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_log_mono_time(TIME);
            let mut calibration = root.init_live_calibration();
            calibration.set_cal_status(status);
            calibration.set_rpy_calib(angles).unwrap();
            decode(service, &write_message_to_words(&message))
        };
        for status in [Status::Uncalibrated, Status::Invalid, Status::Recalibrating] {
            assert_eq!(
                read(status, &[0.; 3]).unwrap().value,
                Value::LiveCalibration {
                    calibrated: false,
                    out_of_range: status == Status::Invalid,
                    rpy_calib: [0.; 3],
                }
            );
        }
        for angles in [&[][..], &[0.; 2], &[0.; 4]] {
            assert_eq!(
                read(Status::Calibrated, angles),
                Err(DecodeError::SchemaMismatch)
            );
        }
        for index in 0..3 {
            let mut angles = [0.; 3];
            angles[index] = f32::NAN;
            assert_eq!(
                read(Status::Calibrated, &angles),
                Err(DecodeError::NonFinite)
            );
        }
        let mut bytes = frame(service, 0., true);
        let data = PAYLOAD + event::Builder::STRUCT_SIZE.pointers as usize * 8;
        let end = data + service.required_bytes().unwrap();
        bytes[end - 2..end].fill(0xff);
        assert_eq!(decode(service, &bytes), Err(DecodeError::SchemaMismatch));
    }

    #[test]
    fn requires_one_complete_bounded_message() {
        let car = Service::CarState;
        let mut bytes = frame(car, 12.5, true);
        for len in 0..bytes.len() {
            assert_eq!(decode(car, &bytes[..len]), Err(DecodeError::Malformed));
        }
        bytes.extend([0; 8]);
        assert_eq!(decode(car, &bytes), Err(DecodeError::Malformed));
        bytes.resize(MAX_FRAME_BYTES + 1, 0);
        assert_eq!(decode(car, &bytes), Err(DecodeError::TooLarge));
    }

    #[test]
    fn rejects_wrong_service_and_non_finite_measurements() {
        let car = frame(Service::CarState, 1.0, true);
        assert_eq!(
            decode(Service::DeviceState, &car),
            Err(DecodeError::WrongService)
        );
        for (service, value) in [
            (Service::CarState, f32::NAN),
            (Service::ControlsState, f32::INFINITY),
            (Service::DeviceState, f32::NEG_INFINITY),
        ] {
            assert_eq!(
                decode(service, &frame(service, value, true)),
                Err(DecodeError::NonFinite)
            );
        }
    }

    #[test]
    fn accepts_older_layouts_only_when_the_measurement_fits() {
        for (service, expected) in [
            (
                Service::CarState,
                Value::Car {
                    v_ego: 2.0,
                    a_ego: None,
                    steering_angle_deg: None,
                    gear_shifter: None,
                    cruise_speed_mps: None,
                    cluster: None,
                    main_cruise: vec![],
                },
            ),
            (Service::ControlsState, controls(2.0, Some(false))),
            (Service::DeviceState, basic_device(2.0, None)),
        ] {
            let mut bytes = frame(service, 2.0, true);
            let words = u16::try_from(service.required_bytes().unwrap().div_ceil(8)).unwrap();
            bytes[PAYLOAD + 6..PAYLOAD + 8].fill(0); // No nested pointers.
            bytes[PAYLOAD + 4..PAYLOAD + 6].copy_from_slice(&words.to_le_bytes());
            assert_eq!(decode(service, &bytes).unwrap().value, expected);
            if service == Service::DeviceState {
                assert!(!decode_capture(service, &bytes, true).unwrap().valid);
            }
            bytes[PAYLOAD + 4..PAYLOAD + 6].copy_from_slice(&(words - 1).to_le_bytes());
            assert_eq!(decode(service, &bytes), Err(DecodeError::SchemaMismatch));
        }
    }

    #[test]
    fn preserves_zero_and_sensor_positions_without_publishing_bad_readings() {
        let service = Service::DeviceState;
        let temps = [0., f32::NAN, 42.5, f32::INFINITY, f32::NEG_INFINITY];
        for (memory, free, expected_memory, expected_free) in [
            (64, 0., Some(64), Some(0.)),
            (100, 100., Some(100), Some(100.)),
            (-1, 101., None, None),
            (101, -0.25, None, None),
        ] {
            let bytes = device_frame(memory, free, &temps);
            assert_eq!(
                decode(service, &bytes).unwrap().value,
                Value::Device {
                    memory_usage_percent: expected_memory,
                    free_space_percent: expected_free,
                    cpu_temp_c: vec![Some(0.), None, Some(42.5), None, None],
                    device_type: "chffrAndroid".into(),
                    started: true,
                }
            );
        }
    }

    #[test]
    fn rejects_truncated_oversized_and_unknown_device_data() {
        let service = Service::DeviceState;
        let mut bytes = device_frame(25, 75., &[34.5; 32]);
        assert!(decode(service, &bytes).is_ok());
        for len in 0..bytes.len() {
            assert_eq!(decode(service, &bytes[..len]), Err(DecodeError::Malformed));
        }
        assert_eq!(
            decode(service, &device_frame(25, 75., &[34.5; 33])),
            Err(DecodeError::TooLarge)
        );
        let data = PAYLOAD + event::Builder::STRUCT_SIZE.pointers as usize * 8;
        let end = data + scalar_end::<device_state::Owned, DeviceType>("deviceType").unwrap();
        bytes[end - 2..end].fill(0xff);
        assert_eq!(decode(service, &bytes), Err(DecodeError::SchemaMismatch));
    }

    #[test]
    fn single_bit_mutations_never_panic_or_escape_measurement_bounds() {
        for (service, mut bytes) in [
            (Service::UiDebug, frame(Service::UiDebug, 1., true)),
            (
                Service::SelfdriveState,
                frame(Service::SelfdriveState, 1., true),
            ),
            (Service::CarrotMan, frame(Service::CarrotMan, 7., true)),
            (Service::ModelV2, frame(Service::ModelV2, 0.5, true)),
            (Service::RadarState, frame(Service::RadarState, 7., true)),
            (Service::CarControl, frame(Service::CarControl, 1., true)),
            (
                Service::LongitudinalPlan,
                frame(Service::LongitudinalPlan, 3., true),
            ),
            (Service::CarState, frame(Service::CarState, 12.5, true)),
            (
                Service::ControlsState,
                frame(Service::ControlsState, -0.125, true),
            ),
            (Service::DeviceState, device_frame(64, 41., &[0., 50., 42.])),
            (
                Service::RoadCameraState,
                frame(Service::RoadCameraState, 0., true),
            ),
            (
                Service::LiveCalibration,
                frame(Service::LiveCalibration, 0.01, true),
            ),
            (
                Service::Accelerometer,
                frame(Service::Accelerometer, 0.5, true),
            ),
        ] {
            for bit in 0..bytes.len() * 8 {
                bytes[bit / 8] ^= 1 << (bit % 8);
                let result = decode(service, &bytes);
                bytes[bit / 8] ^= 1 << (bit % 8);
                let Ok(sample) = result else { continue };
                assert_ne!(sample.log_mono_time, 0);
                match sample.value {
                    Value::SpeedMps(v) => assert!(v.is_finite()),
                    Value::Controls {
                        curvature,
                        lateral_output,
                        ..
                    } => {
                        assert!(curvature.is_finite());
                        assert!(lateral_output.is_none_or(f32::is_finite));
                    }
                    Value::Scene(reading) => assert!(reading.is_drawable()),
                    Value::Plan {
                        cruise_target_kph, ..
                    } => assert!(cruise_target_kph.is_none_or(f32::is_finite)),
                    Value::Car {
                        v_ego,
                        a_ego,
                        steering_angle_deg,
                        gear_shifter,
                        cruise_speed_mps,
                        cluster,
                        main_cruise,
                    } => {
                        if let Some(cluster) = cluster {
                            assert!(
                                [
                                    cluster.speed_mps,
                                    cluster.set_speed_kph,
                                    cluster.fuel,
                                    cluster.urea,
                                ]
                                .into_iter()
                                .chain(cluster.tires_psi)
                                .flatten()
                                .all(f32::is_finite)
                            );
                        }
                        assert!(main_cruise.len() <= 32);
                        assert!(v_ego.is_finite());
                        assert!(a_ego.is_none_or(f32::is_finite));
                        assert!(steering_angle_deg.is_none_or(f32::is_finite));
                        assert!(gear_shifter.is_none_or(|name| name.len() <= 32));
                        assert!(cruise_speed_mps.is_none_or(|v| v.is_finite() && v >= 0.0));
                    }
                    Value::Device {
                        memory_usage_percent,
                        free_space_percent,
                        cpu_temp_c,
                        device_type,
                        ..
                    } => {
                        assert!(memory_usage_percent.is_none_or(|v| (0..=100).contains(&v)));
                        assert!(free_space_percent.is_none_or(|v| (0.0..=100.0).contains(&v)));
                        assert!(cpu_temp_c.len() <= 32 && device_type.len() <= 32);
                        assert!(cpu_temp_c.into_iter().flatten().all(f32::is_finite));
                    }
                    Value::RoadCamera {
                        timestamp_sof,
                        timestamp_eof,
                        ..
                    } => {
                        assert!(timestamp_sof > 0 && timestamp_sof <= timestamp_eof);
                        assert!(timestamp_eof <= sample.log_mono_time);
                    }
                    Value::LiveCalibration { rpy_calib, .. } => {
                        assert!(rpy_calib.into_iter().all(f32::is_finite));
                    }
                    Value::SelfdriveState {
                        alert,
                        prompt_sequence,
                        ..
                    } => {
                        assert!(AudibleAlert::try_from(alert).is_ok());
                        assert_eq!(prompt_sequence, 0);
                    }
                    Value::Accelerometer {
                        acceleration,
                        shake,
                    } => {
                        assert!(acceleration.into_iter().chain([shake]).all(f32::is_finite));
                    }
                    Value::UiDebug { .. } | Value::CarrotMan { .. } | Value::CarControl { .. } => {}
                }
            }
        }
    }

    #[test]
    fn rejects_corrupt_and_missing_payloads() {
        let car = Service::CarState;
        let mut message = Builder::new_default();
        message
            .init_root::<event::Builder>()
            .init_car_state()
            .set_v_ego(2.0);
        assert_eq!(
            decode(car, &write_message_to_words(&message)),
            Err(DecodeError::Malformed)
        );
        let mut bytes = frame(car, 2.0, true);
        bytes[PAYLOAD..PAYLOAD + 8].fill(0);
        assert_eq!(decode(car, &bytes), Err(DecodeError::SchemaMismatch));
        bytes[PAYLOAD..PAYLOAD + 8].fill(0xff);
        assert_eq!(decode(car, &bytes), Err(DecodeError::Malformed));
        let mut unknown = frame(car, 2.0, true);
        unknown[24..26].fill(0xff); // Unknown Event discriminant after logMonoTime.
        assert_eq!(decode(car, &unknown), Err(DecodeError::SchemaMismatch));
    }
}
