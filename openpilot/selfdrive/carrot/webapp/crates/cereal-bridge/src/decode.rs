use std::sync::OnceLock;

use capnp::introspect::{Introspect, TypeVariant};
use capnp::message::{Reader, ReaderOptions, ReaderSegments};
use capnp::raw::get_struct_data_section;
use capnp::schema_capnp::field::Slot;
use capnp::serialize::read_message_from_flat_slice;
use capnp::traits::IntoInternalStructReader;

use crate::MAX_FRAME_BYTES;
use crate::car_capnp::car_state;
use crate::log_capnp::{controls_state, device_state, event};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Service {
    CarState,
    ControlsState,
    DeviceState,
}

#[derive(Debug, PartialEq)]
pub struct Sample {
    pub log_mono_time: u64,
    pub valid: bool,
    pub value: Value,
}

#[derive(Debug, PartialEq)]
pub enum Value {
    SpeedMps(f32),
    Curvature(f32),
    FreeSpacePercent(f32),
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
// length from the generated schema, allowing older frames to omit later fields.
fn float_end<T: Introspect>(name: &str) -> Option<usize> {
    let TypeVariant::Struct(schema) = T::introspect().which() else {
        return None;
    };
    let field = capnp::schema::StructSchema::new(schema)
        .get_field_by_name(name)
        .ok()?;
    if !matches!(field.get_type().which(), TypeVariant::Float32) {
        return None;
    }
    let Slot(slot) = field.get_proto().which().ok()? else {
        return None;
    };
    Some((slot.get_offset() as usize + 1) * size_of::<f32>())
}

impl Service {
    fn required_bytes(self) -> Result<usize, DecodeError> {
        static SPEED: OnceLock<Option<usize>> = OnceLock::new();
        static CURVATURE: OnceLock<Option<usize>> = OnceLock::new();
        static FREE_SPACE: OnceLock<Option<usize>> = OnceLock::new();
        match self {
            Self::CarState => SPEED.get_or_init(|| float_end::<car_state::Owned>("vEgo")),
            Self::ControlsState => {
                CURVATURE.get_or_init(|| float_end::<controls_state::Owned>("curvature"))
            }
            Self::DeviceState => {
                FREE_SPACE.get_or_init(|| float_end::<device_state::Owned>("freeSpacePercent"))
            }
        }
        .ok_or(DecodeError::SchemaMismatch)
    }
}

fn measurement<'a, T: IntoInternalStructReader<'a> + Copy>(
    payload: T,
    service: Service,
    read: impl FnOnce(T) -> f32,
) -> Result<f32, DecodeError> {
    if get_struct_data_section(payload).len() < service.required_bytes()? {
        return Err(DecodeError::SchemaMismatch);
    }
    let value = read(payload);
    if !value.is_finite() {
        return Err(DecodeError::NonFinite);
    }
    Ok(value)
}

pub(super) fn read_frame(mut bytes: &[u8]) -> Result<Reader<impl ReaderSegments>, DecodeError> {
    if bytes.len() > MAX_FRAME_BYTES {
        return Err(DecodeError::TooLarge);
    }
    let options = ReaderOptions {
        // Validate the entire tree once before visiting the selected payload.
        traversal_limit_in_words: Some(2 * MAX_FRAME_BYTES / 8),
        nesting_limit: 16,
    };
    let message = read_message_from_flat_slice(&mut bytes, options)?;
    if !bytes.is_empty() {
        return Err(DecodeError::Malformed);
    }
    Ok(message)
}

pub fn decode(service: Service, bytes: &[u8]) -> Result<Sample, DecodeError> {
    let message = read_frame(bytes)?;
    let root = message.get_root::<event::Reader>()?;
    let log_mono_time = root.get_log_mono_time();
    if log_mono_time == 0 {
        return Err(DecodeError::Malformed);
    }
    root.total_size()?;
    let payload = root.which().map_err(|_| DecodeError::SchemaMismatch)?;
    let value = match (service, payload) {
        (Service::CarState, event::CarState(car)) => {
            Value::SpeedMps(measurement(car?, service, |c| c.get_v_ego())?)
        }
        (Service::ControlsState, event::ControlsState(controls)) => {
            Value::Curvature(measurement(controls?, service, |c| c.get_curvature())?)
        }
        (Service::DeviceState, event::DeviceState(device)) => {
            Value::FreeSpacePercent(measurement(device?, service, |d| {
                d.get_free_space_percent()
            })?)
        }
        _ => return Err(DecodeError::WrongService),
    };
    Ok(Sample {
        log_mono_time,
        valid: root.get_valid(),
        value,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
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
        }
        write_message_to_words(&message)
    }

    #[test]
    fn reads_each_service_and_preserves_validity() {
        for (service, value, expected) in [
            (Service::CarState, 0.0, Value::SpeedMps(0.0)),
            (Service::ControlsState, -0.125, Value::Curvature(-0.125)),
            (Service::DeviceState, 34.5, Value::FreeSpacePercent(34.5)),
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
            (Service::CarState, Value::SpeedMps(2.0)),
            (Service::ControlsState, Value::Curvature(2.0)),
            (Service::DeviceState, Value::FreeSpacePercent(2.0)),
        ] {
            let mut bytes = frame(service, 2.0, true);
            let words = u16::try_from(service.required_bytes().unwrap().div_ceil(8)).unwrap();
            bytes[PAYLOAD + 6..PAYLOAD + 8].fill(0); // No nested pointers.
            bytes[PAYLOAD + 4..PAYLOAD + 6].copy_from_slice(&words.to_le_bytes());
            assert_eq!(decode(service, &bytes).unwrap().value, expected);
            bytes[PAYLOAD + 4..PAYLOAD + 6].copy_from_slice(&(words - 1).to_le_bytes());
            assert_eq!(decode(service, &bytes), Err(DecodeError::SchemaMismatch));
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
