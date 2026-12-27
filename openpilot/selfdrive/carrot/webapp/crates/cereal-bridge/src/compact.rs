//! The display subset of a cereal event that the earlier web sent to its page and
//! to other programs, byte for byte as `realtime/compact_state.py` packs it.
use crate::{feeds::read, log_capnp::event};
use capnp::{
    dynamic_struct, dynamic_value::Reader as Value, schema::Field,
    schema_capnp::field::NO_DISCRIMINANT,
};

pub(crate) mod schema;
#[cfg(test)]
mod tests;

/// A field name, or the path to it, and how its value is packed.
pub(crate) type Schema = &'static [(&'static [&'static str], Spec)];

pub(crate) enum Spec {
    Bool,
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    U64,
    F32,
    F64,
    Text,
    /// Latitude and longitude pairs. All but the first are offsets from it.
    Coordinates,
    F32s,
    FirstF32,
    I16s,
    UnsignedCm,
    Cm,
    Mm,
    Enum(&'static [&'static str]),
    Struct(Schema),
    Structs(Schema),
}

const COORDINATES: usize = 64;

/// The value does not fit its type. Python's struct module refuses it as well.
struct Overflow;
type Packed = Result<(), Overflow>;

/// None if the event is damaged or carries another service.
pub(crate) fn encode(
    service: &str,
    id: u8,
    schema: Schema,
    event: &[u8],
    sequence: u16,
) -> Option<Vec<u8>> {
    let message = read(event).ok()?;
    let event = message.get_root::<event::Reader>().ok()?;
    let Value::Struct(event) = event.into() else {
        return None;
    };
    let value = field(event, service)?;
    let mut out = Vec::with_capacity(256);
    out.extend_from_slice(b"CVS1");
    out.extend_from_slice(&[id, 0]);
    out.extend_from_slice(&sequence.to_le_bytes());
    fields(&mut out, structure(Some(value)), schema).ok()?;
    Some(out)
}

/// One WebSocket message for everything that changed in one display tick.
pub fn batch<'a>(frames: impl ExactSizeIterator<Item = &'a [u8]>) -> Vec<u8> {
    let mut out = b"CVB1".to_vec();
    out.extend_from_slice(&(frames.len() as u16).to_le_bytes());
    for frame in frames {
        out.extend_from_slice(&(frame.len() as u32).to_le_bytes());
        out.extend_from_slice(frame);
    }
    out
}

/// None for a field that this schema lacks, and for a union member that is not set.
pub(crate) fn field<'a>(reader: dynamic_struct::Reader<'a>, name: &str) -> Option<Value<'a>> {
    let field = reader.get_schema().find_field_by_name(name).ok()??;
    if set(reader, field) {
        reader.get(field).ok()
    } else {
        None
    }
}

/// False for a union member while another one is set.
pub(crate) fn set(reader: dynamic_struct::Reader, field: Field) -> bool {
    field.get_proto().get_discriminant_value() == NO_DISCRIMINANT
        || reader.which().is_ok_and(|active| active == Some(field))
}

fn structure(value: Option<Value>) -> Option<dynamic_struct::Reader> {
    match value {
        Some(Value::Struct(reader)) => Some(reader),
        _ => None,
    }
}

fn fields(out: &mut Vec<u8>, reader: Option<dynamic_struct::Reader>, schema: Schema) -> Packed {
    for (path, spec) in schema {
        let (name, parents) = path.split_last().expect("a field name");
        let parent = parents.iter().fold(reader, |reader, name| {
            structure(reader.and_then(|reader| field(reader, name)))
        });
        pack(out, parent.and_then(|reader| field(reader, name)), spec)?;
    }
    Ok(())
}

fn pack(out: &mut Vec<u8>, value: Option<Value>, spec: &Spec) -> Packed {
    let whole = |low: i128, high: i128| integer(value).clamp(low, high);
    match spec {
        Spec::Bool => out.push(truthy(value).into()),
        Spec::I8 => out.extend((whole(i8::MIN.into(), i8::MAX.into()) as i8).to_le_bytes()),
        Spec::U8 => out.extend((whole(0, u8::MAX.into()) as u8).to_le_bytes()),
        Spec::I16 => out.extend((whole(i16::MIN.into(), i16::MAX.into()) as i16).to_le_bytes()),
        Spec::U16 => out.extend((whole(0, u16::MAX.into()) as u16).to_le_bytes()),
        Spec::I32 => out.extend((whole(i32::MIN.into(), i32::MAX.into()) as i32).to_le_bytes()),
        Spec::U32 => out.extend((whole(0, u32::MAX.into()) as u32).to_le_bytes()),
        Spec::U64 => out.extend((whole(0, u64::MAX.into()) as u64).to_le_bytes()),
        Spec::F32 => single(out, number(value, 0.))?,
        Spec::F64 => out.extend(number(value, 0.).to_le_bytes()),
        Spec::Text => {
            let text = text(value);
            let bytes = &text.as_bytes()[..text.len().min(u16::MAX.into())];
            out.extend((bytes.len() as u16).to_le_bytes());
            out.extend_from_slice(bytes);
        }
        Spec::Coordinates => coordinates(out, value)?,
        Spec::F32s => list(out, value, usize::MAX, |out, item| {
            single(out, number(Some(item), 0.))
        })?,
        Spec::FirstF32 => list(out, value, 1, |out, item| {
            single(out, number(Some(item), 0.))
        })?,
        Spec::I16s => list(out, value, usize::MAX, |out, item| {
            pack(out, Some(item), &Spec::I16)
        })?,
        Spec::UnsignedCm => list(out, value, usize::MAX, |out, item| {
            out.extend((scaled(item, 100.).clamp(0., u16::MAX.into()) as u16).to_le_bytes());
            Ok(())
        })?,
        Spec::Cm => signed(out, value, 100.)?,
        Spec::Mm => signed(out, value, 1000.)?,
        Spec::Enum(names) => out.push(choice(value, names)),
        Spec::Struct(schema) => fields(out, structure(value), schema)?,
        Spec::Structs(schema) => {
            let items = items(value, u8::MAX.into());
            out.push(items.len() as u8);
            for item in items {
                fields(out, structure(item), schema)?;
            }
        }
    }
    Ok(())
}

fn items(value: Option<Value>, limit: usize) -> impl ExactSizeIterator<Item = Option<Value>> {
    let list = match value {
        Some(Value::List(list)) => Some(list),
        _ => None,
    };
    let count = list.map_or(0, |list| (list.len() as usize).min(limit));
    (0..count).map(move |index| list.and_then(|list| list.get(index as u32).ok()))
}

fn list(
    out: &mut Vec<u8>,
    value: Option<Value>,
    limit: usize,
    each: impl Fn(&mut Vec<u8>, Value) -> Packed,
) -> Packed {
    let items = items(value, limit.min(u16::MAX.into()));
    out.extend((items.len() as u16).to_le_bytes());
    for item in items {
        each(out, item.unwrap_or(Value::Void))?;
    }
    Ok(())
}

fn signed(out: &mut Vec<u8>, value: Option<Value>, scale: f64) -> Packed {
    list(out, value, usize::MAX, |out, item| {
        let value = scaled(item, scale).clamp(i16::MIN.into(), i16::MAX.into());
        out.extend((value as i16).to_le_bytes());
        Ok(())
    })
}

/// Python rounds halves to the even neighbour.
fn scaled(value: Value, scale: f64) -> f64 {
    (number(Some(value), 0.) * scale).round_ties_even()
}

fn single(out: &mut Vec<u8>, value: f64) -> Packed {
    let narrow = value as f32;
    if !narrow.is_finite() {
        return Err(Overflow);
    }
    out.extend(narrow.to_le_bytes());
    Ok(())
}

fn coordinates(out: &mut Vec<u8>, value: Option<Value>) -> Packed {
    let points: Vec<_> = items(value, COORDINATES)
        .filter_map(|item| {
            let point = structure(item)?;
            let read = |name| number(field(point, name), f64::NAN);
            let (latitude, longitude) = (read("latitude"), read("longitude"));
            (latitude.is_finite() && longitude.is_finite()).then_some((latitude, longitude))
        })
        .collect();
    out.push(points.len() as u8);
    let Some((&(latitude, longitude), rest)) = points.split_first() else {
        return Ok(());
    };
    out.extend(latitude.to_le_bytes());
    out.extend(longitude.to_le_bytes());
    for point in rest {
        single(out, point.0 - latitude)?;
        single(out, point.1 - longitude)?;
    }
    Ok(())
}

fn float(value: Value) -> Option<f64> {
    match value {
        Value::Float32(value) => Some(value.into()),
        Value::Float64(value) => Some(value),
        _ => None,
    }
}

fn exact(value: Value) -> Option<i128> {
    Some(match value {
        Value::Bool(value) => value.into(),
        Value::Int8(value) => value.into(),
        Value::Int16(value) => value.into(),
        Value::Int32(value) => value.into(),
        Value::Int64(value) => value.into(),
        Value::UInt8(value) => value.into(),
        Value::UInt16(value) => value.into(),
        Value::UInt32(value) => value.into(),
        Value::UInt64(value) => value.into(),
        _ => return None,
    })
}

fn number(value: Option<Value>, default: f64) -> f64 {
    value
        .and_then(|value| float(value).or_else(|| exact(value).map(|value| value as f64)))
        .filter(|value| value.is_finite())
        .unwrap_or(default)
}

fn integer(value: Option<Value>) -> i128 {
    let Some(value) = value else { return 0 };
    exact(value).unwrap_or_else(|| {
        float(value)
            .filter(|value| value.is_finite())
            .map_or(0, |value| value as i128)
    })
}

fn truthy(value: Option<Value>) -> bool {
    match value {
        None | Some(Value::Void) => false,
        Some(Value::Text(text)) => !text.is_empty(),
        Some(Value::Data(data)) => !data.is_empty(),
        Some(Value::List(list)) => !list.is_empty(),
        Some(value) => match (exact(value), float(value)) {
            (Some(value), _) => value != 0,
            (_, Some(value)) => value != 0.,
            _ => true,
        },
    }
}

/// Python's str(), with nothing for zero and for an empty value.
fn text(value: Option<Value>) -> String {
    if !truthy(value) {
        return String::new();
    }
    match value {
        Some(Value::Text(text)) => text.to_str().unwrap_or_default().to_owned(),
        Some(Value::Enum(_)) => enumerant(value).unwrap_or_default(),
        Some(value) => match (exact(value), float(value)) {
            (Some(value), _) => value.to_string(),
            (_, Some(value)) => decimal(value),
            _ => String::new(),
        },
        None => String::new(),
    }
}

/// Python's shortest form of a float.
fn decimal(value: f64) -> String {
    if value.is_nan() {
        return "nan".into();
    }
    if value.is_infinite() {
        return if value > 0. { "inf" } else { "-inf" }.into();
    }
    let short = format!("{value:e}");
    let (digits, exponent) = short.split_once('e').expect("an exponent");
    let exponent: i32 = exponent.parse().expect("a number");
    let places = digits.split_once('.').map_or(0, |(_, tail)| tail.len());
    // Between two equally near texts Python takes the even one. So does a fixed
    // number of digits here, but the shortest form does not.
    let even = |text: String, short: String| {
        if text.parse() == Ok(value) {
            text
        } else {
            short
        }
    };
    if (-4..16).contains(&exponent) {
        let places = (places as i32 - exponent).max(1) as usize;
        return even(format!("{value:.places$}"), value.to_string());
    }
    let text = even(format!("{value:.places$e}"), short.clone());
    let digits = text.split_once('e').map_or(digits, |(digits, _)| digits);
    let sign = if exponent < 0 { '-' } else { '+' };
    format!("{digits}e{sign}{:02}", exponent.abs())
}

pub(crate) fn enumerant(value: Option<Value>) -> Option<String> {
    let Some(Value::Enum(value)) = value else {
        return None;
    };
    let name = value.get_enumerant().ok()??.get_proto().get_name().ok()?;
    name.to_str().ok().map(str::to_owned)
}

/// The place in the published list, which need not follow the schema's order.
fn choice(value: Option<Value>, names: &[&str]) -> u8 {
    let plain = |name: &str| name.replace('_', "").to_lowercase();
    let found = match enumerant(value) {
        Some(name) => names.iter().position(|item| plain(item) == plain(&name)),
        None => usize::try_from(integer(value))
            .ok()
            .filter(|index| *index < names.len()),
    };
    found.unwrap_or_default() as u8
}
