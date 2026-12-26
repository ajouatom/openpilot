//! A whole event as JSON, for programs without the cereal schema. Unknown floats
//! are null, 64-bit integers are strings, and blobs are left out.
use crate::{
    compact::{enumerant, field, set},
    feeds::read,
    log_capnp::event,
};
use capnp::{dynamic_struct, dynamic_value::Reader as Value};
use serde::{
    Serialize, Serializer,
    ser::{SerializeMap, SerializeSeq},
};
use std::io::{self, Write};

const LIMIT: usize = 1024 * 1024;

#[derive(Serialize)]
struct Event<'a> {
    service: &'a str,
    log_mono_time: String,
    valid: bool,
    data: Any<'a>,
}

pub(crate) fn encode(service: &str, event: &[u8]) -> Option<String> {
    let message = read(event).ok()?;
    let root = message.get_root::<event::Reader>().ok()?;
    let Value::Struct(fields) = root.into() else {
        return None;
    };
    let mut out = Bounded(Vec::with_capacity(4096));
    let event = Event {
        service,
        log_mono_time: root.get_log_mono_time().to_string(),
        valid: root.get_valid(),
        data: Any(field(fields, service)?),
    };
    serde_json::to_writer(&mut out, &event).ok()?;
    String::from_utf8(out.0).ok()
}

struct Bounded(Vec<u8>);

impl Write for Bounded {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if self.0.len() + bytes.len() > LIMIT {
            return Err(io::ErrorKind::WriteZero.into());
        }
        self.0.extend_from_slice(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

struct Any<'a>(Value<'a>);

impl Serialize for Any<'_> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        match self.0 {
            Value::Bool(value) => to.serialize_bool(value),
            Value::Int8(value) => to.serialize_i8(value),
            Value::Int16(value) => to.serialize_i16(value),
            Value::Int32(value) => to.serialize_i32(value),
            Value::UInt8(value) => to.serialize_u8(value),
            Value::UInt16(value) => to.serialize_u16(value),
            Value::UInt32(value) => to.serialize_u32(value),
            Value::Int64(value) => to.collect_str(&value),
            Value::UInt64(value) => to.collect_str(&value),
            Value::Float32(value) => to.serialize_f32(value),
            Value::Float64(value) => to.serialize_f64(value),
            Value::Enum(value) => match enumerant(Some(self.0)) {
                Some(name) => to.serialize_str(&name),
                None => to.serialize_u16(value.get_value()),
            },
            Value::Text(value) => to.serialize_str(value.to_str().unwrap_or_default()),
            Value::List(list) => {
                let mut items = to.serialize_seq(Some(list.len() as usize))?;
                for index in 0..list.len() {
                    items.serialize_element(&list.get(index).ok().map(Any))?;
                }
                items.end()
            }
            Value::Struct(reader) => {
                let mut map = to.serialize_map(None)?;
                for field in reader.get_schema().get_fields().into_iter().flatten() {
                    if let Some((name, value)) = member(reader, field) {
                        map.serialize_entry(name, &value)?;
                    }
                }
                map.end()
            }
            _ => to.serialize_none(),
        }
    }
}

/// None for what is left out. A struct that was never written is null.
fn member(
    reader: dynamic_struct::Reader<'_>,
    field: capnp::schema::Field,
) -> Option<(&'static str, Option<Any<'_>>)> {
    if !set(reader, field) {
        return None;
    }
    let name = field.get_proto().get_name().ok()?.to_str().ok()?;
    let value = match reader.get(field) {
        Ok(Value::Data(_) | Value::AnyPointer(_) | Value::Capability(_)) => return None,
        Ok(Value::Struct(_)) if !reader.has(field).is_ok_and(|written| written) => None,
        value => value.ok().map(Any),
    };
    Some((name, value))
}
