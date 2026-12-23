//! 다른 프로그램이 파일로 남기는 값. 읽는 일은 화면과 떨어진 스레드가 한다.

mod compute;
mod feedback;
mod indicator;
mod jetlink;
mod params;
mod reader;
mod settings;
mod shell;
mod signal_light;
#[cfg(test)]
mod testing;

pub use params::Params;
pub use reader::{FilePaths, FileReader, Now};

use std::fs::File;
use std::io::Read;
use std::path::Path;

use serde_json::Value;

const STATUS_MAX_BYTES: u64 = 64 * 1024;

/// 상태 파일을 읽는다. 없거나 정해 둔 크기를 넘거나 깨졌으면 없는 것으로 친다.
fn read_json(path: &Path, max_bytes: u64) -> Option<Value> {
    let mut bytes = Vec::new();
    File::open(path).ok()?.take(max_bytes + 1).read_to_end(&mut bytes).ok()?;
    if bytes.len() as u64 > max_bytes {
        return None;
    }
    serde_json::from_slice(&bytes).ok()
}

/// 적힌 시각에서 얼마나 지났는지(초). 시각이 없거나 앞날이면 없다.
fn age(value: &Value, key: &str, now: f64) -> Option<f64> {
    let age = now - value.get(key)?.as_f64()?;
    (age >= 0.0).then_some(age)
}

fn text<'a>(value: &'a Value, key: &str) -> &'a str {
    value.get(key).and_then(Value::as_str).unwrap_or_default()
}

/// 상태 파일의 참. 비었거나 0 이면 거짓으로 보는 파이썬 규칙이다.
fn truthy(value: &Value, key: &str) -> bool {
    match value.get(key) {
        None | Some(Value::Null) => false,
        Some(Value::Bool(on)) => *on,
        Some(Value::Number(number)) => number.as_f64() != Some(0.0),
        Some(Value::String(text)) => !text.is_empty(),
        Some(Value::Array(items)) => !items.is_empty(),
        Some(Value::Object(fields)) => !fields.is_empty(),
    }
}
