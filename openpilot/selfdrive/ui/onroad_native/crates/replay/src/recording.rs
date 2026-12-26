//! 주행 기록(`carrot.replay.v1`)을 화면이 읽는 프레임으로 바꾼다.
//! 규칙은 디자인 시스템의 `normalize.mjs` 와 같다. 그래야 같은 기록에서 같은 그림이 나온다.

use std::{fs, path::Path};

use model::UiSnapshot;
use serde_json::{Value, json};

use crate::Result;
use crate::frame::{self, DESIGN_CLOCK, Origin, Trip};
use crate::json::{flag, number, round};

/// 1분 단위로 자른 기록은 첫 몇 프레임에 아직 도착하지 않은 값이 있다. 이만큼 뒤까지 찾아 앞을 채운다.
const LEADING_FRAMES: usize = 6;

#[derive(Clone, Debug, PartialEq)]
pub struct Recording {
    pub fps: f64,
    pub frames: Vec<Frame>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// 기록 시작부터 지난 시간(초)
    pub time: f64,
    pub snapshot: UiSnapshot,
}

impl Recording {
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let text = fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
        Self::parse(&text).map_err(|error| format!("{}: {error}", path.display()).into())
    }

    pub fn parse(text: &str) -> Result<Self> {
        let mut file: Value = serde_json::from_str(text)?;
        expect_schema(&file, "carrot.replay.v1")?;
        let mut raw = take_frames(&mut file)?;
        add_display_defaults(&mut raw, &file["params"]);
        let leading = raw.len().min(LEADING_FRAMES + 1);
        fill_leading(&mut raw[..leading]);

        let fps = read_fps(&file);
        let trip = Trip::new(&file["vehicle"], &file["params"], DESIGN_CLOCK);
        Ok(Self { fps, frames: read_frames(&raw, fps, Origin::Recording, &trip) })
    }
}

pub(crate) fn expect_schema(file: &Value, expected: &str) -> Result<()> {
    match file["schema"].as_str() {
        Some(schema) if schema == expected => Ok(()),
        other => Err(format!("형식이 {expected} 가 아닙니다: {other:?}").into()),
    }
}

pub(crate) fn take_frames(file: &mut Value) -> Result<Vec<Value>> {
    let Some(Value::Array(frames)) = file.get_mut("frames").map(Value::take) else {
        return Err("frames 가 없습니다".into());
    };
    if frames.is_empty() || !frames.iter().all(Value::is_object) {
        return Err("frames 가 비었거나 객체가 아닌 프레임이 있습니다".into());
    }
    Ok(frames)
}

pub(crate) fn read_fps(file: &Value) -> f64 {
    number(&file["fps"]).filter(|fps| *fps != 0.0).unwrap_or(20.0).clamp(1.0, 120.0)
}

pub(crate) fn read_frames(raw: &[Value], fps: f64, origin: Origin, trip: &Trip) -> Vec<Frame> {
    let mut frames: Vec<Frame> = Vec::with_capacity(raw.len());
    for (index, raw) in raw.iter().enumerate() {
        let mut time = number(&raw["t"]).unwrap_or((index + 1) as f64 / fps);
        // 움직임은 시각의 차이로 계산하므로 멈추거나 거꾸로 가면 안 된다.
        if let Some(last) = frames.last().filter(|last| time <= last.time) {
            time = last.time + 1.0 / fps;
        }
        frames.push(Frame { time, snapshot: frame::read(raw, origin, trip) });
    }
    frames
}

/// 기록에 함께 저장된 표시 설정을 프레임에 없는 값의 기본값으로 쓴다.
fn add_display_defaults(frames: &mut [Value], params: &Value) {
    let numbers = [
        ("ShowDeviceState", "showDeviceState"),
        ("ShowDateTime", "showDateTime"),
        ("ShowTpms", "showTpms"),
        ("ShowRadarInfo", "showRadarInfo"),
    ];
    let mut defaults: Vec<(&str, Value)> = numbers
        .into_iter()
        .filter_map(|(param, field)| Some((field, json!(round(number(&params[param])?)))))
        .collect();
    if let Some(share) = params.get("ShareData") {
        defaults.push(("shareData", json!(flag(share))));
    }
    for frame in frames {
        for (field, value) in &defaults {
            if frame.get(field).is_none() {
                frame[*field] = value.clone();
            }
        }
    }
}

/// 처음 나타난 값을 앞쪽으로 채워 첫 화면이 튀지 않게 한다.
fn fill_leading(frames: &mut [Value]) {
    for key in ["calib", "disengageProbs", "tpms", "drivingMode", "desiredDistance"] {
        fill(frames, key, Value::is_null);
    }
    for key in ["path", "laneLineProbs", "roadEdgeStds", "radarLeads"] {
        fill(frames, key, is_empty_list);
    }
    for key in ["laneLines", "roadEdges"] {
        fill(frames, key, |lines| {
            !lines.as_array().is_some_and(|lines| lines.iter().any(|line| !is_empty_list(line)))
        });
    }
    for key in ["leadOne", "leadTwo"] {
        fill(frames, key, |lead| !lead.is_object());
    }
    fill(frames, "gpsHasFix", |fix| fix != &Value::Bool(true));
    fill(frames, "speedLimit", |limit| is_zero(&limit["camKph"]) && is_zero(&limit["roadKph"]));
    fill_inside(frames, "borderInfo", "steerRatio", Value::is_null);
    for key in ["voltage", "cpuTempC", "memoryPct", "freeSpacePct"] {
        fill_inside(frames, "device", key, is_blank);
    }
}

fn is_empty_list(value: &Value) -> bool {
    value.as_array().is_none_or(Vec::is_empty)
}

fn is_zero(value: &Value) -> bool {
    number(value).is_none_or(|number| number == 0.0)
}

/// 기기 값의 0은 아직 읽지 못했다는 뜻이다.
fn is_blank(value: &Value) -> bool {
    value.is_null() || value == false || value == "" || value.as_f64() == Some(0.0)
}

fn fill(frames: &mut [Value], key: &str, is_empty: impl Fn(&Value) -> bool) {
    let Some(first) = frames.iter().position(|frame| !is_empty(&frame[key])) else { return };
    let value = frames[first][key].clone();
    for frame in &mut frames[..first] {
        frame[key] = value.clone();
    }
}

fn fill_inside(frames: &mut [Value], group: &str, key: &str, is_empty: impl Fn(&Value) -> bool) {
    let Some(first) = frames.iter().position(|frame| !is_empty(&frame[group][key])) else { return };
    let value = frames[first][group][key].clone();
    for frame in &mut frames[..first] {
        if !frame[group].is_object() {
            frame[group] = json!({});
        }
        frame[group][key] = value.clone();
    }
}
