//! 디자인 시스템과 같은 장면을 그려 견주는 비교 케이스(`carrot-hmi.case.v1`).

use std::{fs, path::Path};

use model::{Clock, Device};
use serde_json::Value;

use crate::camera::CameraFrame;
use crate::frame::{DESIGN_CLOCK, Origin, Trip};
use crate::recording::{Frame, expect_schema, read_fps, read_frames, take_frames};
use crate::{Error, Result};

#[derive(Clone, Debug, PartialEq)]
pub struct Case {
    pub device: Device,
    pub locale: String,
    pub frames: Vec<Frame>,
    pub camera: Option<CameraFrame>,
    /// 그릴 컴포넌트. 없으면 모두 그린다
    pub only: Option<Vec<String>>,
    /// 빼고 그릴 컴포넌트
    pub hide: Vec<String>,
}

impl Case {
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let named = |error: Error| -> Error { format!("{}: {error}", path.display()).into() };
        let text = fs::read_to_string(path).map_err(|error| named(error.into()))?;
        Self::parse(&text, path.parent().unwrap_or(Path::new(""))).map_err(named)
    }

    /// 카메라 파일 이름은 `folder` 에서부터 찾는다.
    pub fn parse(text: &str, folder: &Path) -> Result<Self> {
        let mut file: Value = serde_json::from_str(text)?;
        expect_schema(&file, "carrot-hmi.case.v1")?;
        let raw = take_frames(&mut file)?;
        let trip = Trip::new(&file["vehicle"], &file["params"], read_clock(&file["clock"])?);
        Ok(Self {
            device: read_device(&file["device"])?,
            locale: file["locale"].as_str().unwrap_or("ko").to_owned(),
            frames: read_frames(&raw, read_fps(&file), Origin::Scene, &trip),
            camera: read_camera(&file["camera"], folder)?,
            only: read_ids(&file["only"])?,
            hide: read_ids(&file["hide"])?.unwrap_or_default(),
        })
    }
}

fn read_device(raw: &Value) -> Result<Device> {
    match raw.as_str() {
        Some("c3") => Ok(Device::C3),
        Some("c4") => Ok(Device::C4),
        _ => Err(format!("없는 화면입니다: {raw}").into()),
    }
}

fn read_camera(raw: &Value, folder: &Path) -> Result<Option<CameraFrame>> {
    if raw.is_null() {
        return Ok(None);
    }
    let size = |key: &str| raw[key].as_u64().and_then(|size| usize::try_from(size).ok());
    let (Some(file), Some(width), Some(height)) = (raw["file"].as_str(), size("width"), size("height"))
    else {
        return Err(format!("camera 를 읽을 수 없습니다: {raw}").into());
    };
    CameraFrame::load(folder.join(file), width, height).map(Some)
}

fn read_ids(raw: &Value) -> Result<Option<Vec<String>>> {
    if raw.is_null() {
        return Ok(None);
    }
    let ids = raw.as_array().and_then(|ids| ids.iter().map(|id| id.as_str().map(str::to_owned)).collect());
    ids.map(Some).ok_or_else(|| format!("컴포넌트 목록을 읽을 수 없습니다: {raw}").into())
}

/// `{hm: "14:32", date: "12-23(수)"}`. 없는 쪽은 디자인 기본값을 쓴다.
fn read_clock(raw: &Value) -> Result<Clock> {
    let part = |key: &str| raw[key].as_str().filter(|text| !text.is_empty());
    let mut clock = DESIGN_CLOCK;
    if let Some(text) = part("hm") {
        (clock.hour, clock.minute) =
            parse_time(text).ok_or_else(|| format!("시각을 읽을 수 없습니다: {text}"))?;
    }
    if let Some(text) = part("date") {
        (clock.month, clock.day, clock.weekday) =
            parse_date(text).ok_or_else(|| format!("날짜를 읽을 수 없습니다: {text}"))?;
    }
    Ok(clock)
}

fn parse_time(text: &str) -> Option<(u8, u8)> {
    let (hour, minute) = text.split_once(':')?;
    let time: (u8, u8) = (hour.parse().ok()?, minute.parse().ok()?);
    (time.0 < 24 && time.1 < 60).then_some(time)
}

fn parse_date(text: &str) -> Option<(u8, u8, u8)> {
    let (date, weekday) = text.strip_suffix(')')?.split_once('(')?;
    let (month, day) = date.split_once('-')?;
    let (month, day): (u8, u8) = (month.parse().ok()?, day.parse().ok()?);
    let known = (1..=12).contains(&month) && (1..=31).contains(&day);
    Some((month, day, parse_weekday(weekday)?)).filter(|_| known)
}

/// 케이스는 화면 언어로 적은 요일을 담을 수 있다.
fn parse_weekday(name: &str) -> Option<u8> {
    const NAMES: [[&str; 7]; 3] = [
        ["일", "월", "화", "수", "목", "금", "토"],
        ["Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"],
        ["日", "一", "二", "三", "四", "五", "六"],
    ];
    let day = NAMES.iter().find_map(|names| names.iter().position(|day| *day == name))?;
    u8::try_from(day).ok()
}
