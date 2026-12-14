//! Read-only, bounded automatic-indicator presentation shared by the vehicle
//! displays. Port of carrot `common/indicator_display.py` (5fd3d09fa).
//!
//! The comma reads `/dev/shm/carrot-indicator-display.json`; a remote display
//! (the phone HUD) gets the same record from the Jetlink snapshot through
//! [`set_remote`], with its stamp already moved to the local monotonic clock
//! (carrot `tools/jetlink/blink_display.Remote`).
use serde_json::Value;
use std::{
    io::Read,
    path::{Path, PathBuf},
    sync::Mutex,
};

pub const PATH: &str = "/dev/shm/carrot-indicator-display.json";
const MAX_BYTES: u64 = 1024;
pub const MAX_AGE: f64 = 0.6;

fn origin(key: &str) -> Option<&'static str> {
    Some(match key {
        "turn" => "TBT 턴",
        "lane" => "ATC 차선변경",
        "tbt" => "TBT 우측",
        "manual" => "운전자 차선접근",
        "manual_turn" => "운전자 수동 턴",
        "model_path" => "모델 경로",
        "model_desire" => "모델 차선변경",
        "model_turn" => "모델 턴",
        "bluetooth" => "BT 리모컨",
        _ => return None,
    })
}

fn reason(key: &str) -> Option<&'static str> {
    Some(match key {
        "confirming" => "조건 확인 중",
        "approach" => "턴 지점 접근",
        "turning" => "턴 진행 중",
        "boundary" => "차선 경계 접근 중",
        "waiting_conditions" => "차선·주변 조건 대기",
        "front" => "전방 거리·상대속도 조건 대기",
        "bsd" => "우측 BSD 감지",
        "admission" => "송신 조건 확인 중",
        "inputs" => "입력 상태 대기",
        "peer" => "수신 장치 확인 대기",
        "completed" => "완료",
        "returned" => "차선 안으로 복귀",
        "geometry" => "차선 위치 불확실",
        "relabel" => "차선 위치 변경",
        "driver_opposite" => "운전자 반대 조향",
        "driver" | "driver_override" => "운전자 조작",
        "route_or_distance" => "경로·거리 조건 종료",
        "route" => "경로 조건 종료",
        "timeout" => "유지 시간 종료",
        "cancelled" | "ended" => "요청 종료",
        "disabled" => "기능 꺼짐",
        "start" => "시작 조건 종료",
        "atc" => "다른 ATC 동작",
        "start_timeout" => "차선변경 시작 대기 초과",
        "isolation" => "이전 표시 깜박이 종료 대기",
        "turn_started" => "턴 시작",
        "maneuver" => "차선변경 조건 종료",
        "interrupted" => "차선변경 중단",
        "route_jump" => "경로 거리 변경",
        "invalid" => "입력 무효",
        "active" => "유지 중",
        "waiting" => "시작 대기",
        "changing" => "차선변경 중",
        "finishing" => "차선변경 마무리",
        "trigger" => "조건 충족",
        _ => return None,
    })
}

fn state_label(key: &str) -> Option<&'static str> {
    Some(match key {
        "prepare" => "준비",
        "request" => "점등 요청",
        "confirmed" => "점등 확인",
        "ended" => "종료",
        _ => return None,
    })
}

/// A validated record (`indicator_display.clean`'s dict).
#[derive(Clone, Debug, PartialEq)]
pub struct Indication {
    pub stamp: f64,
    pub state: String,
    pub origin: String,
    pub direction: String,
    pub reason: String,
    pub lamp: String,
}

impl Indication {
    /// The first line's colour (carrot `draw`'s `colors`).
    #[must_use]
    pub fn color(&self) -> [u8; 3] {
        match self.state.as_str() {
            "prepare" => [255, 200, 80],
            "request" => [120, 200, 255],
            "confirmed" => [100, 240, 150],
            _ => [190, 190, 190],
        }
    }

    /// `indicator_display.lines`.
    #[must_use]
    pub fn lines(&self) -> [String; 2] {
        let direction = if self.direction == "left" {
            "좌"
        } else {
            "우"
        };
        let lamp = match self.lamp.as_str() {
            "left" => "좌 ON",
            "right" => "우 ON",
            "both" => "양쪽 ON",
            "off" => "OFF",
            _ => "미확인",
        };
        [
            format!(
                "{direction} · {} · {}",
                origin(&self.origin).unwrap_or_default(),
                state_label(&self.state).unwrap_or_default()
            ),
            format!(
                "{} / 차량 램프 {lamp}",
                reason(&self.reason).unwrap_or_default()
            ),
        ]
    }
}

/// `indicator_display.clean`.
#[must_use]
pub fn clean(value: &Value, now: f64) -> Option<Indication> {
    // Python's type check admits int and float only, never bool.
    let stamp = value.get("stamp").filter(|v| v.is_number())?.as_f64()?;
    let text = |key: &str| value.get(key).and_then(Value::as_str).map(str::to_owned);
    let record = Indication {
        stamp,
        state: text("state")?,
        origin: text("origin")?,
        direction: text("direction")?,
        reason: text("reason")?,
        lamp: text("lamp")?,
    };
    let version = value.get("version").and_then(Value::as_f64);
    (stamp.is_finite()
        && (0. ..MAX_AGE).contains(&(now - stamp))
        && version == Some(1.0)
        && state_label(&record.state).is_some()
        && origin(&record.origin).is_some()
        && matches!(record.direction.as_str(), "left" | "right")
        && reason(&record.reason).is_some()
        && matches!(
            record.lamp.as_str(),
            "left" | "right" | "both" | "off" | "unknown"
        ))
    .then_some(record)
}

/// `Some` while a remote snapshot feeds the display; the inner value is the
/// latest record (stamp on the local clock) or `None` when it had none.
static REMOTE: Mutex<Option<Option<Value>>> = Mutex::new(None);

/// Switches the shared reader to a remote record (`Some`), or back to the
/// local file (`None` of the outer option is [`clear_remote`]).
pub fn set_remote(record: Option<Value>) {
    if let Ok(mut remote) = REMOTE.lock() {
        *remote = Some(record);
    }
}

/// Returns to reading the local file.
pub fn clear_remote() {
    if let Ok(mut remote) = REMOTE.lock() {
        *remote = None;
    }
}

fn remote() -> Option<Option<Value>> {
    REMOTE.lock().ok().and_then(|remote| remote.clone())
}

/// carrot `Reader`: the file at most every 0.2 s, bounded to 1 KiB.
pub struct Reader {
    path: PathBuf,
    next_read: f64,
    value: Option<Value>,
}

impl Default for Reader {
    fn default() -> Self {
        Self::new(Path::new(PATH))
    }
}

impl Reader {
    #[must_use]
    pub fn new(path: &Path) -> Self {
        Self {
            path: path.to_owned(),
            next_read: 0.,
            value: None,
        }
    }

    /// `Reader.read` (remote record first when a snapshot feeds it).
    pub fn read(&mut self, now: f64) -> Option<Indication> {
        if let Some(record) = remote() {
            return record.as_ref().and_then(|value| clean(value, now));
        }
        if now >= self.next_read {
            self.next_read = now + 0.2;
            self.value = read_bounded(&self.path);
        }
        self.value.as_ref().and_then(|value| clean(value, now))
    }
}

fn read_bounded(path: &Path) -> Option<Value> {
    let mut raw = Vec::new();
    std::fs::File::open(path)
        .ok()?
        .take(MAX_BYTES + 1)
        .read_to_end(&mut raw)
        .ok()?;
    if raw.len() > usize::try_from(MAX_BYTES).ok()? {
        return None;
    }
    serde_json::from_slice(&raw).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn sample(stamp: f64) -> Value {
        json!({"version": 1, "stamp": stamp, "state": "request", "origin": "lane",
               "direction": "left", "reason": "start_timeout", "lamp": "left"})
    }

    #[test]
    fn clean_and_lines_follow_carrot() {
        let value = clean(&sample(10.0), 10.3).expect("fresh record");
        assert_eq!(
            value.lines(),
            [
                "좌 · ATC 차선변경 · 점등 요청".to_owned(),
                "차선변경 시작 대기 초과 / 차량 램프 좌 ON".to_owned()
            ]
        );
        assert_eq!(value.color(), [120, 200, 255]);
        assert!(clean(&sample(10.0), 10.7).is_none());
        assert!(clean(&sample(10.0), 9.9).is_none());
        let mut bad = sample(10.0);
        bad["stamp"] = json!(true);
        assert!(clean(&bad, 10.1).is_none());
        bad = sample(10.0);
        bad["lamp"] = json!("blink");
        assert!(clean(&bad, 10.1).is_none());
    }

    #[test]
    fn missing_file_reads_nothing() {
        let mut reader = Reader::new(Path::new("/nonexistent/indicator.json"));
        assert!(reader.read(1.0).is_none());
    }
}
