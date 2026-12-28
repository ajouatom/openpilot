//! 신호 보조가 카메라에서 본 색. `carrot/signal_display.py` `SignalStatusReader`

use model::AssistColor;
use serde_json::Value;

use super::{age, text};
use crate::inputs::SignalLight;

pub(super) const MAX_BYTES: u64 = 8192;
/// 본 색을 이만큼 붙잡아 둔다(초).
const HOLD: f64 = 2.0;
/// 이보다 오래되면 지금 본 색이 아니다(초).
const FRESH: f64 = 0.35;
/// 신호를 읽는 도로 카메라의 크기. 뒤의 것은 C3 의 큰 카메라로 `carrot-wip`부터 온다.
const SIZES: [[f64; 2]; 2] = [[1344.0, 760.0], [1928.0, 1208.0]];
const MAX_TRACKS: usize = 20;

/// 마지막으로 본 색과 그것을 찍은 시각.
#[derive(Debug, Default)]
pub(super) struct SignalMemory {
    seen: Option<Capture>,
    color: AssistColor,
    color_at: f64,
}

#[derive(Clone, Debug, PartialEq)]
struct Capture {
    session: String,
    at: f64,
    frame: i64,
}

impl SignalMemory {
    /// `record`가 없거나 어긋나면 붙잡아 둔 색도 버린다.
    pub fn update(&mut self, record: Option<&Value>, now: f64) -> SignalLight {
        match record.and_then(|record| Some((capture(record, now)?, record))) {
            Some((capture, record)) => self.remember(capture, record),
            None => *self = Self::default(),
        }
        let since = now - self.color_at;
        let shown = self.color != AssistColor::None && (0.0..=HOLD).contains(&since);
        let current = self.seen.as_ref().is_some_and(|capture| capture.at == self.color_at);
        SignalLight {
            wanted: true,
            color: if shown { self.color } else { AssistColor::None },
            held: shown && (since > FRESH || !current),
        }
    }

    fn remember(&mut self, capture: Capture, record: &Value) {
        let Some(last) = &self.seen else { return self.look(capture, record) };
        if *last == capture {
            return;
        }
        let went_back = capture.at < last.at || capture.frame < last.frame;
        if capture.session != last.session || went_back {
            self.color = AssistColor::None;
        }
        self.look(capture, record);
    }

    fn look(&mut self, capture: Capture, record: &Value) {
        let color = visible_color(record);
        if color != AssistColor::None {
            self.color = color;
            self.color_at = capture.at;
        }
        self.seen = Some(capture);
    }
}

/// `valid_record`. 도로 카메라에서 방금 만든 기록만 믿는다.
fn capture(record: &Value, now: f64) -> Option<Capture> {
    let tracks = record.get("tracks")?.as_array()?;
    let session = text(record, "session");
    let ours = record.get("version")?.as_i64()? == 1
        && text(record, "stream") == "road"
        && size(record).is_some()
        && !session.is_empty()
        && tracks.len() <= MAX_TRACKS
        && age(record, "timestamp", now)? <= HOLD;
    ours.then_some(Capture {
        session: session.to_owned(),
        at: record.get("timestamp")?.as_f64()?,
        frame: record.get("frame_id")?.as_i64()?,
    })
}

fn size(record: &Value) -> Option<[f64; 2]> {
    let given = record.get("size")?.as_array()?;
    SIZES.into_iter().find(|size| given.iter().map(Value::as_f64).eq(size.map(Some)))
}

/// 빨강과 초록이 함께 보이면 호박색이다.
fn visible_color(record: &Value) -> AssistColor {
    let tracks = record.get("tracks").and_then(Value::as_array).map(Vec::as_slice).unwrap_or_default();
    let Some(size) = size(record) else { return AssistColor::None };
    let sees = |color| tracks.iter().any(|track| visible(track, size) && text(track, "raw") == color);
    match (sees("red"), sees("green")) {
        (true, true) => AssistColor::Amber,
        (true, false) => AssistColor::Red,
        (false, true) => AssistColor::Green,
        (false, false) => AssistColor::None,
    }
}

/// `visible_tracks`. 지금 영상 안에 있는 것만 센다.
fn visible(track: &Value, [width, height]: [f64; 2]) -> bool {
    let corner = |i: usize| track.get("box").and_then(|corners| corners.get(i)).and_then(Value::as_f64);
    let (Some(x1), Some(y1), Some(x2), Some(y2)) = (corner(0), corner(1), corner(2), corner(3)) else {
        return false;
    };
    let inside = 0.0 <= x1 && x1 < x2 && x2 <= width && 0.0 <= y1 && y1 < y2 && y2 <= height;
    let id = track.get("id").and_then(Value::as_i64).unwrap_or(0);
    let current = track.get("age").and_then(Value::as_f64) == Some(0.0);
    inside && current && (1..1_000_000).contains(&id)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn record(at: f64, frame: i64, colors: &[&str]) -> Value {
        let tracks: Vec<_> = colors
            .iter()
            .enumerate()
            .map(|(i, raw)| json!({"id": i + 1, "box": [10, 10, 30, 60], "age": 0, "raw": raw}))
            .collect();
        json!({"version": 1, "stream": "road", "size": [1344, 760], "session": "s",
               "timestamp": at, "frame_id": frame, "tracks": tracks})
    }

    #[test]
    fn holds_a_color_for_two_seconds() {
        let mut memory = SignalMemory::default();
        let seen = memory.update(Some(&record(10.0, 1, &["red"])), 10.1);
        assert_eq!((seen.color, seen.held), (AssistColor::Red, false));
        let next = memory.update(Some(&record(10.2, 2, &["unknown"])), 10.25);
        assert_eq!((next.color, next.held), (AssistColor::Red, true));
        let late = memory.update(Some(&record(12.0, 3, &[])), 12.1);
        assert_eq!((late.color, late.held), (AssistColor::None, false));
    }

    #[test]
    fn mixed_light_is_amber_and_bad_records_clear_it() {
        let mut memory = SignalMemory::default();
        assert_eq!(memory.update(Some(&record(5.0, 1, &["red", "green"])), 5.0).color, AssistColor::Amber);
        let mut wrong = record(5.1, 2, &["red"]);
        wrong["stream"] = json!("wide");
        assert_eq!(memory.update(Some(&wrong), 5.1).color, AssistColor::None);
        assert_eq!(memory.update(None, 5.2).color, AssistColor::None);
    }

    #[test]
    fn a_light_has_to_be_inside_the_camera_it_came_from() {
        let color = |size: [i32; 2]| {
            let mut far = record(5.0, 1, &["green"]);
            far["size"] = json!(size);
            far["tracks"][0]["box"] = json!([1500, 800, 1520, 860]);
            SignalMemory::default().update(Some(&far), 5.0).color
        };
        assert_eq!(color([1928, 1208]), AssistColor::Green);
        assert_eq!(color([1344, 760]), AssistColor::None);
        assert_eq!(color([1920, 1080]), AssistColor::None);
    }

    #[test]
    fn a_new_session_forgets_the_old_color() {
        let mut memory = SignalMemory::default();
        memory.update(Some(&record(5.0, 9, &["green"])), 5.0);
        let mut restarted = record(5.2, 1, &[]);
        restarted["session"] = json!("다음");
        assert_eq!(memory.update(Some(&restarted), 5.2).color, AssistColor::None);
    }
}
