//! `tools/jetlink/hud_signal.py`: bounded display-only traffic-signal metadata,
//! never a planner or model input. Validation follows carrot's
//! `selfdrive/carrot/signal_display.py` (`valid_record`, `visible_tracks`).
use serde_json::{json, Value};

pub const DISPLAY_PATH: &str = "/dev/shm/carrot_signal_display.json";
const MAX_BYTES: usize = 8192;
const MAX_WIRE_BYTES: usize = 4096;
const DISPLAY_HOLD: f64 = 2.0;
const SIZE: (f64, f64) = (1344., 760.);

fn int(value: &Value) -> Option<i64> {
    value.as_i64().filter(|_| value.is_i64() || value.is_u64())
}

/// `valid_record(record, now, camera_frame, hold=True)` with the camera frame
/// `(frame_id, now, *SIZE, False)` that `clean_record` uses.
fn valid_record(record: &Value, now: f64, fid: i64) -> bool {
    let (limit, skew, frames) = (DISPLAY_HOLD, DISPLAY_HOLD, 40);
    let Some(stamp) = record["timestamp"].as_f64() else {
        return false;
    };
    let Some(record_fid) = int(&record["frame_id"]) else {
        return false;
    };
    record["version"] == 1
        && record["stream"] == "road"
        && record["size"] == json!([1344, 760])
        && (0. ..=limit).contains(&(now - stamp))
        && (now - stamp).abs() <= skew
        && (fid - record_fid).abs() <= frames
        && record["session"].as_str().is_some_and(|s| !s.is_empty())
        && record["tracks"].as_array().is_some_and(|t| t.len() <= 20)
}

fn visible(track: &Value) -> bool {
    let Some(b) = track["box"].as_array() else {
        return false;
    };
    let v: Vec<f64> = b.iter().filter_map(Value::as_f64).collect();
    v.len() == 4
        && b.len() == 4
        && v.iter().all(|x| x.is_finite())
        && 0. <= v[0]
        && v[0] < v[2]
        && v[2] <= SIZE.0
        && 0. <= v[1]
        && v[1] < v[3]
        && v[3] <= SIZE.1
        && track["age"].as_f64() == Some(0.)
        && int(&track["id"]).is_some_and(|id| 0 < id && id < 1_000_000)
}

fn color(value: &Value) -> &'static str {
    match value.as_str() {
        Some("red") => "red",
        Some("green") => "green",
        _ => "unknown",
    }
}

/// Allowlist the display schema and discard non-current detections.
pub fn clean_record(value: &Value, now: f64) -> Option<Value> {
    let stamp = value["timestamp"].as_f64().filter(|v| v.is_finite())?;
    let fid = int(&value["frame_id"]).filter(|f| (0..1 << 32).contains(f))?;
    let session = value["session"]
        .as_str()
        .filter(|s| !s.is_empty() && s.len() <= 128)?;
    if !valid_record(value, now, fid) {
        return None;
    }
    let tracks: Vec<Value> = value["tracks"]
        .as_array()?
        .iter()
        .filter(|t| visible(t))
        .map(|t| {
            json!({"id": t["id"], "box": t["box"], "age": 0,
                   "state": color(&t["state"]), "raw": color(&t["raw"])})
        })
        .collect();
    let result = json!({"version":1,"stream":"road","size":[1344,760],"timestamp":stamp,
                        "frame_id":fid,"session":session,"tracks":tracks});
    let envelope = json!({"version":1,"enabled":true,"record":result});
    (serde_json::to_vec(&envelope).ok()?.len() <= MAX_WIRE_BYTES).then_some(result)
}

/// `signal_display.display_requested`, as the Rust UI reads it.
fn display_requested(params: Option<&openpilot_params::Params>) -> bool {
    params
        .and_then(|params| params.get("SignalAssistMode").ok().flatten())
        .and_then(|bytes| String::from_utf8(bytes).ok())
        .and_then(|text| text.trim().parse::<i64>().ok())
        .is_some_and(|mode| matches!(mode, 1 | 2))
}

pub fn signal_packet(now: f64, params: Option<&openpilot_params::Params>) -> Value {
    let enabled = display_requested(params);
    let record = enabled
        .then(|| std::fs::read(DISPLAY_PATH).ok())
        .flatten()
        .filter(|raw| raw.len() <= MAX_BYTES)
        .and_then(|raw| serde_json::from_slice::<Value>(&raw).ok())
        .and_then(|value| clean_record(&value, now));
    json!({"version":1,"enabled":enabled,"record":record})
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(now: f64) -> Value {
        json!({"version":1,"stream":"road","size":[1344,760],"timestamp":now - 0.1,"frame_id":100,
               "session":"s","engine":"legacy","tracks":[
                 {"id":3,"box":[10,20,30,40],"state":"red","age":0,"raw":"red"},
                 {"id":4,"box":[10,20,5,40],"state":"red","age":0,"raw":"red"},
                 {"id":5,"box":[10,20,30,40],"state":"red","age":2,"raw":"yellow"}]})
    }

    #[test]
    fn keeps_only_current_valid_tracks_in_the_display_schema() {
        let now = 50.0;
        let cleaned = clean_record(&record(now), now).unwrap();
        assert_eq!(cleaned["tracks"].as_array().unwrap().len(), 1);
        assert_eq!(cleaned["tracks"][0]["raw"], "red");
        assert!(cleaned.get("engine").is_none());
    }

    #[test]
    fn rejects_stale_or_foreign_records() {
        let now = 50.0;
        assert!(clean_record(&record(now), now + 3.0).is_none());
        let mut wide = record(now);
        wide["stream"] = json!("wide");
        assert!(clean_record(&wide, now).is_none());
    }
}
