//! Passive presentation policy ported from carrot-wip dm_preview.py.
pub struct Input {
    pub monitoring_fresh: bool,
    pub camera_unavailable: bool,
    pub driver_fresh: bool,
    pub face_detected: bool,
    pub distracted: bool,
    pub lockout: bool,
    pub wheel_policy: bool,
}
pub fn sample_fresh(now: f64, timestamp: f64) -> bool {
    timestamp > 0.0 && (0.0..0.5).contains(&(now - timestamp))
}
pub fn state(input: Input) -> (&'static str, &'static str) {
    if !input.monitoring_fresh {
        ("waiting", "DM CHECK")
    } else if input.lockout {
        ("warning", "DM LIMIT")
    } else if input.camera_unavailable {
        ("wheel", "DM HANDS")
    } else if !input.driver_fresh {
        ("waiting", "DM CHECK")
    } else if !input.face_detected {
        ("searching", "DM FACE?")
    } else if input.distracted {
        ("warning", "DM ALERT")
    } else if input.wheel_policy {
        ("wheel", "DM HANDS")
    } else {
        ("tracking", "DM FACE")
    }
}
pub fn rect(x: f64, y: f64, width: f64, height: f64, compact: bool) -> [f64; 4] {
    if compact {
        [x + width - 154.0, y + height - 96.0, 84.0, 84.0]
    } else {
        [x + 40.0, y + 220.0, 260.0, 180.0]
    }
}
