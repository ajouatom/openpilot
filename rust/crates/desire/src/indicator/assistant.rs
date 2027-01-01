//! One-shot assistant intent; the existing lane-change FSM still owns
//! motion. Separate from physical remote input: a web authorization cannot
//! impersonate a Bluetooth button, steering torque or a lamp acknowledgement.
//! Port of carrot's `desire_lib/assistant_lane.py`.
use super::echo::TapEcho;
use crate::types::Car;
use serde_json::{json, Value};
use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
};

pub const ROOT: &str = "/dev/shm/carrot-assistant-lane";
const TERMINAL: [&str; 6] = [
    "completed",
    "rejected",
    "expired",
    "interrupted",
    "unverified",
    "cancelled",
];

/// `IDENTITY`: `^[A-Za-z0-9_-]{43}$`.
pub fn identity(text: &str) -> bool {
    text.len() == 43
        && text
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}

fn read_json(path: &Path) -> Value {
    std::fs::read(path)
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or(Value::Null)
}

/// Whether `root/cancel.json` revokes the request `id`. No file is the normal case; one
/// that cannot be read never grants a request (carrot `assistant_publisher.py`).
pub fn cancelled(root: &Path, id: &str) -> bool {
    let value = match std::fs::read(root.join("cancel.json")) {
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return false,
        Ok(bytes) if bytes.len() <= 4096 => serde_json::from_slice(&bytes).ok(),
        _ => None,
    };
    value
        .filter(Value::is_object)
        .is_none_or(|value| value.get("id").and_then(Value::as_str) == Some(id))
}

fn atomic_json(path: &Path, value: &Value) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let temporary = path.with_extension("tmp");
    std::fs::write(&temporary, value.to_string())?;
    std::fs::rename(&temporary, path)
}

#[derive(Clone, Debug)]
pub struct Active {
    pub id: String,
    pub direction: String,
    pub began: bool,
    finishing: bool,
    crossed: bool,
    accepted: f64,
    signal_route: String,
    signal_since: Option<f64>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SideState {
    pub available: bool,
    pub blindspot: bool,
}

/// What `before` reads from the FSM and vehicle.
#[derive(Clone, Debug, Default)]
pub struct State {
    pub valid: bool,
    pub lateral_active: bool,
    pub drive: bool,
    pub trailer: bool,
    pub speed: f64,
    pub phase: &'static str,
    pub driver_busy: bool,
    pub indicator_driver_busy: bool,
    pub driver_override: bool,
    pub other_request: bool,
    pub left: SideState,
    pub right: SideState,
}

#[derive(Debug)]
pub struct AssistantLane {
    root: PathBuf,
    fingerprint: String,
    native_signal: bool,
    started: Option<f64>,
    seen: VecDeque<String>,
    pub active: Option<Active>,
    last_publish: f64,
    result: Option<Value>,
    last_tick: Option<f64>,
    tap_echo: TapEcho,
}

impl Default for AssistantLane {
    fn default() -> Self {
        Self::new(ROOT, "", false)
    }
}

impl AssistantLane {
    pub fn new(root: impl Into<PathBuf>, fingerprint: &str, native_signal: bool) -> Self {
        Self {
            root: root.into(),
            fingerprint: fingerprint.into(),
            native_signal,
            started: None,
            seen: VecDeque::with_capacity(128),
            active: None,
            last_publish: 0.,
            result: None,
            last_tick: None,
            tap_echo: TapEcho::default(),
        }
    }

    pub fn publish(&mut self, now: f64, status: &str, reason: &str) {
        let Some(active) = &self.active else {
            return;
        };
        let mut value = json!({"id": active.id, "status": status, "reason": reason});
        if matches!(active.direction.as_str(), "left" | "right") {
            value["direction"] = json!(active.direction);
        }
        if TERMINAL.contains(&status) {
            self.active = None;
        }
        if self.result.as_ref() != Some(&value) || now - self.last_publish >= 0.25 {
            let mut record = value.clone();
            record["time"] = json!(now);
            // Missing feedback cannot undo a rejection or cancellation.
            if atomic_json(&self.root.join("result.json"), &record).is_ok() {
                self.result = Some(value);
                self.last_publish = now;
            }
        }
    }

    fn blocked(&self, state: &State, direction: &str) -> &'static str {
        if !state.valid {
            return "vehicle_state_unavailable";
        }
        if !state.lateral_active {
            return "lateral_control_inactive";
        }
        if !state.drive || state.trailer {
            return "vehicle_condition";
        }
        if !state.speed.is_finite() || state.speed < 30. / 3.6 {
            return "below_lane_change_speed";
        }
        if state.driver_busy
            || state.other_request
            || (self.signal_route() != "ordinary" && state.indicator_driver_busy)
        {
            return "driver_or_other_maneuver";
        }
        let side = if direction == "left" {
            state.left
        } else {
            state.right
        };
        if side.blindspot {
            return "blindspot";
        }
        if !side.available {
            return "lane_unavailable";
        }
        ""
    }

    /// `(direction to request, cancel our not-yet-started preparation)`.
    pub fn before(&mut self, now: f64, state: &State) -> (Option<String>, bool) {
        let started = if now.is_finite() && now >= 0. {
            *self.started.get_or_insert(now)
        } else {
            f64::INFINITY
        };
        let gap = self
            .last_tick
            .is_some_and(|t| !(0. ..=0.35).contains(&(now - t)));
        self.last_tick = Some(now);
        let command = read_json(&self.root.join("request.json"));
        let id = command
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or_default();
        if identity(id) && !self.seen.iter().rev().any(|seen| seen == id) {
            if self.seen.len() == 128 {
                self.seen.pop_front();
            }
            self.seen.push_back(id.to_owned());
            if self.active.is_none() {
                let direction = command
                    .get("direction")
                    .and_then(Value::as_str)
                    .unwrap_or_default()
                    .to_owned();
                self.active = Some(Active {
                    id: id.to_owned(),
                    direction: direction.clone(),
                    began: false,
                    finishing: false,
                    crossed: false,
                    accepted: now,
                    signal_route: String::new(),
                    signal_since: None,
                });
                let stamp = command.get("time").and_then(Value::as_f64);
                if !matches!(direction.as_str(), "left" | "right")
                    || !stamp.is_some_and(|s| started <= s && s <= now && now - s <= 1.)
                {
                    self.publish(now, "expired", "request_expired");
                } else if state.phase != "off" {
                    self.publish(now, "rejected", "maneuver_already_active");
                } else {
                    let route = self.indicator_route(now);
                    if let Some(a) = &mut self.active {
                        a.signal_route = route;
                    }
                    let reason = self.blocked(state, &direction);
                    if !reason.is_empty() {
                        self.publish(now, "rejected", reason);
                    }
                }
            }
        }
        let Some(active) = &self.active else {
            return (None, false);
        };
        if cancelled(&self.root, &active.id) {
            let cancel = !active.began;
            self.publish(
                now,
                if cancel { "cancelled" } else { "interrupted" },
                "permission_revoked",
            );
            return (None, cancel);
        }
        if active.began {
            // Never force a steering/path transition once a maneuver is underway.
            if !state.valid || !state.lateral_active || state.driver_override {
                self.publish(now, "interrupted", "driver_override_or_state_lost");
            } else if !(0. ..=15.).contains(&(now - active.accepted)) {
                self.publish(now, "unverified", "completion_not_observed");
            }
            return (None, false);
        }
        let reason = self.blocked(state, &active.direction);
        if !reason.is_empty() || gap || !(0. ..=3.).contains(&(now - active.accepted)) {
            let timeout = if self.signal_id().is_empty() {
                "start_not_observed"
            } else {
                "indicator_not_confirmed"
            };
            self.publish(
                now,
                if reason.is_empty() {
                    "expired"
                } else {
                    "rejected"
                },
                if reason.is_empty() { timeout } else { reason },
            );
            return (None, true);
        }
        let direction = active.direction.clone();
        self.publish(now, "waiting", "existing_lane_change_conditions");
        (Some(direction), false)
    }

    fn indicator_route(&self, now: f64) -> String {
        if self.native_signal {
            return "native".into();
        }
        let available = read_json(&self.root.join("indicator-device.json"));
        if !self.fingerprint.is_empty()
            && available.get("fingerprint").and_then(Value::as_str)
                == Some(self.fingerprint.as_str())
        {
            let stamp = available.get("time").and_then(Value::as_f64);
            let route = available.get("route").and_then(Value::as_str);
            if let (Some(stamp), Some(route)) = (stamp, route) {
                if (0. ..0.6).contains(&(now - stamp)) && identity(route) {
                    return route.into();
                }
            }
        }
        "ordinary".into()
    }

    pub fn signal_route(&self) -> &str {
        self.active.as_ref().map_or("", |a| a.signal_route.as_str())
    }

    pub fn signal_id(&self) -> &str {
        self.active
            .as_ref()
            .filter(|a| a.signal_since.is_some())
            .map_or("", |a| a.id.as_str())
    }

    pub fn own_tap(&mut self, now: f64, car: &Car) -> bool {
        if self.signal_id().is_empty() || car.blinker_lever == 0 {
            return false;
        }
        let value = read_json(&self.root.join("signal.json"));
        let Some(active) = &self.active else {
            return false;
        };
        if value.get("id").and_then(Value::as_str) != Some(active.id.as_str())
            || value.get("route").and_then(Value::as_str) != Some(active.signal_route.as_str())
            || value.get("direction").and_then(Value::as_str) != Some(active.direction.as_str())
        {
            return false;
        }
        let direction = if active.direction == "left" { 1 } else { 2 };
        let feedback = json!({"stamp": value.get("time"), "tap": value.get("tap")});
        self.tap_echo
            .matches(now, car, direction, 0., Some(&feedback))
    }

    pub fn request_signal(&mut self, now: f64, direction: &str, car: &Car) -> bool {
        let Some(active) = &mut self.active else {
            return false;
        };
        if active.direction != direction {
            return false;
        }
        let since = *active.signal_since.get_or_insert(now);
        // An external adapter follows the admitted maneuver; only native
        // output needs vehicle feedback before laneChangeStarting.
        if active.signal_route != "native" {
            return true;
        }
        let feedback = read_json(&self.root.join("signal.json"));
        let stamp = feedback.get("time").and_then(Value::as_f64);
        feedback.get("confirmed") == Some(&Value::Bool(true))
            && feedback.get("id").and_then(Value::as_str) == Some(active.id.as_str())
            && feedback.get("direction").and_then(Value::as_str) == Some(direction)
            && stamp.is_some_and(|s| since <= s && s <= now && now - s < 0.35)
            && feedback.get("route").and_then(Value::as_str) == Some(active.signal_route.as_str())
            && !(if direction == "left" {
                car.right_blinker
            } else {
                car.left_blinker
            })
    }

    pub fn after(&mut self, now: f64, phase: &str, direction: &str, crossed: bool) {
        let Some(active) = &mut self.active else {
            return;
        };
        if matches!(phase, "laneChangeStarting" | "laneChangeFinishing") {
            if direction != active.direction {
                self.publish(now, "interrupted", "different_maneuver");
                return;
            }
            active.began = true;
            active.crossed |= crossed;
            active.finishing |= phase == "laneChangeFinishing";
            self.publish(now, "running", "lane_change_in_progress");
        } else if !self.signal_id().is_empty()
            && !self.active.as_ref().is_some_and(|a| a.began)
            && phase != "preLaneChange"
        {
            self.publish(now, "rejected", "lane_conditions_changed");
        } else if let Some(active) = &self.active {
            if active.began {
                // An FSM reset or timeout alone never proves a crossing.
                let done = active.finishing && active.crossed;
                self.publish(
                    now,
                    if done { "completed" } else { "unverified" },
                    if done { "" } else { "completion_not_observed" },
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{atomic_json, cancelled, json, read_json, AssistantLane, SideState, State};

    #[test]
    fn a_revocation_that_cannot_be_read_cancels() {
        let root = std::env::temp_dir().join(format!("assistant-cancel-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let path = root.join("cancel.json");
        assert!(!cancelled(&root, "mine"));
        let long = format!("{{}}{}", " ".repeat(4095));
        for (text, expected) in [
            (r#"{"id":"mine"}"#, true),
            (r#"{"id":"other"}"#, false),
            ("{}", false),
            (&long[..4096], false),
            (&long, true),
            ("", true),
            ("{\"id\":\"oth", true),
            ("null", true),
            ("[]", true),
        ] {
            std::fs::write(&path, text).unwrap();
            assert_eq!(cancelled(&root, "mine"), expected, "{text:.20}");
        }
        std::fs::remove_file(&path).unwrap();
        std::fs::create_dir(&path).unwrap();
        assert!(cancelled(&root, "mine"));
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn a_discontinuous_clock_cancels_only_preparation() {
        let root = std::env::temp_dir().join(format!("assistant-lane-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let state = State {
            valid: true,
            lateral_active: true,
            drive: true,
            speed: 15.,
            phase: "off",
            left: SideState {
                available: true,
                blindspot: false,
            },
            ..Default::default()
        };
        let command = json!({"id": "a".repeat(43), "time": 10., "direction": "left"});
        atomic_json(&root.join("request.json"), &command).unwrap();
        for now in [9.9, 10.4, f64::NAN] {
            let mut lane = AssistantLane::new(&root, "", false);
            assert_eq!(lane.before(10., &state).0.as_deref(), Some("left"));
            assert_eq!(lane.before(now, &state), (None, true));
            assert!(lane.active.is_none());
            assert_eq!(read_json(&root.join("result.json"))["status"], "expired");
            assert_eq!(lane.before(10.1, &state), (None, false));
        }
        let mut lane = AssistantLane::new(&root, "", false);
        assert_eq!(lane.before(10., &state).0.as_deref(), Some("left"));
        lane.after(10., "laneChangeStarting", "left", false);
        assert_eq!(lane.before(9.9, &state), (None, false));
        assert_eq!(read_json(&root.join("result.json"))["status"], "unverified");
        std::fs::write(root.join("cancel.json"), "{").unwrap();
        let mut lane = AssistantLane::new(&root, "", false);
        assert_eq!(lane.before(10., &state), (None, true));
        assert_eq!(read_json(&root.join("result.json"))["status"], "cancelled");
        std::fs::remove_dir_all(root).unwrap();
    }
}
