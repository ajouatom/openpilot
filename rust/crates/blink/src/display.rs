//! Observes decisions after policy evaluation; never part of actuation.
//! Port of carrot's `tools/jetlink/blink_display.py` Publisher and
//! `common/indicator_display.py` `clean`.
use super::{observed::Meta, policy::Hold, Side};
use openpilot_desire::types::Car;
use serde_json::{json, Value};
use std::path::PathBuf;

pub const PATH: &str = "/dev/shm/carrot-indicator-display.json";
pub const MAX_AGE: f64 = 0.6;
pub const ORIGINS: [&str; 9] = [
    "turn",
    "lane",
    "tbt",
    "manual",
    "manual_turn",
    "model_path",
    "model_desire",
    "model_turn",
    "bluetooth",
];
pub const REASONS: [&str; 35] = [
    "confirming",
    "approach",
    "turning",
    "boundary",
    "waiting_conditions",
    "front",
    "bsd",
    "admission",
    "inputs",
    "peer",
    "completed",
    "returned",
    "geometry",
    "relabel",
    "driver_opposite",
    "driver",
    "driver_override",
    "route_or_distance",
    "route",
    "timeout",
    "cancelled",
    "ended",
    "disabled",
    "start",
    "atc",
    "turn_started",
    "maneuver",
    "interrupted",
    "route_jump",
    "invalid",
    "active",
    "waiting",
    "changing",
    "finishing",
    "trigger",
];
const STATES: [&str; 4] = ["prepare", "request", "confirmed", "ended"];

/// `indicator_display.clean`: a bounded, validated display record.
pub fn clean(value: &Value, now: f64) -> Option<Value> {
    let stamp = value.get("stamp")?.as_f64()?;
    let text = |key: &str| value.get(key).and_then(Value::as_str);
    if !stamp.is_finite()
        || !(0. ..MAX_AGE).contains(&(now - stamp))
        || value.get("version").and_then(Value::as_i64) != Some(1)
        || !STATES.contains(&text("state")?)
        || !ORIGINS.contains(&text("origin")?)
        || !matches!(text("direction")?, "left" | "right")
        || !REASONS.contains(&text("reason")?)
        || !matches!(text("lamp")?, "left" | "right" | "both" | "off" | "unknown")
    {
        return None;
    }
    let mut out = serde_json::Map::new();
    for key in [
        "version",
        "stamp",
        "state",
        "origin",
        "direction",
        "reason",
        "lamp",
    ] {
        out.insert(key.into(), value[key].clone());
    }
    if text("state") == Some("confirmed") && matches!(text("origin"), Some("turn" | "lane")) {
        if let Some(id) = text("atcHoldId").filter(|id| !id.is_empty() && id.len() <= 100) {
            out.insert("atcHoldId".into(), json!(id));
        }
    }
    Some(Value::Object(out))
}

/// Keep the display identity through a transport relight, which needs its own ACK.
#[derive(Default)]
pub(crate) struct AtcHold {
    id: Option<String>,
    confirmed_transport: Option<String>,
}

impl AtcHold {
    pub(crate) fn invalidate(&mut self) {
        self.confirmed_transport = None;
    }

    pub(crate) fn update(
        &mut self,
        hold: Option<&Hold>,
        previous_id: Option<&str>,
        relit: bool,
        valid_ack: bool,
        lamp: bool,
    ) -> Option<&str> {
        let Some(hold) = hold else {
            *self = Self::default();
            return None;
        };
        let transport = hold.id.as_str();
        if previous_id != Some(transport) && !relit {
            self.id = Some(hold.id.clone());
        }
        if !valid_ack {
            self.invalidate();
        } else if lamp && self.confirmed_transport.as_deref() != Some(transport) {
            self.confirmed_transport = Some(hold.id.clone());
        }
        self.id
            .as_deref()
            .filter(|_| self.confirmed_transport.as_deref() == Some(transport))
    }
}

pub struct DisplayInput<'a> {
    pub now: f64,
    pub mode: i32,
    pub ok: bool,
    pub car: &'a Car,
    pub meta: Option<&'a Meta>,
    pub hold: Option<&'a Hold>,
    pub activated: bool,
    pub atc_hold_id: Option<&'a str>,
    /// Peer state, `"missing"` when stale.
    pub peer: &'a str,
    pub automatic_reason: &'static str,
    pub tbt_phase: &'static str,
    pub tbt_reason: &'static str,
    pub tbt_enabled: bool,
    pub front_clear: bool,
    pub observed_source: &'a str,
    pub auto_valid: bool,
    pub cancelled_turn: Option<Side>,
    pub atc_type: &'a str,
}

pub struct Publisher {
    path: PathBuf,
    next_write: f64,
    previous: Option<Value>,
    ended: Option<Value>,
    ended_at: f64,
    published_atc_id: Option<String>,
}

impl Default for Publisher {
    fn default() -> Self {
        Self {
            path: PATH.into(),
            next_write: 0.,
            previous: None,
            ended: None,
            ended_at: 0.,
            published_atc_id: None,
        }
    }
}

const PREPARE_SOURCES: [&str; 5] = [
    "manual",
    "manual_turn",
    "model_path",
    "model_turn",
    "model_desire",
];

impl Publisher {
    pub fn update(&mut self, i: DisplayInput<'_>) {
        let mut value = None;
        if i.mode != 0 {
            if let Some(hold) = i.hold {
                let tbt_active = matches!(i.tbt_phase, "waiting" | "changing" | "finishing");
                let origin = match hold.source.as_str() {
                    "observation" => i.observed_source,
                    "tbt_display" => "tbt",
                    "lane" if tbt_active => "tbt",
                    other => other,
                };
                let reason = match origin {
                    "turn" => i.automatic_reason,
                    "tbt" => i.tbt_reason,
                    "manual_turn" => "turning",
                    _ => "active",
                };
                value = Some(json!({"origin": origin, "direction": hold.direction.name(),
                    "state": if i.activated { "confirmed" } else { "request" },
                    "reason": if i.activated || i.peer == "ready" { reason } else { "peer" }}));
            } else if let (true, Some(meta)) = (i.ok, i.meta) {
                let direction = match meta.prepare_direction {
                    1 => Some(Side::Left),
                    2 => Some(Side::Right),
                    _ => None,
                };
                let observed = match meta.observed_indicator {
                    1 => Some(Side::Left),
                    2 => Some(Side::Right),
                    _ => None,
                };
                if let Some(d) =
                    direction.filter(|_| PREPARE_SOURCES.contains(&meta.prepare_source.as_str()))
                {
                    value = Some(json!({"origin": meta.prepare_source, "direction": d.name(),
                        "state": "prepare",
                        "reason": if meta.prepare_source == "manual" { "boundary" } else { "confirming" }}));
                } else if let Some(d) =
                    observed.filter(|_| PREPARE_SOURCES.contains(&i.observed_source))
                {
                    value = Some(json!({"origin": i.observed_source, "direction": d.name(),
                        "state": "prepare",
                        "reason": if i.peer != "ready" { "peer" } else { "admission" }}));
                } else if i.auto_valid
                    && meta.lane_change_state == "preLaneChange"
                    && matches!(
                        i.atc_type,
                        "atc left" | "atc right" | "fork left" | "fork right"
                    )
                {
                    let side = i.atc_type.rsplit(' ').next().unwrap_or("right");
                    if Side::parse(side) != i.cancelled_turn {
                        value = Some(
                            json!({"origin": "lane", "direction": side, "state": "prepare",
                            "reason": "waiting_conditions"}),
                        );
                    }
                } else if i.tbt_enabled
                    && matches!(i.tbt_phase, "idle" | "cooldown")
                    && matches!(i.tbt_reason, "confirming" | "waiting_conditions")
                {
                    let mut reason = i.tbt_reason;
                    if reason == "waiting_conditions" {
                        if i.car.right_blindspot {
                            reason = "bsd";
                        } else if !i.front_clear {
                            reason = "front";
                        }
                    }
                    value = Some(
                        json!({"origin": "tbt", "direction": "right", "state": "prepare",
                        "reason": reason}),
                    );
                }
            }
        }
        if value.is_some() {
            self.previous.clone_from(&value);
            self.ended = None;
        } else if let Some(previous) = self.previous.take() {
            let origin = previous["origin"].as_str().unwrap_or("");
            let mut reason = match origin {
                "turn" => i.automatic_reason,
                "tbt" => i.tbt_reason,
                _ => i.observed_source,
            };
            if i.mode == 0 {
                reason = "disabled";
            } else if !i.ok {
                reason = "inputs";
            } else if i.peer == "driver_override" {
                reason = "driver_override";
            }
            let reason = if REASONS.contains(&reason) {
                reason
            } else {
                "ended"
            };
            let mut ended = previous;
            ended["state"] = json!("ended");
            ended["reason"] = json!(reason);
            self.ended = Some(ended);
            self.ended_at = i.now;
        }
        if value.is_none() && i.now - self.ended_at < 2. {
            value.clone_from(&self.ended);
        }
        let atc_hold_id = i.atc_hold_id.filter(|_| {
            value.as_ref().is_some_and(|v| {
                v["state"] == "confirmed" && matches!(v["origin"].as_str(), Some("turn" | "lane"))
            })
        });
        if i.now < self.next_write && self.published_atc_id.as_deref() == atc_hold_id {
            return;
        }
        self.next_write = i.now + 0.2;
        let lamp = if !i.ok {
            "unknown"
        } else {
            match (i.car.left_blinker, i.car.right_blinker) {
                (true, true) => "both",
                (true, false) => "left",
                (false, true) => "right",
                _ => "off",
            }
        };
        let record = value.and_then(|mut v| {
            v["version"] = json!(1);
            v["stamp"] = json!(i.now);
            v["lamp"] = json!(lamp);
            if let Some(id) = atc_hold_id {
                v["atcHoldId"] = json!(id);
            }
            clean(&v, i.now)
        });
        // Display metadata only: failures never change commands or leases.
        if self.write(record.as_ref()) {
            self.published_atc_id = atc_hold_id.map(str::to_owned);
        }
    }

    pub(crate) fn invalidate_atc(&mut self) {
        let Some(id) = self.published_atc_id.as_deref() else {
            return;
        };
        let still_published = std::fs::read(&self.path)
            .ok()
            .and_then(|bytes| serde_json::from_slice::<Value>(&bytes).ok())
            .is_some_and(|record| record["atcHoldId"].as_str() == Some(id));
        if !still_published || self.write(None) {
            self.published_atc_id = None;
        }
    }

    fn write(&self, record: Option<&Value>) -> bool {
        let temporary = self.path.with_extension("tmp");
        let text = record.map_or_else(|| "null".to_owned(), Value::to_string);
        std::fs::write(&temporary, text).is_ok() && std::fs::rename(&temporary, &self.path).is_ok()
    }
}

impl Drop for Publisher {
    fn drop(&mut self) {
        self.invalidate_atc();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn turn(id: &str) -> Hold {
        Hold {
            id: id.to_owned(),
            direction: Side::Left,
            source: "turn".to_owned(),
            time: 1.,
            device: None,
        }
    }

    #[test]
    fn atc_hold_id_requires_ack_and_lamp_and_survives_a_relit_transport() {
        let mut state = AtcHold::default();
        let main = turn("main");
        let relit = turn("relit");
        assert_eq!(state.update(Some(&main), None, false, false, true), None);
        assert_eq!(
            state.update(Some(&main), Some("main"), false, true, false),
            None
        );
        assert_eq!(
            state.update(Some(&main), Some("main"), false, true, true),
            Some("main")
        );
        assert_eq!(
            state.update(Some(&main), Some("main"), false, true, false),
            Some("main")
        );
        assert_eq!(
            state.update(Some(&relit), Some("main"), true, false, false),
            None
        );
        assert_eq!(
            state.update(Some(&relit), Some("relit"), false, true, true),
            Some("main")
        );
        assert_eq!(
            state.update(Some(&relit), Some("relit"), false, false, true),
            None
        );
        assert_eq!(state.update(None, Some("relit"), false, false, false), None);
        // Reclassifying an already held non-ATC request cannot confirm it as ATC.
        assert_eq!(
            state.update(Some(&main), Some("main"), false, true, true),
            None
        );
    }

    #[test]
    fn atc_hold_id_clean_keeps_only_valid_confirmed_atc_origins() {
        let mut record = json!({"version": 1, "stamp": 1., "state": "confirmed",
            "origin": "turn", "direction": "left", "reason": "approach", "lamp": "off",
            "atcHoldId": "main"});
        assert_eq!(clean(&record, 1.).unwrap()["atcHoldId"], "main");
        record["origin"] = json!("lane");
        assert_eq!(clean(&record, 1.).unwrap()["atcHoldId"], "main");
        record["origin"] = json!("tbt");
        assert!(clean(&record, 1.).unwrap().get("atcHoldId").is_none());
        record["origin"] = json!("turn");
        for state in ["request", "prepare", "ended"] {
            record["state"] = json!(state);
            assert!(clean(&record, 1.).unwrap().get("atcHoldId").is_none());
        }
        record["state"] = json!("confirmed");
        record["atcHoldId"] = json!("x".repeat(101));
        assert!(clean(&record, 1.).unwrap().get("atcHoldId").is_none());
    }

    #[test]
    fn atc_hold_id_is_removed_before_the_next_display_poll() {
        let mut publisher = Publisher::default();
        publisher.path = std::env::temp_dir().join(format!(
            "openpilot-blink-atc-display-{}.json",
            std::process::id()
        ));
        let hold = turn("main");
        let car = Car {
            left_blinker: true,
            ..Car::default()
        };
        let frame = |now, active: bool| DisplayInput {
            now,
            mode: 2,
            ok: true,
            car: &car,
            meta: None,
            hold: active.then_some(&hold),
            activated: active,
            atc_hold_id: active.then_some("main"),
            peer: "ready",
            automatic_reason: if active {
                "approach"
            } else {
                "driver_opposite"
            },
            tbt_phase: "idle",
            tbt_reason: "idle",
            tbt_enabled: false,
            front_clear: false,
            observed_source: "",
            auto_valid: true,
            cancelled_turn: (!active).then_some(Side::Left),
            atc_type: "turn left",
        };
        let read = |publisher: &Publisher| -> Value {
            serde_json::from_slice(&std::fs::read(&publisher.path).unwrap()).unwrap()
        };
        publisher.update(frame(1., true));
        assert_eq!(read(&publisher)["atcHoldId"], "main");
        publisher.update(frame(1.05, false));
        let ended = read(&publisher);
        assert_eq!(ended["state"], "ended");
        assert_eq!(ended["reason"], "driver_opposite");
        assert!(ended.get("atcHoldId").is_none());
        std::fs::remove_file(&publisher.path).unwrap();
    }
}
