//! Consume a fresh, single voice speed intent; no engagement or pedal
//! commands. Port of carrot's `carrot/assistant_speed.py`.
use serde_json::{json, Value};
use std::{collections::VecDeque, path::PathBuf};

const ROOT: &str = "/dev/shm/carrot-assistant-lane/speed";

fn identity(text: &str) -> bool {
    text.len() == 43
        && text
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}

fn read_json(path: &std::path::Path) -> Value {
    std::fs::read(path)
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or(Value::Null)
}

pub(super) struct Request {
    pub action: String,
    pub target: Option<f64>,
    /// carrot 5a745f058: the gap level (1-4) to write as
    /// `LongitudinalPersonality` + 1.
    pub gap_target: Option<i32>,
}

struct Active {
    id: String,
    action: String,
    previous: f64,
    target: Option<f64>,
    time: f64,
}

fn gap_action(action: &str) -> bool {
    action.starts_with("gap_")
}

pub(super) struct AssistantSpeed {
    root: PathBuf,
    started: f64,
    seen: VecDeque<String>,
    active: Option<Active>,
}

impl AssistantSpeed {
    pub fn new(started: f64) -> Self {
        Self {
            root: ROOT.into(),
            started,
            seen: VecDeque::with_capacity(128),
            active: None,
        }
    }

    pub fn active(&self) -> bool {
        self.active.is_some()
    }

    /// A gap stays active until it is stored, up to 0.5 s after its own cycle: the
    /// driver's buttons count in between.
    pub fn speed_action_active(&self) -> bool {
        self.active.as_ref().is_some_and(|a| !gap_action(&a.action))
    }

    fn publish(&mut self, now: f64, status: &str, reason: &str, current: Option<f64>) {
        let Some(active) = self.active.take() else {
            return;
        };
        let mut result = json!({"id": active.id, "status": status, "reason": reason, "time": now});
        if let Some(current) = current {
            result["previous"] = json!(active.previous);
            result["current"] = json!(current);
        }
        if gap_action(&active.action) {
            result["unit"] = json!("gap_level");
        }
        // The consumed command stays consumed without a result file.
        let path = self.root.join("result.json");
        let _ = std::fs::create_dir_all(&self.root).and_then(|()| {
            let temporary = path.with_extension("tmp");
            std::fs::write(&temporary, result.to_string())?;
            std::fs::rename(&temporary, &path)
        });
    }

    pub fn read(
        &mut self,
        now: f64,
        allowed: bool,
        current: f64,
        minimum: f64,
        maximum: f64,
        gap_state: Option<(i32, i32)>,
    ) -> Option<Request> {
        if self.active.is_some() {
            return None;
        }
        let command = read_json(&self.root.join("request.json"));
        let id = command
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or_default();
        if !identity(id) || self.seen.iter().rev().any(|seen| seen == id) {
            return None;
        }
        if self.seen.len() == 128 {
            self.seen.pop_front();
        }
        self.seen.push_back(id.to_owned());
        let action = command
            .get("action")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_owned();
        let stamp = command.get("time").and_then(Value::as_f64);
        self.active = Some(Active {
            id: id.to_owned(),
            action: action.clone(),
            previous: current,
            target: None,
            time: stamp.unwrap_or(now),
        });
        if openpilot_desire::indicator::assistant::cancelled(&self.root, id) {
            self.publish(now, "cancelled", "permission_revoked", None);
        } else if !stamp.is_some_and(|s| self.started <= s && s <= now && now - s <= 1.) {
            self.publish(now, "expired", "request_expired", None);
        } else if !allowed
            || !current.is_finite()
            || !minimum.is_finite()
            || !maximum.is_finite()
            || !(minimum..=maximum).contains(&current)
        {
            self.publish(now, "rejected", "cruise_inactive_or_driver_override", None);
        } else if matches!(action.as_str(), "gap_set" | "gap_min" | "gap_max") {
            let Some((gap_current, gap_maximum)) =
                gap_state.filter(|(c, m)| (1..=4).contains(c) && (2..=4).contains(m))
            else {
                self.publish(now, "rejected", "gap_unavailable", None);
                return None;
            };
            let target = match action.as_str() {
                "gap_min" => Some(1),
                "gap_max" => Some(gap_maximum),
                _ => command
                    .get("value")
                    .and_then(Value::as_i64)
                    .and_then(|v| i32::try_from(v).ok()),
            };
            if let Some(a) = &mut self.active {
                a.previous = f64::from(gap_current);
            }
            match target.filter(|t| (1..=gap_maximum).contains(t)) {
                None => self.publish(now, "rejected", "gap_out_of_range", None),
                Some(t) if t == gap_current => {
                    self.publish(now, "unchanged", "", Some(f64::from(gap_current)))
                }
                Some(t) => {
                    if let Some(a) = &mut self.active {
                        a.target = Some(f64::from(t));
                    }
                    return Some(Request {
                        action,
                        target: None,
                        gap_target: Some(t),
                    });
                }
            }
        } else if action == "speed_up" {
            return Some(Request {
                action,
                target: None,
                gap_target: None,
            });
        } else if matches!(action.as_str(), "speed_down" | "speed_set") {
            let value = command
                .get("value")
                .and_then(Value::as_i64)
                .filter(|v| (1..=199).contains(v));
            match value {
                None => self.publish(now, "rejected", "invalid_speed", None),
                Some(value) => {
                    let target = if action == "speed_down" {
                        current - value as f64
                    } else {
                        value as f64
                    };
                    if minimum <= target && target <= maximum {
                        if let Some(a) = &mut self.active {
                            a.target = Some(target);
                        }
                        return Some(Request {
                            action,
                            target: Some(target),
                            gap_target: None,
                        });
                    }
                    self.publish(now, "rejected", "speed_out_of_range", None);
                }
            }
        } else {
            self.publish(now, "rejected", "unsupported_command", None);
        }
        None
    }

    /// `gap_current`: `LongitudinalPersonality` + 1, None when unreadable.
    pub fn finish(&mut self, now: f64, current: f64, gap_current: Option<i32>) {
        let Some(active) = &self.active else {
            return;
        };
        let mut current = current;
        if gap_action(&active.action) {
            let Some(gap) = gap_current.filter(|g| (1..=4).contains(g)) else {
                self.publish(now, "unverified", "gap_feedback_unavailable", None);
                return;
            };
            current = f64::from(gap);
            // Params writes land later; observe without repeating the write.
            if active.target.is_some_and(|t| (current - t).abs() > 0.01) && now - active.time < 0.5
            {
                return;
            }
        }
        let Some(active) = &self.active else {
            return;
        };
        if !current.is_finite() || !active.previous.is_finite() {
            self.publish(now, "unverified", "speed_unavailable", None);
            return;
        }
        if active.target.is_some_and(|t| (current - t).abs() > 0.01)
            || (active.action == "speed_up" && current < active.previous)
        {
            self.publish(now, "unverified", "target_overridden", Some(current));
        } else {
            let status = if (current - active.previous).abs() < 0.01 {
                "unchanged"
            } else {
                "applied"
            };
            self.publish(now, status, "", Some(current));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn speed(name: &str) -> AssistantSpeed {
        let root =
            std::env::temp_dir().join(format!("assistant-gap-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();
        AssistantSpeed {
            root,
            started: 0.,
            seen: VecDeque::new(),
            active: None,
        }
    }

    fn request(s: &AssistantSpeed, id: char, action: &str, value: Option<i64>) {
        let command =
            json!({"id": id.to_string().repeat(43), "action": action, "value": value, "time": 10.});
        std::fs::write(s.root.join("request.json"), command.to_string()).unwrap();
    }

    fn result(s: &AssistantSpeed) -> Value {
        read_json(&s.root.join("result.json"))
    }

    /// carrot 5a745f058: voice gap levels are written once and verified from
    /// the parameter after its asynchronous write.
    #[test]
    fn gap_commands_set_verify_and_reject() {
        let mut s = speed("set");
        request(&s, 'a', "gap_set", Some(3));
        let r = s.read(10.1, true, 80., 30., 160., Some((1, 4))).unwrap();
        assert_eq!(r.gap_target, Some(3));
        assert!(
            s.read(10.1, true, 80., 30., 160., Some((1, 4))).is_none(),
            "one at a time"
        );
        s.finish(10.2, 80., Some(1));
        assert!(s.active(), "waits for the parameter write");
        s.finish(10.3, 80., Some(3));
        let out = result(&s);
        assert_eq!(
            (out["status"].as_str(), out["unit"].as_str()),
            (Some("applied"), Some("gap_level"))
        );
        assert_eq!(
            (out["previous"].as_f64(), out["current"].as_f64()),
            (Some(1.), Some(3.))
        );

        request(&s, 'b', "gap_max", None);
        assert!(s.read(10.4, true, 80., 30., 160., Some((3, 3))).is_none());
        assert_eq!(result(&s)["status"], "unchanged");
        request(&s, 'c', "gap_set", Some(4));
        assert!(s.read(10.5, true, 80., 30., 160., Some((1, 3))).is_none());
        assert_eq!(result(&s)["reason"], "gap_out_of_range");
        request(&s, 'd', "gap_min", None);
        assert!(s.read(10.6, true, 80., 30., 160., None).is_none());
        assert_eq!(result(&s)["reason"], "gap_unavailable");
        request(&s, 'e', "gap_set", Some(3));
        std::fs::write(s.root.join("cancel.json"), "{").unwrap();
        assert!(s.read(10.7, true, 80., 30., 160., Some((1, 4))).is_none());
        assert_eq!(result(&s)["reason"], "permission_revoked");
        let _ = std::fs::remove_dir_all(&s.root);
    }

    #[test]
    fn the_lfa_button_counts_while_a_voice_gap_is_being_stored() {
        use openpilot_cereal::{
            car_capnp::car_state::{self, button_event::Type},
            log_capnp::event,
        };
        let mut c = super::super::pedals::tests::cruise();
        c.assistant_speed = speed("lfa");
        request(&c.assistant_speed, 'a', "gap_set", Some(3));
        c.s._lat_enabled = true;
        c.s._cruise_speed_min = 30.;
        c.s.v_cruise_kph = crate::cruise::number::Number::float(80.);
        c.s.cruise_state_available_last = true;
        let mut sm =
            openpilot_messaging::state::State::new(&crate::core::SERVICES, Default::default())
                .unwrap();
        for (now, button) in [(10.1, None), (10.2, Some(true)), (10.3, Some(false))] {
            let mut control = capnp::message::Builder::new_default();
            let mut event = control.init_root::<event::Builder<'_>>();
            event.set_valid(true);
            let mut cc = event.init_car_control();
            cc.set_enabled(true);
            cc.set_long_active(true);
            sm.update(now, &[capnp::serialize::write_message_to_words(&control)])
                .unwrap();
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_v_ego(22.);
            cs.set_gear_shifter(car_state::GearShifter::Drive);
            cs.reborrow().init_cruise_state().set_available(true);
            if let Some(pressed) = button {
                let mut lfa = cs.reborrow().init_button_events(1).get(0);
                lfa.set_type(Type::LfaButton);
                lfa.set_pressed(pressed);
            }
            c.update_at(cs.reborrow_as_reader(), &sm, true, now)
                .unwrap();
            assert!(c.assistant_speed.active(), "{now}");
        }
        assert!(!c.s._lat_enabled);
    }

    fn speed_request(dir: &tempfile::TempDir) -> AssistantSpeed {
        let mut reader = AssistantSpeed::new(10.);
        reader.root = dir.path().to_owned();
        let command = json!({
            "id": "a".repeat(43), "time": 11., "action": "speed_set", "value": 60
        });
        std::fs::write(dir.path().join("request.json"), command.to_string()).unwrap();
        reader
    }

    #[test]
    fn missing_feedback_never_reports_applied_or_retries_the_speed_change() {
        let dir = tempfile::tempdir().unwrap();
        let mut reader = speed_request(&dir);
        let intent = reader.read(11., true, 70., 30., 145., None).unwrap();
        assert_eq!(intent.target, Some(60.));
        reader.finish(11., f64::NAN, None);
        let result = read_json(&dir.path().join("result.json"));
        assert_eq!(result["status"], "unverified");
        assert!(result.get("current").is_none());
        assert!(!reader.active());
        assert!(reader.read(11.1, true, 70., 30., 145., None).is_none());
    }

    #[test]
    fn invalid_input_or_driver_override_consumes_the_intent() {
        for (now, allowed, current) in [
            (10.9, true, 70.),
            (12.1, true, 70.),
            (11., true, f64::INFINITY),
            (11., true, f64::NAN),
            (11., false, 70.),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let mut reader = speed_request(&dir);
            assert!(reader
                .read(now, allowed, current, 30., 145., None)
                .is_none());
            assert!(reader.read(11.1, true, 70., 30., 145., None).is_none());
            assert!(!reader.active());
        }
    }

    #[test]
    fn verified_target_and_override_have_distinct_results() {
        for (current, expected) in [(60., "applied"), (62., "unverified")] {
            let dir = tempfile::tempdir().unwrap();
            let mut reader = speed_request(&dir);
            assert!(reader.read(11., true, 70., 30., 145., None).is_some());
            reader.finish(11., current, None);
            let result = read_json(&dir.path().join("result.json"));
            assert_eq!(result["status"], expected);
            assert_eq!(result["previous"], 70.);
            assert_eq!(result["current"], current);
        }
    }
}
