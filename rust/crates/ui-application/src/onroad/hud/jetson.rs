use crate::{context::Context, state::messages};
use openpilot_cereal::log_capnp::jetlink_frame_status::Source;
use openpilot_jetlink::status::{self, Badge};
use serde_json::Value;
use std::path::Path;

#[derive(Default)]
pub(crate) struct JetsonHud {
    next: f64,
    pub badge: Option<Badge>,
    pub timing: Option<(String, u32)>,
    frame: Option<(String, u32)>,
}

fn measurement(context: &Context, model: &Value, sha: &str) -> Option<(String, u32, f32)> {
    if model["sha256"].as_str()? != sha {
        return None;
    }
    let sm = context.messages.borrow();
    let topic = sm.state.topic("modelV2").ok()?;
    if !(topic.alive && topic.valid) {
        return None;
    }
    let frame = messages::model(&sm.state).ok()?.get_jetlink().ok()?;
    let generation = frame.get_generation().ok()?.to_str().ok()?;
    if generation.is_empty()
        || model["generation"].as_str()? != generation
        || frame.get_source() != Ok(Source::Jetlink)
    {
        return None;
    }
    let ms = frame.get_execution_ms();
    (ms.is_finite() && ms > 0.0).then(|| (generation.to_owned(), frame.get_frame_id(), ms))
}

fn timing(ms: Option<f32>) -> (String, u32) {
    use crate::paint::color;
    match ms {
        Some(ms) if ms <= 50.0 => (format!("{ms:.1} ms"), super::common::GREEN),
        Some(ms) => {
            let rounded = format!("{ms:.1}");
            let label = if rounded == "50.0" {
                ">50 ms".into()
            } else {
                format!("{rounded} ms")
            };
            (label, color(255, 65, 65, 255))
        }
        None => ("-- ms".into(), color(195, 195, 195, 230)),
    }
}

impl JetsonHud {
    pub fn refresh(&mut self, context: &Context) {
        let now = (context.now_monotonic)();
        if now < self.next {
            return;
        }
        self.next = now + 0.25;
        let saved = status::read_json(Path::new(status::LINK_STATUS));
        let link = if status::fresh(&saved, now) {
            &saved
        } else {
            &Value::Null
        };
        let model = status::read_fresh(Path::new(status::MODEL_STATUS), now);
        self.badge = status::badge(&saved, link, &model, now);
        self.timing = None;
        let previous = self.frame.take();
        let Some(badge) = &mut self.badge else {
            return;
        };
        if link["state"] != "ready"
            || !matches!(badge.text.as_str(), "jetSON" | "jetSON READY")
            || !matches!(badge.style.as_str(), "active" | "ready")
        {
            return;
        }
        let Some(sha) = link["sha256"]
            .as_str()
            .filter(|s| s.len() == 64 && s.bytes().all(|c| c.is_ascii_hexdigit()))
        else {
            return;
        };
        let name = match sha {
            "82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e" => "N16 V8".into(),
            "01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a" => "N16 Nav".into(),
            other => status::model_name(other),
        };
        badge.text = format!("Jetson · {name}");
        badge.style = "active".into();
        let mut elapsed = None;
        if let Some((generation, frame, ms)) = measurement(context, &model, sha) {
            if let Some((old_generation, old_frame)) = previous {
                if old_generation == generation && old_frame != frame {
                    elapsed = Some(ms);
                }
            }
            self.frame = Some((generation, frame));
        }
        self.timing = Some(timing(elapsed));
    }
}
