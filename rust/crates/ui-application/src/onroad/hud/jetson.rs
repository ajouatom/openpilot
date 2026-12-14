use super::common::{GREEN, WHITE};
use crate::{context::Context, onroad::model_renderer::math, paint::color, state::messages};
use openpilot_cereal::log_capnp::jetlink_frame_status::Source;
use openpilot_jetlink::status::{self, Badge};
use openpilot_ui_framework::{
    draw::{Draw, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    text_layout, Error,
};
use serde_json::Value;
use std::path::Path;

#[derive(Default)]
pub(crate) struct JetsonHud {
    pub(crate) clock_edge: (f64, f64),
    next: f64,
    pub badge: Option<Badge>,
    pub timing: Option<(String, u32)>,
    frame: Option<(String, u32)>,
    hardware: String,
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
    match ms {
        Some(ms) if ms <= 50.0 => (format!("{ms:.1} ms"), GREEN),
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
            openpilot_jetlink::jetson_pick::KR_V8_SHA => "N16 v8".into(),
            openpilot_jetlink::jetson_pick::N16_SHA => "N16 Nav".into(),
            other => status::model_name(other),
        };
        badge.text = format!("jetSON {name}");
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
        self.hardware = comma_hardware(context);
    }

    pub fn paint_connected(
        &self,
        draw: &mut dyn Draw,
        rect: Rect,
        big: bool,
        name: &str,
        delay: &str,
        delay_color: u32,
    ) -> Result<f64, Error> {
        let delay = format!("Latency {delay}");
        let font = Font::SemiBold;
        let lines = [
            (name, GREEN, 18.0),
            (delay.as_str(), delay_color, 16.0),
            (self.hardware.as_str(), WHITE, 15.0),
        ];
        let right = f64::from(rect.x) + f64::from(rect.width) - if big { 246.0 } else { 12.0 };
        let room = right - self.clock_edge.0 - 8.0;
        let mut top = f64::from(rect.y) + if big { 24.0 } else { 10.0 };
        let mut scale = if big { 1.35 } else { 1.0 };
        let measure = |scale: f64| {
            lines.map(|(value, _, size)| text_layout::measure(draw, font, value, size * scale, 0.0))
        };
        let panel_width = |sizes: &[Point; 3], scale: f64| {
            sizes
                .iter()
                .map(|size| f64::from(size.x))
                .fold(0.0, f64::max)
                + 10.0 * scale
        };
        let mut sizes = measure(scale);
        let mut width = panel_width(&sizes, scale);
        if self.clock_edge.0 > 0.0 && width > room {
            // Preserve legibility on narrow layouts. Below the clock its width is unrestricted.
            scale = (scale * room / width).clamp(0.85, scale);
            sizes = measure(scale);
            width = panel_width(&sizes, scale);
            if width > room {
                top = top.max(self.clock_edge.1 + 8.0);
            }
        }
        let gap = 2.0 * scale;
        let pad = 5.0 * scale;
        let height = sizes.iter().map(|size| f64::from(size.y)).sum::<f64>();
        let badge = Rect {
            x: math::float(right - width),
            y: math::float(top),
            width: math::float(width),
            height: math::float(height + 2.0 * gap + 2.0 * pad),
        };
        draw.rounded_segments(badge, 0.18, 8, color(0, 0, 0, 170), false)?;
        draw.rounded_outline(
            badge,
            RoundedOutline {
                roundness: 0.18,
                segments: 8,
                thickness: 1.0,
                color: GREEN,
            },
        )?;
        let mut y = f64::from(badge.y) + pad;
        for ((value, color, size), measured) in lines.into_iter().zip(sizes) {
            crate::paint::text(
                draw,
                Point {
                    x: math::float(f64::from(badge.x) + pad),
                    y: math::float(y),
                },
                crate::paint::Text {
                    value,
                    font,
                    size: size * scale,
                    spacing: 0.0,
                    color,
                },
            )?;
            y += f64::from(measured.y) + gap;
        }
        Ok(f64::from(badge.y) + f64::from(badge.height))
    }
}

fn comma_hardware(context: &Context) -> String {
    let detail = || {
        let sm = context.messages.borrow();
        let topic = sm.state.topic("deviceState").ok()?;
        if !(topic.alive && topic.valid) {
            return None;
        }
        let device = messages::device_state(&sm.state).ok()?;
        let temp = device.get_cpu_temp_c().ok().and_then(|values| {
            average(
                values
                    .iter()
                    .map(f64::from)
                    .filter(|value| value.is_finite()),
            )
        });
        let cpu = device.get_cpu_usage_percent().ok().and_then(|values| {
            average(
                values
                    .iter()
                    .filter(|value| (0..=100).contains(value))
                    .map(f64::from),
            )
        });
        Some((temp, cpu))
    };
    let (temp, cpu) = detail().unwrap_or_default();
    let temp = temp.map_or("--".into(), |value| format!("{value:.0}°C"));
    let cpu = cpu.map_or("--".into(), |value| format!("{value:.0}%"));
    format!("COMMA {temp} / CPU {cpu}")
}

fn average(values: impl Iterator<Item = f64>) -> Option<f64> {
    let (sum, count) = values.fold((0.0, 0u32), |(sum, count), value| (sum + value, count + 1));
    (count > 0).then(|| sum / f64::from(count))
}
