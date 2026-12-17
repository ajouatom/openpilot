use super::common::{GREEN, WHITE};
use crate::{context::Context, onroad::model_renderer::math, paint::color, state::messages};
use openpilot_cereal::log_capnp::jetlink_frame_status::Source;
use openpilot_jetlink::{
    jetson_pick,
    status::{self, Badge},
};
use openpilot_ui_framework::{
    draw::{Draw, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    text_layout, Error,
};
use serde_json::Value;
use std::path::Path;

const RED: u32 = color(255, 65, 65, 255);
const AMBER: u32 = color(255, 186, 65, 255);
const GRAY: u32 = color(195, 195, 195, 230);
const JETSON_TEMP_LIMIT: f64 = 70.0;
const COMMA_TEMP_LIMIT: f64 = 65.0;
const COMMA_CPU_LIMIT: f64 = 80.0;
const MICI_MIN_SCALE: f64 = 0.55;
const BIG_MIN_SCALE: f64 = 0.85;
const V8_LABEL: &str = "jetSON N16 v8";
const MICI_T6W5_LABEL: &str = "JetSON T6w5";
const MICI_LS2_LABEL: &str = "LS2N A0";
const MICI_SPRINGBOK_LABEL: &str = "Springbok";

#[derive(Default)]
pub(crate) struct JetsonHud {
    pub(crate) clock_edge: (f64, f64),
    pub(crate) last_badge: Option<Rect>,
    next: f64,
    pub badge: Option<Badge>,
    pub timing: Option<(String, u32)>,
    frame: Option<(String, u32)>,
    jetson_temp: Option<f64>,
    comma_temp: Option<f64>,
    comma_cpu: Option<f64>,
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

fn slow_timing(ms: f64) -> String {
    let rounded = format!("{ms:.1}");
    if rounded == "50.0" {
        ">50 ms".into()
    } else {
        format!("{rounded} ms")
    }
}

fn timing(live_ms: Option<f32>, warning: Option<String>) -> (String, u32) {
    if let Some(message) = warning {
        return (message, AMBER);
    }
    match live_ms {
        Some(ms) if ms <= 50.0 => (format!("Latency {ms:.1} ms"), GREEN),
        Some(ms) => (format!("Latency {}", slow_timing(f64::from(ms))), RED),
        None => ("Latency -- ms".into(), GRAY),
    }
}

fn link_warning(link: &Value, model: &Value, sha: &str, now: f64) -> Option<String> {
    let generation = link["generation"].as_str()?;
    if !status::fresh(model, now)
        || model["sha256"].as_str()? != sha
        || generation.is_empty()
        || model["generation"].as_str()? != generation
    {
        return None;
    }
    let warning = &model["link_warning"];
    let age = now - warning["observed_at"].as_f64()?;
    if !(-0.1..openpilot_jetlink::runtime::LINK_WARNING_SECS).contains(&age) {
        return None;
    }
    let label = match warning["kind"].as_str()? {
        "delay" => "Link delay",
        "unstable" => "Link unstable",
        _ => return None,
    };
    // The live frame may already be healthy. Losses and older reports have no sample.
    Some(match warning["execution_ms"].as_f64() {
        Some(ms) if ms.is_finite() && ms > 50.0 => format!("{label} · {}", slow_timing(ms)),
        _ => label.to_owned(),
    })
}

fn jetson_temperature(link: &Value, now: f64) -> Option<f64> {
    let health = &link["telemetry"]["carrot_health"];
    let age = match health.get("age_s") {
        Some(age) => age.as_f64().filter(|age| age.is_finite() && *age <= 5.0)?,
        None => 0.0,
    };
    // The link can republish a cached health sample between telemetry replies.
    if let Some(updated) = link.get("telemetry_updated") {
        let updated = updated.as_f64().filter(|updated| updated.is_finite())?;
        if age + (now - updated).max(0.0) > 5.0 {
            return None;
        }
    }
    health["temp_c"].as_f64().filter(|temp| temp.is_finite())
}

fn metric(value: Option<f64>, limit: f64, prefix: &str, suffix: &str) -> (String, u32) {
    match value.filter(|value| value.is_finite()).map(f64::round) {
        Some(value) => {
            let color = if value > limit { RED } else { GREEN };
            (format!("{prefix}{value:.0}{suffix}"), color)
        }
        None => (format!("{prefix}--{suffix}"), GRAY),
    }
}

fn connected_label(sha: &str, big: bool) -> String {
    match sha {
        jetson_pick::LS2_SHA => MICI_LS2_LABEL.into(),
        jetson_pick::SPRINGBOK_SHA => MICI_SPRINGBOK_LABEL.into(),
        jetson_pick::T6W5_SHA if !big => MICI_T6W5_LABEL.into(),
        jetson_pick::KR_V8_SHA => V8_LABEL.into(),
        jetson_pick::N16_SHA => "jetSON N16 Nav".into(),
        other => format!("jetSON {}", status::model_name(other)),
    }
}

fn model_span_width(name: &str, width: f64, measure: impl FnOnce(&str) -> f64) -> f64 {
    if name == MICI_T6W5_LABEL {
        width.max(measure(V8_LABEL))
    } else {
        width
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
        self.last_badge = None;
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
        badge.text = connected_label(sha, context.big);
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
        self.timing = Some(timing(elapsed, link_warning(link, &model, sha, now)));
        self.jetson_temp = jetson_temperature(link, now);
        (self.comma_temp, self.comma_cpu) = comma_hardware(context);
    }

    pub fn paint_connected(
        &self,
        draw: &mut dyn Draw,
        rect: Rect,
        big: bool,
        name: &str,
        delay: &str,
        delay_color: u32,
    ) -> Result<Rect, Error> {
        let outline = if delay_color == AMBER { AMBER } else { GREEN };
        let font = Font::SemiBold;
        let (jetson_temp, jetson_color) = metric(self.jetson_temp, JETSON_TEMP_LIMIT, "", "°C");
        let (comma_temp, comma_color) = metric(self.comma_temp, COMMA_TEMP_LIMIT, "COMMA ", "°C");
        let (cpu, cpu_color) = metric(self.comma_cpu, COMMA_CPU_LIMIT, "CPU ", "%");
        let model_line = [
            (name, GREEN),
            (" · ", WHITE),
            (jetson_temp.as_str(), jetson_color),
        ];
        let latency_line = [(delay, delay_color)];
        let hardware_line = [
            (comma_temp.as_str(), comma_color),
            (" / ", WHITE),
            (cpu.as_str(), cpu_color),
        ];
        let lines = [
            (model_line.as_slice(), 18.0),
            (latency_line.as_slice(), 16.0),
            (hardware_line.as_slice(), 15.0),
        ];
        let right = f64::from(rect.x) + f64::from(rect.width) - if big { 246.0 } else { 12.0 };
        let room = right - self.clock_edge.0 - 8.0;
        let mut top = f64::from(rect.y) + if big { 24.0 } else { 8.0 };
        let mut scale = if big { 1.35 } else { 1.0 };
        let measure = |scale: f64| {
            let mut sizes = lines.map(|(spans, size)| {
                let mut widths = [0.0; 3];
                let mut height = 0.0_f64;
                for ((value, _), width) in spans.iter().zip(&mut widths) {
                    let measured = text_layout::measure(draw, font, value, size * scale, 0.0);
                    *width = f64::from(measured.x);
                    height = height.max(f64::from(measured.y));
                }
                (widths, height)
            });
            let (model_widths, _) = &mut sizes[0];
            model_widths[0] = model_span_width(name, model_widths[0], |label| {
                f64::from(text_layout::measure(draw, font, label, lines[0].1 * scale, 0.0).x)
            });
            sizes
        };
        let panel_width = |sizes: &[([f64; 3], f64); 3], scale: f64| {
            sizes
                .iter()
                .map(|(widths, _)| widths.iter().sum())
                .fold(0.0, f64::max)
                + 10.0 * scale
        };
        let mut sizes = measure(scale);
        let mut width = panel_width(&sizes, scale);
        if self.clock_edge.0 > 0.0 && width > room {
            let (next_scale, drop_below) = fit_scale(scale, width, room, big);
            if next_scale < scale {
                scale = next_scale;
                sizes = measure(scale);
                width = panel_width(&sizes, scale);
                if !big && room > 60.0 && width > room && scale > MICI_MIN_SCALE {
                    scale = (scale * room / width).clamp(MICI_MIN_SCALE, scale);
                    sizes = measure(scale);
                    width = panel_width(&sizes, scale);
                }
            }
            if drop_below && width > room {
                top = top.max(self.clock_edge.1 + 8.0);
            }
        }
        let gap = 2.0 * scale;
        let pad = 5.0 * scale;
        let height = sizes.iter().map(|(_, height)| height).sum::<f64>();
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
                color: outline,
            },
        )?;
        let mut y = f64::from(badge.y) + pad;
        for ((spans, size), (widths, height)) in lines.into_iter().zip(sizes) {
            let mut x = f64::from(badge.x) + pad;
            for (&(value, color), width) in spans.iter().zip(widths) {
                crate::paint::text(
                    draw,
                    Point {
                        x: math::float(x),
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
                x += width;
            }
            y += height + gap;
        }
        Ok(badge)
    }
}

fn comma_hardware(context: &Context) -> (Option<f64>, Option<f64>) {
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
    detail().unwrap_or_default()
}

fn fit_scale(scale: f64, width: f64, room: f64, big: bool) -> (f64, bool) {
    if !big && room > 60.0 {
        ((scale * room / width).clamp(MICI_MIN_SCALE, scale), false)
    } else {
        ((scale * room / width).clamp(BIG_MIN_SCALE, scale), true)
    }
}

fn average(values: impl Iterator<Item = f64>) -> Option<f64> {
    let (sum, count) = values.fold((0.0, 0u32), |(sum, count), value| (sum + value, count + 1));
    (count > 0).then(|| sum / f64::from(count))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn jetlink_warning_displays_its_own_latency_then_restores_live_timing() {
        let sha = jetson_pick::T6W5_SHA;
        let link = json!({"generation":"live-session"});
        let mut model = json!({"sha256":sha, "updated":20., "generation":"live-session",
            "frame_id":28178, "link_warning":{"kind":"delay", "observed_at":20.,
            "frame_id":28177, "execution_ms":59.407}});
        let display = |model: &Value, now, live| timing(live, link_warning(&link, model, sha, now));
        let event = ("Link delay · 59.4 ms".to_owned(), AMBER);
        assert_eq!(display(&model, 20.1, Some(37.85)), event);
        assert_eq!(display(&model, 21.99, None), event);
        assert_eq!(
            display(&model, 22.0, Some(37.9)),
            ("Latency 37.9 ms".into(), GREEN)
        );
        assert_eq!(display(&model, 22.0, None), ("Latency -- ms".into(), GRAY));

        model["link_warning"]["kind"] = json!("unstable");
        model["link_warning"]["execution_ms"] = json!(50.001);
        assert_eq!(
            display(&model, 20.1, Some(38.0)),
            ("Link unstable · >50 ms".into(), AMBER)
        );
        for value in [Value::Null, json!(0), json!(37.85), json!("NaN")] {
            model["link_warning"]["execution_ms"] = value;
            assert_eq!(
                display(&model, 20.1, Some(38.0)),
                ("Link unstable".into(), AMBER)
            );
        }
    }

    #[test]
    fn jetlink_warning_requires_a_recent_observation_for_the_ready_model() {
        let sha = jetson_pick::T6W5_SHA;
        let link = json!({"generation":"live-session"});
        let mut model = json!({"sha256":sha, "updated":20., "generation":"live-session",
            "link_warning":{"kind":"delay", "observed_at":19.5, "frame_id":12860}});
        assert_eq!(
            timing(Some(37.85), link_warning(&link, &model, sha, 20.0)),
            ("Link delay".into(), AMBER)
        );
        model["link_warning"]["kind"] = json!("unstable");
        assert_eq!(
            link_warning(&link, &model, sha, 20.0),
            Some("Link unstable".into())
        );
        model["link_warning"]["execution_ms"] = json!(59.407);
        assert_eq!(
            link_warning(&link, &model, jetson_pick::N16_SHA, 20.0),
            None
        );
        assert_eq!(link_warning(&link, &model, sha, 21.5), None);
        model["updated"] = json!(10.0);
        assert_eq!(link_warning(&link, &model, sha, 20.0), None);
        model["updated"] = json!(20.0);
        model["link_warning"]["observed_at"] = json!(21.0);
        assert_eq!(link_warning(&link, &model, sha, 20.0), None);
        model["link_warning"]["observed_at"] = json!(19.5);
        model["generation"] = json!("old-session");
        assert_eq!(link_warning(&link, &model, sha, 20.0), None);
    }

    #[test]
    fn orin_models_keep_their_short_names_in_both_mici_layouts() {
        assert_eq!(connected_label(jetson_pick::T6W5_SHA, false), "JetSON T6w5");
        assert_eq!(
            connected_label(jetson_pick::T6W5_SHA, true),
            "jetSON N16 KR T6w5"
        );
        for big in [false, true] {
            assert_eq!(connected_label(jetson_pick::LS2_SHA, big), "LS2N A0");
            assert_eq!(
                connected_label(jetson_pick::SPRINGBOK_SHA, big),
                "Springbok"
            );
            assert_eq!(
                connected_label(jetson_pick::KR_V8_SHA, big),
                "jetSON N16 v8"
            );
            assert_eq!(connected_label(jetson_pick::N16_SHA, big), "jetSON N16 Nav");
        }
    }

    #[test]
    fn only_the_short_t6w5_label_reserves_at_least_the_v8_width() {
        let measure = |label: &str| {
            assert_eq!(label, "jetSON N16 v8");
            104.0
        };
        assert_eq!(model_span_width(MICI_T6W5_LABEL, 90.0, measure), 104.0);
        assert_eq!(model_span_width(MICI_T6W5_LABEL, 110.0, measure), 110.0);
        for label in [
            MICI_SPRINGBOK_LABEL,
            MICI_LS2_LABEL,
            V8_LABEL,
            "jetSON N16 Nav",
            "jetSON N16 KR T6w5",
        ] {
            assert_eq!(model_span_width(label, 90.0, |_| unreachable!()), 90.0);
        }
    }

    #[test]
    fn comma_temperature_colors_match_the_displayed_value() {
        for (value, label, color) in [
            (Some(65.0), "COMMA 65°C", GREEN),
            (Some(65.4), "COMMA 65°C", GREEN),
            (Some(65.5), "COMMA 66°C", RED),
            (Some(65.6), "COMMA 66°C", RED),
            (Some(66.0), "COMMA 66°C", RED),
            (None, "COMMA --°C", GRAY),
        ] {
            assert_eq!(
                metric(value, COMMA_TEMP_LIMIT, "COMMA ", "°C"),
                (label.into(), color)
            );
        }
    }

    #[test]
    fn comma_cpu_colors_match_the_displayed_value() {
        for (value, label, color) in [
            (Some(80.0), "CPU 80%", GREEN),
            (Some(80.4), "CPU 80%", GREEN),
            (Some(80.5), "CPU 81%", RED),
            (Some(80.6), "CPU 81%", RED),
            (Some(81.0), "CPU 81%", RED),
            (None, "CPU --%", GRAY),
        ] {
            assert_eq!(
                metric(value, COMMA_CPU_LIMIT, "CPU ", "%"),
                (label.into(), color)
            );
        }
    }

    #[test]
    fn jetson_temperature_colors_match_the_displayed_value() {
        for (value, label, color) in [
            (Some(70.0), "70°C", GREEN),
            (Some(70.4), "70°C", GREEN),
            (Some(70.5), "71°C", RED),
            (Some(70.6), "71°C", RED),
            (Some(71.0), "71°C", RED),
            (None, "--°C", GRAY),
            (Some(f64::NAN), "--°C", GRAY),
            (Some(f64::INFINITY), "--°C", GRAY),
        ] {
            assert_eq!(
                metric(value, JETSON_TEMP_LIMIT, "", "°C"),
                (label.into(), color)
            );
        }
    }

    #[test]
    fn jetson_temperature_reads_fresh_health_telemetry() {
        for (health, updated, expected) in [
            (json!({"temp_c": 64.25}), None, Some(64.25)),
            (
                json!({"temp_c": 70.6, "age_s": 5.0}),
                Some(10.0),
                Some(70.6),
            ),
            (json!({"temp_c": 72.0, "age_s": 5.1}), None, None),
            (json!({"temp_c": 72.0, "age_s": 4.0}), Some(8.0), None),
            (json!({"temp_c": 72.0, "age_s": f64::NAN}), None, None),
            (json!({"age_s": 0.0}), None, None),
            (json!({"temp_c": "Infinity"}), None, None),
            (json!({"temp_c": f64::INFINITY}), None, None),
        ] {
            let mut link = json!({"telemetry": {"carrot_health": health}});
            if let Some(updated) = updated {
                link["telemetry_updated"] = json!(updated);
            }
            let temp = jetson_temperature(&link, 10.0);
            assert_eq!(temp, expected, "{link}");
            if expected.is_none() {
                assert_eq!(
                    metric(temp, JETSON_TEMP_LIMIT, "", "°C"),
                    ("--°C".into(), GRAY)
                );
            }
        }
        assert_eq!(jetson_temperature(&json!({}), 10.0), None);
    }

    #[test]
    fn mici_badge_scales_flexibly_to_stay_top_right() {
        let (scale, drop_below) = fit_scale(1.0, 260.0, 210.0, false);
        assert!((scale - (210.0 / 260.0)).abs() < 1e-6);
        assert!(!drop_below);

        let (min_scale, drop_below) = fit_scale(1.0, 300.0, 120.0, false);
        assert_eq!(min_scale, MICI_MIN_SCALE);
        assert!(!drop_below);

        let (big_scale, big_drop) = fit_scale(1.35, 340.0, 220.0, true);
        assert!((big_scale - (1.35 * 220.0 / 340.0)).abs() < 1e-6);
        assert!(big_drop);
    }
}
