//! C4 calibration progress badge. Calibration still feeds speed control.
use super::*;
use crate::{onroad::model_renderer::math, paint::color};
use openpilot_ui_framework::{
    draw::RoundedOutline,
    geometry::{Point, Rect},
    text::Font,
    text_layout,
};

/// carrot-man speed_calib.rs MIN_SAMPLES.
const MIN_SAMPLES: f64 = 300.0;

/// GpsSpeedCalib on but nothing learned yet: "속도 보정 중 40%". Progress =
/// stored samples / MIN_SAMPLES (saved every 60 s), at most 99 % until the
/// ratio is published.
pub(super) fn calibrating_text(enabled: bool, ratio: f64, samples: f64) -> String {
    if !enabled || ratio > 0.0 {
        return String::new();
    }
    let percent = (samples.max(0.0) * 100.0 / MIN_SAMPLES).trunc().min(99.0);
    format!("속도 보정 중 {percent:.0}%")
}

impl Hud {
    /// The calibrating badge: the look and size of the eGPU / Jetson badge,
    /// right column, under that badge (`bottom`: where it ended, the HUD's
    /// top when there was none).
    pub(super) fn speed_calib_badge(
        &self,
        draw: &mut dyn Draw,
        bottom: f64,
    ) -> Result<Option<Rect>, Error> {
        let text = {
            let ui = self.context.ui.borrow();
            let slow = &ui.slow;
            if !ui.started {
                return Ok(None);
            }
            calibrating_text(
                slow.gps_speed_calib,
                slow.gps_speed_ratio,
                slow.gps_speed_samples,
            )
        };
        if text.is_empty() {
            return Ok(None);
        }
        let rect = self.state.rect;
        let (font_size, pad_x, pad_y) = (22.0, 10.0, 5.0);
        let size = text_layout::measure(draw, Font::Display, &text, font_size, 0.0);
        let width = f64::from(size.x) + pad_x * 2.0;
        let top = if bottom > f64::from(rect.y) {
            bottom + 6.0
        } else {
            f64::from(rect.y) + 12.0
        };
        let badge = Rect {
            x: math::float(f64::from(rect.x) + f64::from(rect.width) - 24.0 - width),
            y: math::float(top),
            width: math::float(width),
            height: math::float(f64::from(size.y) + pad_y * 2.0),
        };
        // The eGPU badge's "loading" yellow.
        let yellow = color(255, 255, 0, 230);
        draw.rounded_segments(badge, 0.35, 8, color(0, 0, 0, 150), false)?;
        draw.rounded_outline(
            badge,
            RoundedOutline {
                roundness: 0.35,
                segments: 8,
                thickness: 2.0,
                color: yellow,
            },
        )?;
        paint::text(
            draw,
            Point {
                x: math::float(f64::from(badge.x) + pad_x),
                y: math::float(f64::from(badge.y) + pad_y),
            },
            paint::Text {
                value: &text,
                font: Font::Display,
                size: font_size,
                spacing: 0.0,
                color: yellow,
            },
        )?;
        Ok(Some(badge))
    }
}

#[cfg(test)]
mod tests {
    use super::calibrating_text;

    #[test]
    fn calibrating_text_until_learned() {
        // toggle off
        assert_eq!(calibrating_text(false, 0.0, 120.0), "");
        // The badge disappears once the calibration is available.
        assert_eq!(calibrating_text(true, 0.978, 500.0), "");
        assert_eq!(calibrating_text(true, 0.0, 120.0), "속도 보정 중 40%");
        assert_eq!(calibrating_text(true, 0.0, 0.0), "속도 보정 중 0%");
        // never 100 % before the ratio is published
        assert_eq!(calibrating_text(true, 0.0, 400.0), "속도 보정 중 99%");
    }
}
