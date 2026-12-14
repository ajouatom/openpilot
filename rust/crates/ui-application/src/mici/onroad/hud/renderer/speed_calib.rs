//! GpsSpeedCalib on the C4 HUD, from joongyu01/carrot-wip-dev
//! `mici/onroad/hud_renderer.py`: the true speed under the big number, and a
//! "속도 보정 중" badge until a ratio is learned.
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

/// "95" = the true speed (vEgo x the learned GPS ratio), drawn under the big
/// number; "" while off or not learned.
pub(super) fn true_speed_text(v_ego: f64, ratio: f64, metric: bool) -> String {
    if ratio <= 0.0 || ratio.is_nan() {
        return String::new();
    }
    let v_ego = if v_ego > 0.0 { v_ego } else { 0.0 };
    let unit = if metric { 3.6 } else { 3.6 * (1.0 / 1.609344) };
    format!("{:.0}", v_ego * ratio * unit)
}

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
    //! selfdrive/ui/tests/test_gps_true_speed.py.
    use super::{calibrating_text, true_speed_text};

    #[test]
    fn text_format() {
        // off or not learned
        assert_eq!(true_speed_text(25.0, 0.0, true), "");
        // owner's car: cluster 94.0 km/h for vEgo 25 m/s (90 km/h), true 88.0
        assert_eq!(true_speed_text(25.0, 0.978, true), "88");
        // mph
        assert_eq!(true_speed_text(25.0, 0.978, false), "55");
        assert_eq!(true_speed_text(25.0, 1.02, true), "92");
        // standstill
        assert_eq!(true_speed_text(-1.0, 0.978, true), "0");
        assert_eq!(true_speed_text(25.0, f64::NAN, true), "");
    }

    #[test]
    fn calibrating_text_until_learned() {
        // toggle off
        assert_eq!(calibrating_text(false, 0.0, 120.0), "");
        // learned: "95" under the speed instead
        assert_eq!(calibrating_text(true, 0.978, 500.0), "");
        assert_eq!(calibrating_text(true, 0.0, 120.0), "속도 보정 중 40%");
        assert_eq!(calibrating_text(true, 0.0, 0.0), "속도 보정 중 0%");
        // never 100 % before the ratio is published
        assert_eq!(calibrating_text(true, 0.0, 400.0), "속도 보정 중 99%");
    }
}
