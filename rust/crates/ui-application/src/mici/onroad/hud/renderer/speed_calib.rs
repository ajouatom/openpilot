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
    /// right column, under that badge (`model`: where it was drawn, none when
    /// it was not). Returns the column the NOO badge sits beside: `model` and
    /// this badge.
    pub(super) fn speed_calib_badge(
        &self,
        draw: &mut dyn Draw,
        model: Option<Rect>,
    ) -> Result<Option<Rect>, Error> {
        let text = {
            let ui = self.context.ui.borrow();
            let slow = &ui.slow;
            if !ui.started {
                return Ok(model);
            }
            calibrating_text(
                slow.gps_speed_calib,
                slow.gps_speed_ratio,
                slow.gps_speed_samples,
            )
        };
        if text.is_empty() {
            return Ok(model);
        }
        let rect = self.state.rect;
        let (font_size, pad_x, pad_y) = (22.0, 10.0, 5.0);
        let size = text_layout::measure(draw, Font::Display, &text, font_size, 0.0);
        let width = f64::from(size.x) + pad_x * 2.0;
        let top = model.map_or(f64::from(rect.y) + 12.0, |model| {
            f64::from(model.y) + f64::from(model.height) + 6.0
        });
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
        Ok(Some(model.map_or(badge, |model| around(model, badge))))
    }
}

/// The rect around both badges.
fn around(a: Rect, b: Rect) -> Rect {
    let (x, y) = (a.x.min(b.x), a.y.min(b.y));
    Rect {
        x,
        y,
        width: (a.x + a.width).max(b.x + b.width) - x,
        height: (a.y + a.height).max(b.y + b.height) - y,
    }
}

#[cfg(test)]
mod tests {
    //! selfdrive/ui/tests/test_gps_true_speed.py.
    use super::{around, calibrating_text, true_speed_text};
    use openpilot_ui_framework::geometry::Rect;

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

    #[test]
    fn the_noo_column_spans_the_model_and_calibrating_badges() {
        // C4: eGPU at the top, the calibrating badge 6 px under it.
        let egpu = Rect {
            x: 444.0,
            y: 12.0,
            width: 68.0,
            height: 36.0,
        };
        let calib = Rect {
            x: 340.0,
            y: 54.0,
            width: 172.0,
            height: 29.0,
        };
        let column = around(egpu, calib);
        assert_eq!(
            [column.x, column.y, column.width, column.height],
            [340.0, 12.0, 172.0, 71.0]
        );
    }
}
