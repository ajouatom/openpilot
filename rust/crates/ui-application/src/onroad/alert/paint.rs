use super::{Alert, Alerts};
use crate::paint::color;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
    widget::{Frame, Widget},
    Error,
};
impl Alerts {
    pub(super) fn draw_alert(
        &mut self,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
        alert: &Alert,
    ) -> Result<(), Error> {
        let rect = self.state.rect;
        let alert_rect = if alert.size == 3 {
            rect
        } else {
            let height = match alert.size {
                1 => 271.0,
                2 => 420.0,
                _ => f64::from(rect.height),
            };
            Rect {
                x: float(f64::from(rect.x) + 40.0),
                y: float(f64::from(rect.y) + f64::from(rect.height) - height + 40.0),
                width: float(f64::from(rect.width) - 80.0),
                height: float(height - 80.0),
            }
        };
        let tint = match alert.status {
            1 => color(0xda, 0x6f, 0x25, 20),
            2 => color(0xc9, 0x22, 0x31, 20),
            _ => color(0x15, 0x15, 0x15, 20),
        };
        if alert.size == 3 {
            draw.rounded(alert_rect, 0.0, tint)?;
        } else {
            draw.rounded_segments(
                alert_rect,
                float(30.0 / (f64::from(alert_rect.width.min(alert_rect.height)) / 2.0)),
                10,
                tint,
                false,
            )?;
        }
        let rect = Rect {
            x: float(f64::from(alert_rect.x) + 60.0),
            y: float(f64::from(alert_rect.y) + 60.0),
            width: float(f64::from(alert_rect.width) - 120.0),
            height: float(f64::from(alert_rect.height) - 120.0),
        };
        match alert.size {
            1 => centered(draw, &alert.text1, rect, Font::Bold, 74.0, true)?,
            2 => {
                centered(draw, &alert.text1, rect, Font::Bold, 88.0, false)?;
                centered(
                    draw,
                    &alert.text2,
                    Rect {
                        y: float(f64::from(rect.y) + 133.0),
                        ..rect
                    },
                    Font::Normal,
                    66.0,
                    false,
                )?;
            }
            _ => {
                let long = long_title(draw, &alert.text1, rect.width);
                self.title.size = if long { 132.0 } else { 177.0 };
                self.title.text = alert.text1.clone().into();
                self.title.set_rect(Rect {
                    x: rect.x,
                    y: float(
                        f64::from(rect.y)
                            + if long || alert.text1.contains('\n') {
                                200.0
                            } else {
                                270.0
                            },
                    ),
                    width: rect.width,
                    height: 600.0,
                });
                self.title.render(frame, draw)?;
                self.subtitle.text = alert.text2.clone().into();
                self.subtitle.set_rect(Rect {
                    x: rect.x,
                    y: float(
                        f64::from(rect.y) + f64::from(rect.height)
                            - if long { 361.0 } else { 420.0 },
                    ),
                    width: rect.width,
                    height: 300.0,
                });
                self.subtitle.render(frame, draw)?;
            }
        }
        Ok(())
    }
}
/// Korean letters are twice as wide: 12 of them already ran into the second text.
fn long_title(draw: &dyn Draw, text: &str, room: f32) -> bool {
    text.chars().count() > 15 || wide(draw, Font::Bold, text, 177.0) > room
}
fn wide(draw: &dyn Draw, font: Font, text: &str, size: f64) -> f32 {
    text_layout::measure(draw, font, text, size, 0.0).x
}
/// A line that is wider than its room gets smaller, and below 36 px it ends in dots.
fn fitted(draw: &dyn Draw, font: Font, text: &str, size: f64, room: f32) -> (f64, String) {
    let measured = wide(draw, font, text, size);
    let size = if measured > room {
        (size * f64::from(room / measured) * 0.99).max(36.0)
    } else {
        size
    };
    let text = text_layout::elide(draw, font, text, size, 0.0, room.into(), false);
    (size, text)
}
fn centered(
    draw: &mut dyn Draw,
    text: &str,
    rect: Rect,
    font: Font,
    size: f64,
    vertical: bool,
) -> Result<(), Error> {
    let (size, text) = fitted(draw, font, text, size, rect.width);
    let text = text.as_str();
    let measured = text_layout::measure(draw, font, text, size, 0.0);
    text_layout::draw_text(
        draw,
        font,
        text,
        Point {
            x: float(f64::from(rect.x) + (f64::from(rect.width) - f64::from(measured.x)) / 2.0),
            y: float(
                f64::from(rect.y)
                    + if vertical {
                        (f64::from(rect.height) - f64::from(measured.y)) / 2.0
                    } else {
                        0.0
                    },
            ),
        },
        size,
        0.0,
        u32::MAX,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_ui_framework::{draw::TextDraw, text::Measure, ttf_parser::Face};

    /// The advances of the font that Korean is drawn with, on a 2160 px screen.
    struct Pen<'a>(Face<'a>);
    impl Measure for Pen<'_> {
        fn measure(&self, _: Font, text: &str, size: f32, _: f32) -> Point {
            let advance = |c| {
                let glyph = self.0.glyph_index(c).expect("glyph in the font");
                f32::from(self.0.glyph_hor_advance(glyph).unwrap())
            };
            let units = text.chars().map(advance).sum::<f32>();
            Point {
                x: units * size / f32::from(self.0.units_per_em()),
                y: size,
            }
        }
    }
    impl Draw for Pen<'_> {
        fn font_scale(&self) -> f64 {
            1.242
        }
        fn text(&mut self, _: TextDraw<'_>) -> Result<(), Error> {
            Ok(())
        }
        fn rounded(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn border(&mut self, _: Rect, _: f32, _: u32) -> Result<(), Error> {
            Ok(())
        }
        fn texture(&mut self, _: bool, _: Rect, _: Point, _: f32) -> Result<(), Error> {
            Ok(())
        }
        fn scissor(&mut self, _: Option<Rect>) -> Result<(), Error> {
            Ok(())
        }
    }

    #[test]
    fn a_wide_text_stays_inside_and_a_text_that_fits_is_unchanged() {
        let font = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../openpilot/selfdrive/assets/fonts/KaiGenGothicKR-Bold.ttf"
        );
        let font = std::fs::read(font).unwrap();
        let pen = Pen(Face::parse(&font, 0).unwrap());
        // Full screen without and with the menu beside it.
        let (full, menu) = (1980., 1680.);
        assert!(long_title(&pen, "오픈파일럿이 해제됩니다", full));
        assert!(!long_title(&pen, "즉시 수동 조작하세요", full));
        assert!(long_title(&pen, "즉시 수동 조작하세요", menu));
        assert!(!long_title(&pen, "BRAKE!", menu));

        let short = "openpilot 사용 불가";
        let same = fitted(&pen, Font::Bold, short, 88., menu);
        assert_eq!(same, (88., short.into()));
        let mut services = "liveCalibration, longitudinalPlan, driverMonitoringState, radarState";
        let (size, text) = fitted(&pen, Font::Normal, services, 66., menu);
        assert!((36.0..66.).contains(&size) && text == services, "{size}");
        assert!(wide(&pen, Font::Normal, &text, size) <= menu);
        let endless = services.repeat(4);
        services = &endless;
        let (size, text) = fitted(&pen, Font::Normal, services, 66., menu);
        assert!(size == 36. && text.ends_with("..."));
        assert!(wide(&pen, Font::Normal, &text, size) <= menu);
    }
}
