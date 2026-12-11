//! Automatic-indicator reason line, carrot 5fd3d09fa
//! (`indicator_display.draw(530, 78, 460, korean_font, 24)` after the HUD).
//!
//! carrot draws in window pixels on the 1920x480 cluster; this draws in the
//! same design coordinates scaled to the output, like the alert overlay.
use super::{
    graphics::{color, point},
    ClusterUiRenderer, Point, Rect, Result,
};
use openpilot_startup_ui::renderer::RawTextDraw;

const X: f64 = 530.0;
const Y: f64 = 78.0;
const WIDTH: f64 = 460.0;
const SIZE: f64 = 24.0;

impl ClusterUiRenderer {
    /// # Errors
    /// Returns font, coordinate, or native drawing errors.
    pub(super) fn draw_indicator_status(&mut self, now: f64) -> Result<()> {
        let Some(value) = self.indicator.read(now) else {
            return Ok(());
        };
        self.gfx.push_matrix()?;
        let result = self
            .gfx
            .scale(self.width / 1920.0, self.height / 480.0, 1.0)
            .and_then(|()| {
                self.gfx
                    .rectangle(Rect::new(X, Y, WIDTH, (SIZE * 2.7).trunc()), [0, 0, 0, 180])?;
                let first = value.color();
                for (i, text) in value.lines().iter().enumerate() {
                    // Keeps the same bounded two-line badge on every display.
                    let measured = self.measure_text(text, SIZE, Some(0.0))?.0;
                    let fitted = SIZE.min(SIZE * (WIDTH - 16.0) / measured.max(1.0));
                    let tint = if i == 0 {
                        [first[0], first[1], first[2], 255]
                    } else {
                        [255; 4]
                    };
                    let row = if i == 0 { 0.0 } else { 1.0 };
                    let font = self.font_for_text(text);
                    self.gfx.backend()?.raw_text(RawTextDraw {
                        font,
                        text,
                        position: point(Point {
                            x: X + 8.0,
                            y: Y + 4.0 + row * SIZE * 1.25,
                        })?,
                        size: super::graphics::scalar(fitted)?,
                        spacing: 0.0,
                        color: color(tint),
                    })?;
                }
                Ok(())
            });
        let pop = self.gfx.pop_matrix();
        result.and(pop)
    }
}
