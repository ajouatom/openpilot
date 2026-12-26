//! C4 driving canvas. Coordinates are relative to the scrolling road widget.
use openpilot_ui_framework::{
    draw::{Draw, TextDraw},
    geometry::{Point, Rect},
    text::Font,
    Error,
};

pub(crate) const SPEED: f32 = 114.;
pub(crate) const HEADER: f32 = 46.;
pub(crate) const SPEED_HEADER: f32 = 42.;
pub(crate) const OBD: f32 = 60.;
pub(crate) const LANE_GUIDANCE: f32 = 218.;
/// Engine screen: left of the gear and above the word of the range the camera
/// picture is free for the numbers on the road.
pub(crate) const ENGINE_FREE: [f32; 2] = [278., 207.];

// Lay out text using the measured display font. Preserve height when the
// string grows to three digits, particularly on the speed and OBD rails.
fn horizontal_fit(x: f32, width: f32, advance: f32, right: bool) -> (f32, f32) {
    let scale = width / advance.max(width);
    let spare = (width - advance * scale).max(0.);
    (x + if right { spare } else { 0.5 * spare }, scale)
}

pub(crate) fn fit_text(
    draw: &mut dyn Draw,
    text: &str,
    [x, cy, width]: [f32; 3],
    size: f32,
    spacing: f32,
    ink: u32,
    right: bool,
) -> Result<(), Error> {
    if text.is_empty() || width <= 0. {
        return Ok(());
    }
    let font = Font::Display;
    let m = draw.measure(font, text, size, spacing);
    let (left, scale) = horizontal_fit(x, width, m.x, right);
    let mut label = TextDraw {
        text,
        font,
        size,
        spacing,
        color: ink,
        position: Point {
            x: left,
            y: cy - m.y * 0.5,
        },
    };
    if scale < 1. {
        if let Some(renderer) = draw.native_renderer() {
            renderer.push_matrix();
            renderer.translate([left, 0., 0.]);
            renderer.scale([scale, 1., 1.]);
            label.position.x = 0.;
            let result = renderer.text(label);
            renderer.pop_matrix();
            return result;
        }
        // Non-native drawing backends do not expose a matrix stack.
        label.size *= scale;
        label.spacing *= scale;
        label.position.y = cy - m.y * scale * 0.5;
    }
    draw.text(label)
}

// Only the video and world-space overlays use this inset. HUD and alerts still
// own the full road area, and the OBD strip is outside both scissor rectangles.
pub(crate) fn viewport(content: Rect) -> Rect {
    Rect {
        x: content.x + SPEED,
        y: content.y + HEADER,
        width: (content.width - SPEED).max(1.),
        height: (content.height - HEADER).max(1.),
    }
}

pub(crate) fn zoom_factor(view: Rect) -> f64 {
    f64::from(view.width) / f64::from(view.width + SPEED)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn short_text_stays_aligned_and_long_values_use_the_whole_slot() {
        assert_eq!(horizontal_fit(40., 70., 30., false), (60., 1.));
        assert_eq!(horizontal_fit(40., 70., 30., true), (80., 1.));
        for right in [false, true] {
            let (left, k) = horizontal_fit(-100., 70., 85., right);
            assert_eq!(left, -100.);
            assert!((85. * k - 70.).abs() < 1e-4);
        }
    }

    #[test]
    fn inset_keeps_horizontal_field_and_scroll_offset() {
        for x in [-536., 0., 73., 536.] {
            let content = Rect {
                x,
                y: 8.,
                width: 536. - OBD,
                height: 240.,
            };
            let r = viewport(content);
            assert_eq!((r.x, r.y, r.width, r.height), (x + 114., 54., 362., 194.));
            assert_eq!(r.x + r.width, x + 476.);
            assert_eq!(r.y + r.height, 248.);
            assert_eq!(zoom_factor(r), 362. / 476.);
            assert_eq!(
                f64::from(r.width) / zoom_factor(r),
                f64::from(content.width)
            );
        }
    }
}
