//! C4 driving canvas. Coordinates are relative to the scrolling road widget.
use openpilot_ui_framework::geometry::Rect;

pub(crate) const SPEED: f32 = 119.;
pub(crate) const HEADER: f32 = 32.;
pub(crate) const OBD: f32 = 60.;
pub(crate) const LANE_GUIDANCE: f32 = 229.;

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
    fn inset_keeps_horizontal_field_and_scroll_offset() {
        for x in [-536., 0., 73., 536.] {
            let content = Rect {
                x,
                y: 8.,
                width: 536. - OBD,
                height: 240.,
            };
            let r = viewport(content);
            assert_eq!((r.x, r.y, r.width, r.height), (x + 119., 40., 357., 208.));
            assert_eq!(r.x + r.width, x + 476.);
            assert_eq!(r.y + r.height, 248.);
            assert_eq!(zoom_factor(r), 0.75);
            assert_eq!(
                f64::from(r.width) / zoom_factor(r),
                f64::from(content.width)
            );
        }
    }
}
