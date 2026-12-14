//! The small yellow "CAN" badge while the Jetson's USB CAN adapter is
//! connected to this comma, from joongyu01/carrot-wip-dev
//! `openpilot/common/can_link.py` and `_draw_can_badge` of both onroad HUDs.
//! Display only.
use crate::{context::Context, onroad::model_renderer::math, paint::color};
use openpilot_ui_framework::{
    draw::{Draw, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    text_layout, Error,
};
use serde_json::Value;

/// `{"stamp": monotonic s, "available": bool}`, written every 0.5 s by the
/// comma-side Jetson CAN sender (tools/jetlink/blink_protocol.py `Sender`).
pub const PATH: &str = "/dev/shm/carrot-can-link.json";
/// Longer than the UI's 5 s refresh, so a live link never blinks off between
/// refreshes.
const STALE_S: f64 = 7.0;

/// The last report says available and is fresh. A stamp from the future
/// (another clock), a missing or a garbled report is off.
pub fn connected(value: &Value, now: f64) -> bool {
    let Some(stamp) = value["stamp"].as_f64() else {
        return false;
    };
    value["available"] == true && (0.0..STALE_S).contains(&(now - stamp))
}

/// Font size, padding x / y, outline thickness, colour: C3 (big) or C4.
fn look(big: bool) -> (f64, f64, f64, f32, u32) {
    if big {
        (30.0, 12.0, 6.0, 3.0, color(255, 255, 0, 210))
    } else {
        (18.0, 8.0, 4.0, 2.0, color(255, 255, 0, 230))
    }
}

/// Where the badge goes, from the measured "CAN" text and the eGPU / Jetson
/// badge painted before it (None: there is none).
/// C4: the right column, under that badge. C3: left of it, on its row.
fn place(hud: Rect, egpu: Option<Rect>, text: Point, big: bool) -> Rect {
    let (_, pad_x, pad_y, ..) = look(big);
    let width = f64::from(text.x) + pad_x * 2.0;
    let height = f64::from(text.y) + pad_y * 2.0;
    let hud_right = f64::from(hud.x) + f64::from(hud.width);
    let (right, top) = if big {
        let (right, center) = match egpu {
            Some(egpu) => (
                f64::from(egpu.x) - 12.0,
                f64::from(egpu.y) + f64::from(egpu.height) / 2.0,
            ),
            // Left of the experimental button (border 30, button 192), on
            // the eGPU badge's row.
            None => (
                hud_right - 30.0 - 192.0 - 24.0,
                f64::from(hud.y) + 24.0 + (38.0 + 16.0) / 2.0,
            ),
        };
        (right, center - height / 2.0)
    } else {
        let top = match egpu {
            Some(egpu) => f64::from(egpu.y) + f64::from(egpu.height) + 6.0,
            None => f64::from(hud.y) + 12.0,
        };
        (hud_right - 24.0, top)
    };
    Rect {
        x: math::float(right - width),
        y: math::float(top),
        width: math::float(width),
        height: math::float(height),
    }
}

/// Paints the badge while the link is up; returns its rect.
pub(crate) fn paint(
    context: &Context,
    draw: &mut dyn Draw,
    hud: Rect,
    egpu: Option<Rect>,
) -> Result<Option<Rect>, Error> {
    if !context.ui.borrow().slow.can_link {
        return Ok(None);
    }
    let big = context.big;
    let (size, pad_x, pad_y, thickness, yellow) = look(big);
    let text = text_layout::measure(draw, Font::SemiBold, "CAN", size, 0.0);
    let badge = place(hud, egpu, text, big);
    draw.rounded_segments(badge, 0.35, 8, color(0, 0, 0, 150), false)?;
    draw.rounded_outline(
        badge,
        RoundedOutline {
            roundness: 0.35,
            segments: 8,
            thickness,
            color: yellow,
        },
    )?;
    crate::paint::text(
        draw,
        Point {
            x: math::float(f64::from(badge.x) + pad_x),
            y: math::float(f64::from(badge.y) + pad_y),
        },
        crate::paint::Text {
            value: "CAN",
            font: Font::SemiBold,
            size,
            spacing: 0.0,
            color: yellow,
        },
    )?;
    Ok(Some(badge))
}

#[cfg(test)]
mod tests {
    //! openpilot/common/tests/test_can_link.py (the reading side) and the
    //! badge places of both HUDs.
    use super::{connected, place};
    use openpilot_ui_framework::geometry::{Point, Rect};
    use serde_json::json;

    #[test]
    fn connected_until_stale() {
        let report = json!({"stamp": 100.0, "available": true});
        assert!(connected(&report, 100.0) && connected(&report, 106.9));
        // older than STALE_S: badge off
        assert!(!connected(&report, 107.1));
        // stamp from the future (clock mismatch): off
        assert!(!connected(&report, 99.0));
        // an integer stamp is a number too
        assert!(connected(&json!({"stamp": 100, "available": true}), 103.0));
    }

    #[test]
    fn unavailable_missing_or_garbled_is_off() {
        // no file: read_json gives an empty object
        assert!(!connected(&json!({}), 0.0));
        assert!(!connected(
            &json!({"stamp": 10.0, "available": false}),
            10.0
        ));
        assert!(!connected(&json!({"available": true, "stamp": true}), 1.0));
        assert!(!connected(&json!({"available": 1, "stamp": 1.0}), 1.0));
        assert!(!connected(&json!({"stamp": 1.0}), 1.0));
    }

    fn rect(x: f32, y: f32, width: f32, height: f32) -> Rect {
        Rect {
            x,
            y,
            width,
            height,
        }
    }

    fn placed(hud: Rect, egpu: Option<Rect>, big: bool) -> [f32; 4] {
        // "CAN" measured as 30 x 20
        let badge = place(hud, egpu, Point { x: 30.0, y: 20.0 }, big);
        [badge.x, badge.y, badge.width, badge.height]
    }

    #[test]
    fn c4_badge_sits_in_the_right_column_under_the_egpu_badge() {
        let hud = rect(0.0, 0.0, 476.0, 240.0);
        // alone: the eGPU badge's place (24 px from the right, 12 px down)
        assert_eq!(placed(hud, None, false), [406.0, 12.0, 46.0, 28.0]);
        // 6 px under the eGPU / Jetson badge, still 24 px from the right
        let egpu = rect(300.0, 12.0, 152.0, 36.0);
        assert_eq!(placed(hud, Some(egpu), false), [406.0, 54.0, 46.0, 28.0]);
    }

    #[test]
    fn c3_badge_sits_left_of_the_egpu_badge_on_its_row() {
        let hud = rect(30.0, 30.0, 2100.0, 1020.0);
        // alone: left of the experimental button, centred on the badge row
        assert_eq!(placed(hud, None, true), [1830.0, 65.0, 54.0, 32.0]);
        // 12 px left of the eGPU badge, centred on it
        let egpu = rect(1700.0, 54.0, 160.0, 54.0);
        assert_eq!(placed(hud, Some(egpu), true), [1634.0, 65.0, 54.0, 32.0]);
    }
}
