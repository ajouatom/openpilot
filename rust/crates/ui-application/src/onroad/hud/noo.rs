//! The NOO badge beside the driving model's badge (C3 and C4).
use crate::{context::Context, onroad::model_renderer::math, paint::color, state::messages};
use openpilot_jetlink::status;
use openpilot_mapsd::noo::{State, Tracker};
use openpilot_ui_framework::{
    draw::{Draw, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    text_layout, Error,
};
use std::path::Path;

const PERIOD: f64 = 0.25;

#[derive(Default)]
pub(crate) struct NooHud {
    next: f64,
    tracker: Tracker,
    pub state: Option<State>,
}

impl NooHud {
    pub fn refresh(&mut self, context: &Context) {
        let now = (context.now_monotonic)();
        if now < self.next {
            return;
        }
        self.next = now + PERIOD;
        let egpu = context.ui.borrow().slow.usbgpu_active;
        let sm = context.messages.borrow();
        let guided = messages::carrot_man(&sm.state).is_ok_and(|man| man.get_n_go_pos_dist() > 0);
        self.state = self.tracker.read(
            now,
            || egpu || status::model_active(Path::new(status::MODEL_STATUS), now),
            guided,
        );
    }

    /// C4 uses a small route glyph. C3 retains its full-size NOO badge.
    pub fn paint(
        &self,
        draw: &mut dyn Draw,
        rect: Rect,
        model: Option<Rect>,
        big: bool,
    ) -> Result<(), Error> {
        let Some(state) = self.state else {
            return Ok(());
        };
        if !big {
            let tint = match state {
                State::Active => color(0, 235, 105, 245),
                State::Waiting => color(205, 211, 221, 220),
                State::NoMap => color(255, 165, 0, 240),
            };
            return super::common::status_mark(
                draw,
                super::common::status_box(rect, model),
                super::common::StatusMark::Route,
                tint,
            );
        }
        let (font_size, pad_x, pad_y, gap) = (38.0, 18.0, 8.0, 14.0);
        let text = "NOO";
        let size = text_layout::measure(draw, Font::SemiBold, text, font_size, 0.0);
        let (width, height) = (
            f64::from(size.x) + pad_x * 2.0,
            f64::from(size.y) + pad_y * 2.0,
        );
        let edge = f64::from(rect.x) + f64::from(rect.width);
        let (right, top) = match model {
            Some(model) => (f64::from(model.x) - gap, f64::from(model.y)),
            None => (edge - 246., f64::from(rect.y) + 24.),
        };
        let badge = Rect {
            x: math::float(right - width),
            y: math::float(top),
            width: math::float(width),
            height: math::float(height),
        };
        let dark = color(0, 0, 0, 150);
        let (fill, tint) = match state {
            State::Active => (color(0, 200, 70, 235), color(0, 0, 0, 255)),
            State::Waiting => (dark, color(255, 255, 255, 210)),
            State::NoMap => (dark, color(255, 165, 0, 230)),
        };
        draw.rounded_segments(badge, 0.35, 8, fill, false)?;
        draw.rounded_outline(
            badge,
            RoundedOutline {
                roundness: 0.35,
                segments: 8,
                thickness: 3.,
                color: if state == State::Active { fill } else { tint },
            },
        )?;
        crate::paint::text(
            draw,
            Point {
                x: math::float(f64::from(badge.x) + pad_x),
                y: math::float(f64::from(badge.y) + pad_y),
            },
            crate::paint::Text {
                value: text,
                font: Font::SemiBold,
                size: font_size,
                spacing: 0.0,
                color: tint,
            },
        )
    }
}
