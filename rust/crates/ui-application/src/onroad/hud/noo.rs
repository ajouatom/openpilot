//! The NOO badge beside the driving model's badge (C3 and C4): whether a
//! navigation model is driving and the route reaches it. `drivingd` touches
//! the map demand while such a model is connected, `mapsd` writes the map it
//! is given and why there is none. Display only.
use crate::{context::Context, onroad::model_renderer::math, paint::color, state::messages};
use num_traits::ToPrimitive;
use openpilot_jetlink::status;
use openpilot_mapsd::{output, preview};
use openpilot_ui_framework::{
    draw::{Draw, RoundedOutline},
    geometry::{Point, Rect},
    text::Font,
    text_layout, Error,
};
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum State {
    /// The model is driving on the route map.
    Active,
    /// It drives without one: no route is set.
    Waiting,
    /// Guidance is running, but no map of it reaches the model.
    NoMap,
}

/// A slow render or a short gap in the tiles must not blink the badge.
const HOLD: f64 = 2.0;
const PERIOD: f64 = 0.25;

#[derive(Default)]
pub(crate) struct NooHud {
    next: f64,
    mapped: Option<f64>,
    pub state: Option<State>,
}

/// What is known while a navigation model drives.
struct Inputs<'a> {
    /// It is being given a route map.
    map: bool,
    /// mapsd's `reason`; `None` when it has stopped writing one.
    reason: Option<&'a str>,
    /// The navigation app is guiding to a destination.
    guided: bool,
}

impl NooHud {
    pub fn refresh(&mut self, context: &Context) {
        let now = (context.now_monotonic)();
        if now < self.next {
            return;
        }
        self.next = now + PERIOD;
        // The demand says a navigation model is connected; the internal model
        // can still be the one that drives.
        let driving = preview::fresh(Path::new(output::DEMAND_PATH))
            && (context.ui.borrow().slow.usbgpu_active
                || status::read_fresh(Path::new(status::MODEL_STATUS), now)["active"] == true);
        if !driving {
            self.mapped = None;
            self.state = None;
            return;
        }
        let reason = status::read_json(Path::new(preview::STATUS_PATH));
        let sm = context.messages.borrow();
        self.step(
            &Inputs {
                map: output::live(Path::new(output::PATH), (now * 1e9).to_u64().unwrap_or(0)),
                reason: reason["reason"]
                    .as_str()
                    .filter(|_| preview::fresh(Path::new(preview::STATUS_PATH))),
                guided: messages::carrot_man(&sm.state)
                    .is_ok_and(|man| man.get_n_go_pos_dist() > 0),
            },
            now,
        );
    }

    fn step(&mut self, inputs: &Inputs<'_>, now: f64) {
        if inputs.map {
            self.mapped = Some(now);
        }
        self.state = Some(if self.mapped.is_some_and(|at| now - at < HOLD) {
            State::Active
        } else if matches!(inputs.reason, Some("route" | "idle")) && !inputs.guided {
            State::Waiting
        } else {
            State::NoMap
        });
    }

    /// Left of the model's badge on C3. Under it on C4, or in the corner it
    /// left when a long jetSON name moved it below the clock; clear of the
    /// right blind-spot warning at the screen's edge.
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
        let (font_size, pad_x, pad_y, gap) = if big {
            (38.0, 18.0, 8.0, 14.0)
        } else {
            (22.0, 10.0, 5.0, 6.0)
        };
        let text = "NOO";
        let size = text_layout::measure(draw, Font::SemiBold, text, font_size, 0.0);
        let (width, height) = (
            f64::from(size.x) + pad_x * 2.0,
            f64::from(size.y) + pad_y * 2.0,
        );
        let edge = f64::from(rect.x) + f64::from(rect.width);
        let corner = f64::from(rect.y) + if big { 24.0 } else { 12.0 };
        let (right, top) = match (big, model) {
            (true, Some(model)) => (f64::from(model.x) - gap, f64::from(model.y)),
            (true, None) => (edge - 246.0, corner),
            (false, Some(model)) if f64::from(model.y) < corner + height + gap => (
                edge - 52.0,
                f64::from(model.y) + f64::from(model.height) + gap,
            ),
            (false, _) => (edge - 52.0, corner),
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
                thickness: if big { 3.0 } else { 2.0 },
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

#[cfg(test)]
mod tests {
    use super::*;

    fn step(noo: &mut NooHud, now: f64, map: bool, reason: Option<&str>, guided: bool) -> State {
        noo.step(
            &Inputs {
                map,
                reason,
                guided,
            },
            now,
        );
        noo.state.unwrap()
    }

    #[test]
    fn the_map_reaching_the_model_is_noo_and_a_gap_does_not_blink() {
        let mut noo = NooHud::default();
        assert_eq!(
            step(&mut noo, 10.0, true, Some("ready"), true),
            State::Active
        );
        assert_eq!(
            step(&mut noo, 11.9, false, Some("slow"), true),
            State::Active
        );
        assert_eq!(
            step(&mut noo, 12.1, false, Some("slow"), true),
            State::NoMap
        );
    }

    #[test]
    fn without_a_route_it_waits_but_guidance_without_a_map_is_a_fault() {
        let mut noo = NooHud::default();
        assert_eq!(
            step(&mut noo, 1.0, false, Some("route"), false),
            State::Waiting
        );
        // A navigation app that sends no road geometry: carrot guides, no map.
        assert_eq!(
            step(&mut noo, 2.0, false, Some("route"), true),
            State::NoMap
        );
        assert_eq!(
            step(&mut noo, 3.0, false, Some("tiles"), false),
            State::NoMap
        );
        // mapsd stopped.
        assert_eq!(step(&mut noo, 4.0, false, None, false), State::NoMap);
    }
}
