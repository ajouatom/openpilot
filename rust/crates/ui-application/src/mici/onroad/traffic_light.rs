use super::confidence_ball::{center, circle_gradient, RADIUS};
use crate::{context::Context, paint::color, state::messages};
use num_traits::ToPrimitive;
use openpilot_ui_framework::{
    animation::Filter,
    draw::Draw,
    widget::{Frame, RenderResult, Widget, WidgetState},
    Error,
};

pub struct TrafficLight {
    state: WidgetState,
    context: Context,
    current: i32,
    signal: crate::signal_status::Status,
    green_start: Option<f64>,
    alpha_filter: Filter,
}
impl TrafficLight {
    pub fn new(context: Context) -> Self {
        Self {
            state: WidgetState::default(),
            context,
            current: 0,
            signal: Default::default(),
            green_start: None,
            alpha_filter: Filter::new(0.0, 1.0, 60.0),
        }
    }
    pub fn visible(&self) -> bool {
        self.alpha_filter.x > 0.05 || self.signal.visible
    }
    pub fn opacity(&self) -> f64 {
        self.alpha_filter.x
    }
}
/// Takes in one plan state (1 red, 2 green, else unknown) and says whether to light the mark.
fn step(current: &mut i32, green_start: &mut Option<f64>, traffic: i32, now: f64) -> bool {
    match traffic {
        1 => {
            *current = 1;
            *green_start = None;
            true
        }
        2 => {
            *current = 2;
            now - *green_start.get_or_insert(now) <= 2.0
        }
        _ => {
            // The mark fades in the colour it had: unknown after red is not green.
            if *current == 3 {
                *current = 0;
            }
            *green_start = None;
            false
        }
    }
}
impl Widget for TrafficLight {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn update(&mut self, _: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        self.signal =
            crate::signal_status::Status::from_messages(&self.context.messages.borrow().state)?;
        if self.signal.paused {
            self.current = 3;
            self.green_start = None;
            self.alpha_filter.x = 1.;
            return Ok(());
        }
        if self.current == 3 {
            self.alpha_filter.x = 0.;
        }
        let traffic =
            messages::longitudinal_plan(&self.context.messages.borrow().state)?.get_traffic_state();
        let now = (self.context.now_monotonic)();
        let visible = step(&mut self.current, &mut self.green_start, traffic, now);
        self.alpha_filter.update(f64::from(visible));
        Ok(())
    }
    fn paint(&mut self, _: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        let alpha = self.alpha_filter.x.clamp(0.0, 1.0);
        if alpha <= 0.01 && !self.signal.visible {
            return Ok(RenderResult::None);
        }
        let alpha = (255.0 * alpha)
            .to_u8()
            .ok_or(Error::Contract("invalid traffic light alpha"))?;
        let (top, bottom) = if self.current == 1 {
            (color(255, 80, 80, alpha), color(255, 0, 0, alpha))
        } else {
            (color(120, 255, 120, alpha), color(0, 255, 0, alpha))
        };
        let (x, y) = center(self.state.rect);
        if self.current == 3 {
            crate::signal_status::draw_pause(draw, x, y, RADIUS)?;
            return Ok(RenderResult::None);
        }
        circle_gradient(draw, x, y, top, bottom)?;
        self.signal.draw_assist(draw, x, y, RADIUS)?;
        Ok(RenderResult::None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_keeps_the_colour_and_only_a_seen_green_turns_it_green() {
        let (mut current, mut start) = (0, None);
        let mut at = |traffic, now| (step(&mut current, &mut start, traffic, now), current);
        assert_eq!(at(0, 1.), (false, 0));
        assert_eq!(at(1, 2.), (true, 1));
        assert_eq!(at(0, 3.), (false, 1), "red fades in red");
        assert_eq!(at(2, 4.), (true, 2));
        assert_eq!(at(2, 6.5), (false, 2), "green lights for two seconds");
        assert_eq!(at(0, 7.), (false, 2), "green fades in green");
        assert_eq!(at(2, 8.), (true, 2), "a new green lights again");
        assert_eq!(at(1, 9.), (true, 1));
    }

    #[test]
    fn unknown_after_a_pause_drops_the_pause_mark() {
        let (mut current, mut start) = (3, None);
        assert!(!step(&mut current, &mut start, 0, 1.));
        assert_eq!(current, 0);
    }
}
