use super::*;
use crate::onroad::model_renderer::math;
use crate::{
    onroad::{hud::common::WHITE, model_renderer::hsv},
    paint::{color, Image},
};
use openpilot_ui_framework::{
    draw::Ring,
    geometry::{Point, Rect},
};

const DIM: u32 = color(124, 145, 159, 255);
const BLINK: u32 = color(55, 239, 120, 255);
const BLINK_DIM: u32 = color(33, 143, 77, 255);
const PAUSE: u32 = color(255, 110, 90, 255);
const UNKNOWN: u32 = color(255, 196, 102, 255);

fn dial(draw: &mut dyn Draw, rect: Rect, active: bool) -> Result<(), Error> {
    let ink = if active {
        color(105, 226, 188, 255)
    } else {
        DIM
    };
    let at = |dx, dy| Point {
        x: rect.x + 97. + dx,
        y: rect.y + 17. + dy,
    };
    draw.ring(Ring {
        center: at(0., 0.),
        inner: 7.8,
        outer: 9.6,
        start: 145.,
        end: 395.,
        segments: 24,
        color: ink,
    })?;
    for (dx, dy) in [(-6., -6.), (0., -8.), (6., -6.)] {
        draw.line(at(dx, dy), at(dx * 0.75, dy * 0.75), 1.5, ink)?;
    }
    draw.line(at(0., 1.5), at(5., -2.5), 1.65, ink)?;
    draw.circle(at(0., 1.5), 2.1, ink)
}

impl Hud {
    pub(super) fn draw_wheel(
        &mut self,
        frame: &Frame<'_>,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        let wheel = if self.critical {
            self.wheel_critical
        } else {
            self.wheel
        };
        let rect = self.state.rect;
        let x = rect.x + 42.;
        let y = rect.y + 16.5 + math::float(self.wheel_y.x);
        // The original intent animation needs its own space below the fork
        // notice. It is a request, independent of the two vehicle lamps.
        self.turn.set_rect(Rect {
            x: rect.x + 174.,
            y: rect.y + 112.,
            width: 50.,
            height: 20.,
        });
        self.turn.render(frame, draw)?;
        let alpha = math::byte(self.wheel_alpha.x)?;
        let tint = if self.context.ui.borrow().lat_active {
            hsv::blend(
                color(0, 255, 0, alpha),
                color(255, 115, 0, alpha),
                math::clip((self.torque.x.abs() - 0.75) * 4.0, 0.0, 1.0),
            )?
        } else {
            color(230, 230, 230, alpha)
        };
        let messages = self.context.messages.borrow();
        let rotation = -messages::car_state(&messages.state)?.get_steering_angle_deg();
        // Preserve rotation and torque emphasis within the 33 px header.
        let size = math::float(math::interp(self.torque.x.abs(), &[0.5, 1.0], &[31., 33.])?);
        for (texture, ink) in [(wheel, tint), (self.wheel_cap, WHITE)] {
            paint::image(
                draw,
                Image {
                    texture,
                    rect: Rect {
                        x,
                        y,
                        width: size,
                        height: size,
                    },
                    tint: ink,
                    rotation,
                    origin: Point {
                        x: size / 2.,
                        y: size / 2.,
                    },
                },
            )?;
        }
        if self.critical {
            paint::image(
                draw,
                Image {
                    texture: self.exclamation,
                    rect: Rect {
                        x: x + 17.,
                        y: y - 10.,
                        width: 5.,
                        height: 20.,
                    },
                    tint: WHITE,
                    rotation: 0.,
                    origin: Point::default(),
                },
            )?;
        } else if self.debug_speed
            || messages::controls_state(&messages.state)?.get_active_lane_line()
        {
            paint::image(
                draw,
                Image {
                    texture: self.wheel_lane,
                    rect: Rect {
                        x: x - 23.,
                        y: y - 13.,
                        width: 46.,
                        height: 26.,
                    },
                    tint,
                    rotation: 0.,
                    origin: Point::default(),
                },
            )?;
        }
        dial(
            draw,
            rect,
            self.engaged && self.cruise_set && !self.critical,
        )
    }
}

/// Read the car's reported indicators, never a pending request, lever or
/// route. The timebase affects only the brightness of an active icon.
pub(super) fn cancel_arrows(
    sm: &openpilot_messaging::state::State,
    top_icons: bool,
    rect: Rect,
    now: f64,
    mut line: impl FnMut(Point, Point, f32, u32) -> Result<(), Error>,
) -> Result<(), Error> {
    if !top_icons {
        return Ok(());
    }
    let topic = sm.topic("carState").map_err(crate::Error::from)?;
    let car = if topic.seen && topic.alive && topic.valid {
        Some(messages::car_state(sm)?).filter(|state| state.get_can_valid())
    } else {
        None
    };
    let (left, right, paused) = car.map_or((false, false, false), |state| {
        (
            state.get_left_blinker(),
            state.get_right_blinker(),
            state.get_auto_blinker_paused(),
        )
    });
    let lit = if now.rem_euclid(0.76) < 0.38 {
        BLINK
    } else {
        BLINK_DIM
    };
    for (x, dir, active) in [(10.5_f32, 1_f32, left), (74., -1., right)] {
        let ink = if car.is_none() {
            DIM
        } else if active {
            lit
        } else {
            WHITE
        };
        let at = |dx, dy| Point {
            x: rect.x + x + dir * dx,
            y: rect.y + 16.5 + dy,
        };
        line(at(-3., 0.), at(6., 0.), 4.6, ink)?;
        // Fill the arrowhead from the tip toward the stem.
        for n in 0u8..6 {
            let dx = f32::from(n) - 5.;
            let dy = (f32::from(n) + 0.5) * 0.93;
            line(at(dx, -dy), at(dx, dy), 1.2, ink)?;
        }
    }
    let point = |x, y| Point {
        x: rect.x + x,
        y: rect.y + y,
    };
    if paused {
        for x in [7.7, 12.8] {
            line(point(x, 25.), point(x, 29.), 2.2, PAUSE)?;
        }
    }
    if car.is_none() {
        let mark = [
            (72., 25.),
            (73., 24.),
            (75., 24.),
            (76., 25.),
            (76., 26.),
            (74., 27.),
            (74., 28.),
        ];
        for p in mark.windows(2) {
            line(point(p[0].0, p[0].1), point(p[1].0, p[1].1), 1.25, UNKNOWN)?;
        }
        line(point(74., 29.), point(74., 30.5), 1.4, UNKNOWN)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::State;

    #[test]
    fn lamps_independent_of_automation_and_pause() -> Result<(), crate::Error> {
        let mut sm = State::new(&["carState"], Default::default())?;
        let draw = |sm: &State, top_icons, now| {
            let mut lines = Vec::new();
            let rect = Rect {
                x: 10.,
                y: 20.,
                ..Rect::default()
            };
            cancel_arrows(sm, top_icons, rect, now, |a, _, width, ink| {
                assert!((rect.x..rect.x + 119.).contains(&a.x));
                assert!((rect.y..rect.y + 33.).contains(&a.y));
                lines.push((width, ink));
                Ok(())
            })
            .unwrap();
            lines
        };
        let stems = |lines: &[(f32, u32)]| {
            lines
                .iter()
                .filter_map(|&(width, ink)| (width == 4.6).then_some(ink))
                .collect::<Vec<_>>()
        };
        assert_eq!(stems(&draw(&sm, true, 0.)), [DIM, DIM]);
        for (now, (left, right, paused, expected)) in [10., 10.01, 10.02, 10.03].into_iter().zip([
            (false, false, true, [WHITE, WHITE]),
            (true, false, false, [BLINK, WHITE]),
            (false, true, true, [WHITE, BLINK]),
            (true, true, false, [BLINK, BLINK]),
        ]) {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(true);
            let mut car = root.init_car_state();
            car.set_can_valid(true);
            car.set_cruise_cancel_state(true);
            car.set_left_blinker(left);
            car.set_right_blinker(right);
            car.set_auto_blinker_paused(paused);
            sm.update(now, &[capnp::serialize::write_message_to_words(&message)])?;
            let lines = draw(&sm, true, 0.1);
            assert_eq!(stems(&lines), expected);
            assert_eq!(
                lines.iter().filter(|(_, ink)| *ink == PAUSE).count(),
                if paused { 2 } else { 0 }
            );
            assert!(draw(&sm, false, 0.1).is_empty());
        }
        assert_eq!(stems(&draw(&sm, true, 0.5)), [BLINK_DIM, BLINK_DIM]);
        sm.update(11., &[])?;
        let stale = draw(&sm, true, 0.1);
        assert_eq!(stems(&stale), [DIM, DIM]);
        assert!(stale.iter().any(|(_, ink)| *ink == UNKNOWN));
        Ok(())
    }
}
