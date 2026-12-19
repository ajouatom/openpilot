use super::*;
use crate::onroad::model_renderer::math;
use crate::{
    onroad::{hud::common::WHITE, model_renderer::hsv},
    paint::{color, Image},
};
use openpilot_ui_framework::geometry::{Point, Rect};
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
        let x = (f64::from(self.state.rect.x) + 18.0 + f64::from(wheel.width) / 2.0).trunc();
        let y =
            (f64::from(self.state.rect.y) + 18.0 + f64::from(wheel.height) / 2.0 + self.wheel_y.x)
                .trunc();
        let scale = math::interp(self.torque.x.abs(), &[0.5, 1.0], &[1.0, 1.5])?;
        let (width, height, margin) = (
            f64::from(wheel.width) * scale,
            f64::from(wheel.height) * scale,
            25.0 * scale,
        );
        self.turn.set_rect(Rect {
            x: math::float(x - width / 2.0 - margin),
            y: math::float(y - height / 2.0 - margin),
            width: math::float(width + margin * 2.0),
            height: math::float(height + margin * 2.0),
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
        let destination = Rect {
            x: math::float(x),
            y: math::float(y),
            width: math::float(width),
            height: math::float(height),
        };
        let origin = Point {
            x: math::float(width / 2.0),
            y: math::float(height / 2.0),
        };
        paint::image(
            draw,
            Image {
                texture: wheel,
                rect: destination,
                tint,
                rotation,
                origin,
            },
        )?;
        paint::image(
            draw,
            Image {
                texture: self.wheel_cap,
                rect: destination,
                tint: WHITE,
                rotation,
                origin,
            },
        )?;
        if self.critical {
            let rect = Rect {
                x: math::float(
                    x - f64::from(self.exclamation.width) / 2.0
                        + f64::from(wheel.width) / 2.0
                        + 10.0,
                ),
                y: math::float(y - f64::from(self.exclamation.height) / 2.0),
                width: self.exclamation.width,
                height: self.exclamation.height,
            };
            paint::image(
                draw,
                Image {
                    texture: self.exclamation,
                    rect,
                    tint: WHITE,
                    rotation: 0.0,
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
                        x: math::float(x - f64::from(self.wheel_lane.width) / 2.0),
                        y: math::float(y - f64::from(self.wheel_lane.height) / 2.0 - 3.0),
                        width: self.wheel_lane.width,
                        height: self.wheel_lane.height,
                    },
                    tint,
                    rotation: 0.0,
                    origin: Point::default(),
                },
            )?;
        }
        drop(messages);
        self.side(draw, wheel, [x, y])
    }
}

pub(super) fn cancel_arrows(
    sm: &openpilot_messaging::state::State,
    top_icons: bool,
    rect: Rect,
    wheel_width: f32,
    mut line: impl FnMut(Point, Point, f32, u32) -> Result<(), Error>,
) -> Result<(), Error> {
    let car = sm.topic("carState").map_err(crate::Error::from)?;
    if !top_icons || !car.alive || !car.valid {
        return Ok(());
    }
    let ink = if messages::car_state(sm)?.get_auto_blinker_paused() {
        color(255, 110, 90, 255)
    } else {
        color(90, 245, 170, 255)
    };
    let cx = rect.x + 18. + wheel_width / 2.;
    let y = rect.y + 9.;
    for side in [-1_f32, 1.] {
        let at = |dx: f32, dy: f32| Point {
            x: cx + side * dx,
            y: y + dy,
        };
        let tip = at(22., 0.);
        for (width, tint) in [(4., color(0, 0, 0, 180)), (2., ink)] {
            line(tip, at(4., 0.), width, tint)?;
            for dy in [-5., 5.] {
                line(tip, at(16., dy), width, tint)?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::State;

    #[test]
    fn cancel_arrows_follow_the_session_latch_and_hide_on_data_loss() -> Result<(), crate::Error> {
        let mut sm = State::new(&["carState"], Default::default())?;
        let draw = |sm: &State, top_icons| {
            let mut lines = Vec::new();
            let rect = Rect {
                x: 10.,
                y: 20.,
                ..Rect::default()
            };
            cancel_arrows(sm, top_icons, rect, 80., |a, b, width, ink| {
                if width == 2. {
                    lines.push((a.x, a.y, b.y, ink));
                }
                Ok(())
            })
            .unwrap();
            lines
        };
        for (now, paused, expected) in [
            (10., true, color(255, 110, 90, 255)),
            (10.01, false, color(90, 245, 170, 255)),
        ] {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(true);
            let mut car = root.init_car_state();
            car.set_cruise_cancel_state(true);
            car.set_auto_blinker_paused(paused);
            sm.update(now, &[capnp::serialize::write_message_to_words(&message)])?;
            let lines = draw(&sm, true);
            assert_eq!(lines.len(), 6);
            assert!(lines.iter().all(|line| line.3 == expected));
            assert_eq!(lines[0], (46., 29., 29., expected));
            assert_eq!(lines[3], (90., 29., 29., expected));
            assert!(draw(&sm, false).is_empty());
        }
        sm.update(11., &[])?;
        assert!(draw(&sm, true).is_empty());
        Ok(())
    }
}
