pub mod eyes;
pub mod policy;
mod recording;
pub mod visibility;
use crate::{context::Context, state::messages};
use num_traits::ToPrimitive;
use openpilot_cereal::log_capnp::driver_monitoring_state::MonitoringPolicy;
use openpilot_messaging::state::State;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
};

fn sample_fresh(topic: &openpilot_messaging::state::Topic, started_frame: i64, now: f64) -> bool {
    topic.valid
        && topic.alive
        && topic.receive_frame > started_frame
        && policy::sample_fresh(now, topic.log_mono_time.to_f64().unwrap_or(0.0) / 1e9)
}

/// The engine mode (`VirtualShiftTest`) runs. dmonitoringd is off in it.
fn engine_mode(sm: &State, started_frame: i64, now: f64) -> Result<bool, crate::Error> {
    Ok(sample_fresh(sm.topic("carState")?, started_frame, now)
        && messages::car_state(sm)?.get_virtual_gear() > 0)
}

/// Passive pearl-eye DM character shared by C3 and C4. No camera consumer;
/// it neither writes IsDriverViewEnabled nor handles touches.
pub struct DriverPreview {
    context: Context,
    compact: bool,
    eyes: eyes::Eyes,
    recording: recording::Recording,
    started_frame: i64,
}
impl DriverPreview {
    pub fn new(context: Context) -> Self {
        let compact = !context.big;
        Self {
            context,
            compact,
            eyes: eyes::Eyes::default(),
            recording: recording::Recording::default(),
            started_frame: -1,
        }
    }
    pub fn draw_onroad(
        &mut self,
        parent: Rect,
        alert_visible: bool,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<bool, crate::Error> {
        let sm = self.context.messages.borrow();
        let (input, started_frame) = {
            let ui = self.context.ui.borrow();
            let realtime = ui.realtime.value;
            (
                visibility::Input {
                    started: ui.started,
                    engaged: ui.started && messages::selfdrive_state(&sm.state)?.get_enabled(),
                    alert_visible,
                    compact: self.compact,
                    always_on_dm: realtime.always_on_dm,
                    dm_preview_always: realtime.dm_preview_always,
                    dm_off: realtime.dm_off || engine_mode(&sm.state, ui.started_frame, now)?,
                },
                ui.started_frame,
            )
        };
        if self.compact {
            let boot = rustix::time::clock_gettime(rustix::time::ClockId::Boottime);
            let boot_now = boot.tv_sec as f64 + boot.tv_nsec as f64 / 1e9;
            if let Some(indicator) =
                self.recording
                    .update(input, &sm.state, started_frame, now, boot_now)?
            {
                indicator.draw(parent, now, draw)?;
            }
        }
        let visible = visibility::visible(input);
        // Hidden or a new drive: the next eyes never blend with the old pose.
        if !visible || self.started_frame != started_frame {
            self.eyes = eyes::Eyes::default();
        }
        self.started_frame = started_frame;
        if !visible {
            return Ok(false);
        }
        let fresh = |service| -> Result<bool, crate::Error> {
            Ok(sample_fresh(sm.state.topic(service)?, started_frame, now))
        };
        let dm = messages::driver_monitoring_state(&sm.state)?;
        let vision = dm.get_vision_policy_state()?;
        let model = messages::driver_state(&sm.state)?;
        let rhd = dm.get_is_r_h_d();
        let driver = if rhd {
            model.get_right_driver_data()?
        } else {
            model.get_left_driver_data()?
        };
        let orientation: Vec<_> = driver
            .get_face_orientation()?
            .iter()
            .map(f64::from)
            .collect();
        let orientation_std: Vec<_> = driver
            .get_face_orientation_std()?
            .iter()
            .map(f64::from)
            .collect();
        let frame = self.eyes.update(eyes::Sample {
            now,
            monitoring_fresh: fresh("driverMonitoringState")?,
            driver_fresh: fresh("driverStateV2")?,
            frame_id: model.get_frame_id(),
            camera_unavailable: dm.get_camera_unavailable(),
            face_detected: vision.get_face_detected(),
            distracted: vision.get_is_distracted(),
            lockout: dm.get_lockout() || dm.get_always_on_lockout(),
            wheel_policy: dm.get_active_policy()? == MonitoringPolicy::Wheeltouch,
            rhd,
            driver: eyes::Driver {
                orientation: &orientation,
                orientation_std: &orientation_std,
                left_eye: f64::from(driver.get_left_eye_prob()),
                right_eye: f64::from(driver.get_right_eye_prob()),
                left_blink: f64::from(driver.get_left_blink_prob()),
                right_blink: f64::from(driver.get_right_blink_prob()),
                sunglasses: f64::from(driver.get_sunglasses_prob()),
            },
        });
        let rect = policy::rect(
            f64::from(parent.x),
            f64::from(parent.y),
            f64::from(parent.width),
            f64::from(parent.height),
            self.compact,
        );
        let point = |[x, y]: [f64; 2]| Point {
            x: float(x),
            y: float(y),
        };
        for shape in eyes::shapes(&frame, rect, self.compact) {
            match shape {
                eyes::Shape::Rounded {
                    rect: [x, y, width, height],
                    segments,
                    color,
                } => draw.rounded_segments(
                    Rect {
                        x: float(x),
                        y: float(y),
                        width: float(width),
                        height: float(height),
                    },
                    1.0,
                    segments,
                    color,
                    false,
                )?,
                eyes::Shape::Circle {
                    center,
                    radius,
                    color,
                } => draw.circle(point(center), float(radius), color)?,
                eyes::Shape::CircleLines {
                    center: [x, y],
                    radius,
                    color,
                } => draw.circle_lines(
                    (x.to_i32().unwrap_or(0), y.to_i32().unwrap_or(0)),
                    float(radius),
                    color,
                )?,
                eyes::Shape::Line {
                    from,
                    to,
                    thick,
                    color,
                } => draw.line(point(from), point(to), float(thick), color)?,
            }
        }
        let [x, y, width, height] = rect;
        let (label_h, font_size) = eyes::label_metrics(self.compact);
        if self.compact {
            let cy = float(y + height - label_h * 0.5 - 1.);
            for (delta, color) in [(1., eyes::SHADOW), (0., eyes::tint(frame.kind))] {
                crate::mici::onroad::layout::fit_text(
                    draw,
                    frame.label,
                    [float(x) + 2. + delta, cy + delta, float(width) - 4.],
                    14.,
                    0.,
                    color,
                    false,
                )?;
            }
            return Ok(true);
        }
        let label_width =
            f64::from(text_layout::measure(draw, Font::Bold, frame.label, font_size, 0.0).x);
        let position = [x + (width - label_width) / 2.0, y + height - label_h];
        for (offset, color) in [(1.0, eyes::SHADOW), (0.0, eyes::tint(frame.kind))] {
            text_layout::draw_text(
                draw,
                Font::Bold,
                frame.label,
                point([position[0] + offset, position[1] + offset]),
                font_size,
                0.0,
                color,
            )?;
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;

    fn car(ms: u64, gear: u8) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_log_mono_time(ms * 1_000_000);
        event.set_valid(true);
        event.init_car_state().set_virtual_gear(gear);
        capnp::serialize::write_message_to_words(&message)
    }

    /// Owner 12-23: no eyes in the engine mode, although DmPreviewAlways shows them
    /// everywhere else. They are back once it ends or the car is silent.
    #[test]
    fn no_eyes_while_the_engine_mode_runs() -> Result<(), crate::Error> {
        let mut sm = State::new(&messages::SERVICES, Default::default())?;
        let eyes = |sm: &State, now| -> Result<bool, crate::Error> {
            Ok(visibility::visible(visibility::Input {
                started: true,
                compact: true,
                dm_preview_always: true,
                dm_off: engine_mode(sm, -1, now)?,
                ..Default::default()
            }))
        };
        assert!(eyes(&sm, 0.9)?);
        for (ms, gear) in [(1000, 0), (1050, 1), (1100, 8), (1150, 0), (1200, 3)] {
            let now = ms as f64 / 1000.;
            sm.update(now, &[car(ms, gear)])?;
            assert_eq!(eyes(&sm, now)?, gear == 0, "{ms} ms");
        }
        assert!(eyes(&sm, 5.)?);
        Ok(())
    }
}
