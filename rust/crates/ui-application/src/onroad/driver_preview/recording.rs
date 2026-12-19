//! C4 driver-camera feedback follows loggerd's published writes, independently of DM.
use super::{eyes, policy, sample_fresh, visibility};
use crate::{paint::color, state::messages};
use num_traits::ToPrimitive;
use openpilot_messaging::state::State;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
};

#[derive(Default)]
pub(super) struct Recording {
    started_frame: Option<i64>,
    paused: bool,
    waiting: bool,
    notice_until: f64,
}

#[derive(Debug, PartialEq)]
pub(super) struct Indicator {
    writing: bool,
    notice: Option<&'static str>,
}

impl Recording {
    pub(super) fn update(
        &mut self,
        input: visibility::Input,
        sm: &State,
        started_frame: i64,
        now: f64,
    ) -> Result<Option<Indicator>, crate::Error> {
        if !input.compact || !input.started || input.alert_visible {
            return Ok(None);
        }
        let Ok(index) = sm.topic("driverEncodeIdx") else {
            return Ok(None);
        };
        if !sample_fresh(sm.topic("carState")?, started_frame, now) {
            return Ok(None);
        }
        let paused = messages::car_state(sm)?.get_driver_recording_paused();
        let writing = !paused && sample_fresh(index, started_frame, now);
        if self.started_frame != Some(started_frame) {
            *self = Self {
                started_frame: Some(started_frame),
                paused,
                ..Self::default()
            };
        }
        if self.paused != paused {
            self.paused = paused;
            self.waiting = !paused;
            self.notice_until = if paused { now + 1. } else { 0. };
        }
        // Unpausing can precede the first keyframe actually written.
        if self.waiting && writing {
            self.waiting = false;
            self.notice_until = now + 1.;
        }
        let notice = (now < self.notice_until && (paused || writing)).then_some(if paused {
            "dcamera 녹화 중지"
        } else {
            "dcam 녹화 시작"
        });
        Ok(Some(Indicator { writing, notice }))
    }
}

impl Indicator {
    pub(super) fn draw(
        &self,
        parent: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<(), openpilot_ui_framework::Error> {
        let [x, y, width, _] = policy::rect(
            f64::from(parent.x),
            f64::from(parent.y),
            f64::from(parent.width),
            f64::from(parent.height),
            true,
        );
        let center = Point {
            x: float(x + width - 7.),
            y: float(y + 7.),
        };
        draw.circle(center, 5., eyes::SHADOW)?;
        if self.writing {
            let alpha = (190. + 65. * (std::f64::consts::TAU * now).cos()).round_ties_even();
            draw.circle(
                center,
                3.5,
                color(255, 63, 65, alpha.to_u8().unwrap_or(190)),
            )?;
        } else {
            draw.circle_lines(
                (
                    center.x.to_i32().unwrap_or(0),
                    center.y.to_i32().unwrap_or(0),
                ),
                3.5,
                color(195, 201, 207, 255),
            )?;
        }
        if let Some(text) = self.notice {
            let w = text_layout::measure(draw, Font::Bold, text, 19., 0.).x;
            let left = parent.x + (parent.width - w) / 2.;
            let top = parent.y + parent.height / 2. - 10.;
            draw.rounded_segments(
                Rect {
                    x: left - 10.,
                    y: top - 5.,
                    width: w + 20.,
                    height: 30.,
                },
                0.35,
                8,
                eyes::SHADOW,
                false,
            )?;
            text_layout::draw_text(
                draw,
                Font::Bold,
                text,
                Point { x: left, y: top },
                19.,
                0.,
                eyes::PEARL,
            )?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_cereal::log_capnp::event;

    fn input() -> visibility::Input {
        visibility::Input {
            compact: true,
            started: true,
            dm_off: true,
            ..Default::default()
        }
    }

    fn car(second: u64, paused: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_log_mono_time(second * 1_000_000_000);
        event.set_valid(true);
        event.init_car_state().set_driver_recording_paused(paused);
        capnp::serialize::write_message_to_words(&message)
    }

    fn index(second: u64, valid: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_log_mono_time(second * 1_000_000_000);
        event.set_valid(valid);
        let _ = event.init_driver_encode_idx();
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn recording_survives_dm_off_and_only_announces_changes() -> Result<(), crate::Error> {
        let mut sm = State::new(&messages::SERVICES, Default::default())?;
        let mut state = Recording::default();
        assert!(!visibility::visible(input()));
        for (second, paused, writing, notice) in [
            (10, false, true, None),
            (11, true, false, Some("dcamera 녹화 중지")),
            (12, true, false, None),
            (13, false, false, None),
            (14, false, true, Some("dcam 녹화 시작")),
            (15, false, true, None),
        ] {
            let mut events = vec![car(second, paused)];
            if writing {
                events.push(index(second, true));
            }
            let now = second.to_f64().unwrap();
            sm.update(now, &events)?;
            assert_eq!(
                state.update(input(), &sm, -1, now)?,
                Some(Indicator { writing, notice })
            );
        }
        sm.update(16., &[car(16, true)])?;
        assert_eq!(state.update(input(), &sm, 5, 16.)?.unwrap().notice, None);
        Ok(())
    }

    #[test]
    fn only_fresh_writes_this_drive_light_the_c4_dot() -> Result<(), crate::Error> {
        let mut sm = State::new(&["carState", "driverEncodeIdx"], Default::default())?;
        let mut state = Recording::default();
        sm.update(10., &[car(10, false), index(10, true)])?;
        for hidden in [
            visibility::Input {
                compact: false,
                ..input()
            },
            visibility::Input {
                started: false,
                ..input()
            },
            visibility::Input {
                alert_visible: true,
                ..input()
            },
        ] {
            assert!(state.update(hidden, &sm, -1, 10.)?.is_none());
        }
        assert!(state.update(input(), &sm, 0, 10.)?.is_none());
        sm.update(10.1, &[car(10, false)])?;
        assert!(!state.update(input(), &sm, 0, 10.1)?.unwrap().writing);
        for (stamp, valid) in [(10, true), (11, false), (12, true)] {
            sm.update(11., &[car(11, false), index(stamp, valid)])?;
            assert!(!state.update(input(), &sm, 0, 11.)?.unwrap().writing);
        }
        sm.update(12., &[car(12, true), index(12, true)])?;
        assert!(!state.update(input(), &sm, 0, 12.)?.unwrap().writing);
        assert!(state.update(input(), &sm, 0, 12.5)?.is_none());
        Ok(())
    }
}
