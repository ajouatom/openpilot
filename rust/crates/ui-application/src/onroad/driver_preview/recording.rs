//! C4 driver-camera feedback follows loggerd's published writes, independently of DM.
use super::{eyes, policy, sample_fresh, visibility};
use crate::{paint::color, state::messages};
use openpilot_messaging::state::State;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::{Point, Rect},
    text::Font,
    text_layout::{self, float},
};

const NOTICE_SECONDS: f64 = 3.0;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Status {
    Waiting,
    Paused,
    Recording,
}

#[derive(Debug, PartialEq)]
pub(super) struct Indicator {
    status: Status,
    notice: Option<&'static str>,
}

#[derive(Default)]
pub(super) struct Recording {
    started_frame: Option<i64>,
    paused: bool,
    min_write_frame: i64,
    on_write: Option<&'static str>,
    notice: Option<&'static str>,
    remaining: f64,
    visible_at: Option<f64>,
}

impl Recording {
    fn announce(&mut self, notice: &'static str) {
        self.notice = Some(notice);
        self.remaining = NOTICE_SECONDS;
    }

    fn step(
        &mut self,
        started_frame: i64,
        frame: i64,
        paused: Option<bool>,
        write_frame: Option<i64>,
        alert: bool,
        now: f64,
    ) -> Option<Indicator> {
        if self.started_frame != Some(started_frame) {
            *self = Self {
                started_frame: Some(started_frame),
                on_write: Some("실내 녹화 시작"),
                ..Self::default()
            };
        }
        // Spend only visible time. A newer transition replaces a hidden notice.
        if let Some(last) = self.visible_at.take() {
            self.remaining -= (now - last).max(0.);
        }
        let status = match paused {
            None => Status::Waiting,
            Some(true) => {
                if !self.paused {
                    self.paused = true;
                    self.on_write = Some("실내 녹화 재개");
                    self.announce("실내 녹화 중지");
                }
                Status::Paused
            }
            Some(false) => {
                if self.paused {
                    self.paused = false;
                    self.notice = None;
                    // A short pause may leave a fresh index from before the pause.
                    self.min_write_frame = frame;
                }
                if write_frame.is_some_and(|seen| seen >= self.min_write_frame) {
                    if let Some(text) = self.on_write.take() {
                        self.announce(text);
                    }
                    Status::Recording
                } else {
                    Status::Waiting
                }
            }
        };
        if alert {
            return None;
        }
        let notice = if status != Status::Waiting && self.remaining > 0. {
            self.visible_at = Some(now);
            self.notice
        } else {
            None
        };
        Some(Indicator { status, notice })
    }
}

impl Recording {
    pub(super) fn update(
        &mut self,
        input: visibility::Input,
        sm: &State,
        started_frame: i64,
        now: f64,
        boot_now: f64,
    ) -> Result<Option<Indicator>, crate::Error> {
        if !input.compact || !input.started {
            *self = Self::default();
            return Ok(None);
        }
        let paused = if sample_fresh(sm.topic("carState")?, started_frame, now) {
            Some(messages::car_state(sm)?.get_driver_recording_paused())
        } else {
            None
        };
        // loggerd keeps encoderd's CLOCK_BOOTTIME stamp, unlike card's CLOCK_MONOTONIC.
        let write_frame = sm
            .topic("driverEncodeIdx")
            .ok()
            .filter(|index| sample_fresh(index, started_frame, boot_now))
            .map(|index| index.receive_frame);
        Ok(self.step(
            started_frame,
            sm.frame(),
            paused,
            write_frame,
            input.alert_visible,
            now,
        ))
    }
}

impl Indicator {
    pub(super) fn draw(
        &self,
        parent: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<(), openpilot_ui_framework::Error> {
        // Above the DM eyes, clear of the right-hand OBD column.
        let [x, y, width, _] = policy::rect(
            f64::from(parent.x),
            f64::from(parent.y),
            f64::from(parent.width),
            f64::from(parent.height),
            true,
        );
        let (label, tint) = match self.status {
            Status::Recording => ("실내 녹화", color(255, 70, 75, 255)),
            Status::Paused => ("실내 중지", color(255, 191, 87, 255)),
            Status::Waiting => ("실내 대기", color(194, 202, 213, 255)),
        };
        let size = text_layout::measure(draw, Font::Bold, label, 16., 0.);
        let badge = Rect {
            x: float(x + width) - size.x - 28.,
            y: float(y) - size.y - 12.,
            width: size.x + 28.,
            height: size.y + 8.,
        };
        draw.rounded(badge, 0.4, color(12, 15, 20, 232))?;
        let center = Point {
            x: badge.x + 11.,
            y: badge.y + badge.height / 2.,
        };
        match self.status {
            Status::Recording => {
                let radius = float(4.5 + 0.7 * (std::f64::consts::TAU * now).cos());
                draw.circle(center, radius, tint)?;
            }
            Status::Paused => {
                for offset in [-4., 1.] {
                    draw.rounded(
                        Rect {
                            x: center.x + offset,
                            y: center.y - 5.,
                            width: 3.,
                            height: 10.,
                        },
                        0.25,
                        tint,
                    )?;
                }
            }
            Status::Waiting => draw.circle(center, 3., tint)?,
        }
        text_layout::draw_text(
            draw,
            Font::Bold,
            label,
            Point {
                x: badge.x + 21.,
                y: badge.y + 4.,
            },
            16.,
            0.,
            eyes::PEARL,
        )?;
        if let Some(text) = self.notice {
            let size = text_layout::measure(draw, Font::Bold, text, 23., 0.);
            let left = parent.x + (parent.width - 60. - size.x) / 2.;
            let top = parent.y + (parent.height - size.y) / 2.;
            let panel = Rect {
                x: left - 14.,
                y: top - 8.,
                width: size.x + 28.,
                height: size.y + 16.,
            };
            draw.rounded(panel, 0.35, color(10, 13, 19, 241))?;
            draw.border(panel, 0.35, tint)?;
            text_layout::draw_text(
                draw,
                Font::Bold,
                text,
                Point { x: left, y: top },
                23.,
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

    fn car(ms: u64, paused: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_log_mono_time(ms * 1_000_000);
        event.set_valid(true);
        event.init_car_state().set_driver_recording_paused(paused);
        capnp::serialize::write_message_to_words(&message)
    }

    fn index(ms: u64, valid: bool) -> Vec<u8> {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_log_mono_time(ms * 1_000_000);
        event.set_valid(valid);
        let _ = event.init_driver_encode_idx();
        capnp::serialize::write_message_to_words(&message)
    }

    #[test]
    fn recording_survives_dm_off_and_only_announces_changes() -> Result<(), crate::Error> {
        use Status::*;
        let mut sm = State::new(&messages::SERVICES, Default::default())?;
        let mut state = super::Recording::default();
        assert!(!visibility::visible(input()));
        for (ms, paused, written, status, notice) in [
            (1000, false, false, Waiting, None),
            (1100, false, true, Recording, Some("실내 녹화 시작")),
            (4000, false, true, Recording, Some("실내 녹화 시작")),
            (4200, false, true, Recording, None),
            (4300, true, false, Paused, Some("실내 녹화 중지")),
            // The pre-pause index is still fresh, but must not announce a restart.
            (4400, false, false, Waiting, None),
            (5000, false, true, Recording, Some("실내 녹화 재개")),
            (8100, false, true, Recording, None),
            (8200, true, false, Paused, Some("실내 녹화 중지")),
            (11300, true, false, Paused, None),
        ] {
            let mut events = vec![car(ms, paused)];
            if written {
                events.push(index(ms + 60000, true));
            }
            let now = ms as f64 / 1000.;
            sm.update(now, &events)?;
            assert_eq!(
                state.update(input(), &sm, -1, now, now + 60.)?,
                Some(Indicator { status, notice }),
                "{ms} ms"
            );
        }
        Ok(())
    }

    #[test]
    fn alerts_defer_the_latest_notice_and_pause_its_display_time() {
        let mut state = Recording::default();
        assert!(state.step(0, 1, Some(false), Some(1), true, 1.).is_none());
        assert!(state.step(0, 2, Some(true), None, true, 2.).is_none());
        let pause = Some(Indicator {
            status: Status::Paused,
            notice: Some("실내 녹화 중지"),
        });
        assert_eq!(state.step(0, 3, Some(true), None, false, 8.), pause);
        assert!(state.step(0, 4, Some(true), None, true, 9.).is_none());
        assert_eq!(state.step(0, 5, Some(true), None, false, 16.), pause);
        assert_eq!(state.step(0, 6, Some(true), None, false, 17.9), pause);
        assert_eq!(
            state
                .step(0, 7, Some(true), None, false, 18.)
                .unwrap()
                .notice,
            None
        );
        assert!(state.step(0, 8, Some(false), Some(8), true, 19.).is_none());
        assert_eq!(
            state
                .step(0, 9, Some(false), Some(9), false, 23.)
                .unwrap()
                .notice,
            Some("실내 녹화 재개")
        );
    }

    #[test]
    fn only_fresh_writes_this_drive_light_the_c4_dot() -> Result<(), crate::Error> {
        let mut sm = State::new(&["carState", "driverEncodeIdx"], Default::default())?;
        let mut state = Recording::default();
        sm.update(10., &[car(10000, false), index(70000, true)])?;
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
            assert!(state.update(hidden, &sm, -1, 10., 70.)?.is_none());
        }
        assert_eq!(
            state.update(input(), &sm, 0, 10., 70.)?.unwrap().status,
            Status::Waiting
        );
        sm.update(10.1, &[car(10100, false)])?;
        assert_eq!(
            state.update(input(), &sm, 0, 10.1, 70.1)?.unwrap().status,
            Status::Waiting
        );
        for (stamp, valid) in [(70500, true), (71000, false), (72000, true)] {
            sm.update(11., &[car(11000, false), index(stamp, valid)])?;
            assert_eq!(
                state.update(input(), &sm, 0, 11., 71.)?.unwrap().status,
                Status::Waiting
            );
        }
        sm.update(12., &[car(12000, false), index(72000, true)])?;
        assert_eq!(
            state.update(input(), &sm, 0, 12., 72.)?.unwrap().notice,
            Some("실내 녹화 시작")
        );
        sm.update(12.5, &[car(12500, false)])?;
        assert_eq!(
            state.update(input(), &sm, 0, 12.5, 72.5)?.unwrap(),
            Indicator {
                status: Status::Waiting,
                notice: None
            }
        );
        sm.update(13., &[index(73000, true)])?;
        assert_eq!(
            state.update(input(), &sm, 0, 13., 73.)?.unwrap().status,
            Status::Waiting
        );
        Ok(())
    }
}
