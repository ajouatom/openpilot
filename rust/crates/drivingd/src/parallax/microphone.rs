//! Optional, non-conflated input. Never forward PCM to Jetlink or hold up
//! model inference when a service is unavailable.
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::services;
use openpilot_msgq::Subscriber;
use openpilot_parallax::audio::{Buffer, Features};
use std::time::Duration;

pub(super) struct Microphone {
    alerts: Subscriber,
    mic: Subscriber,
    audio: Buffer,
}
impl Microphone {
    pub(super) fn open() -> Option<Self> {
        if std::env::var("CARROT_PARALLAX_AUDIO").is_ok_and(|value| value != "1") {
            return None;
        }
        let subscribe = |name: &str| {
            Subscriber::for_runtime(name, false, services::lookup(name)?.queue_size).ok()
        };
        Some(Self {
            alerts: subscribe("selfdriveState")?,
            mic: subscribe("rawAudioData")?,
            audio: Buffer::default(),
        })
    }
    pub(super) fn reset(&mut self) {
        self.audio.reset();
    }
    fn drain(&mut self) -> Option<()> {
        for socket in [&mut self.alerts, &mut self.mic] {
            // Bound drain time even for a continuously writing producer.
            for _ in 0..64 {
                let Some(packet) = socket.receive(Duration::ZERO).ok()? else {
                    break;
                };
                let msg = capnp::serialize::read_message(&packet[..], Default::default()).ok()?;
                let e = msg.get_root::<event::Reader>().ok()?;
                match e.which().ok()? {
                    event::SelfdriveState(s) => self.audio.alert(
                        e.get_log_mono_time(),
                        s.ok()?.get_alert_sound().ok()? as u16,
                    ),
                    event::RawAudioData(a) => self
                        .audio
                        .push(e.get_log_mono_time(), a.ok()?.get_data().ok()?),
                    _ => return None,
                }
            }
        }
        Some(())
    }
    pub(super) fn read(&mut self) -> Option<Features> {
        if self.drain().is_none() {
            self.reset();
            return None;
        }
        self.audio.features(crate::clock::timestamp().ok()?)
    }
    /// Drains pending packets and clears history while Parallax is inactive.
    pub(super) fn discard(&mut self) {
        let _ = self.drain();
        self.reset();
    }
}
