//! `/ws/engine_sound`: the engine sound of the virtual gears for a phone's browser (`VirtualShiftOutput` 2).
//!
//! The same voice as on the comma's and the car's speaker, rendered here and sent as it has to be played: 10 ms of 16 bit
//! little-endian mono a message, and nothing while it is silent. An empty message ends a sound, so that the page takes
//! the next one for a new sound and not for a gap. The page answers with the delay it adds, in ms.
use super::{clock, socket::Sink};
use crate::Error;
use futures_util::SinkExt;
use openpilot_engine_sound::RATE;
use openpilot_messaging::{runtime::SubMaster, state::Options};
use openpilot_params::Params;
use openpilot_soundd::engine::{self, Car, Choice, Voice};
use std::{
    sync::{
        atomic::{AtomicU32, Ordering},
        Arc,
    },
    time::Duration,
};
use tokio::time::Instant;
use tokio_tungstenite::tungstenite::{Error as WsError, Message};

/// What one message holds.
const PIECE: Duration = Duration::from_millis(10);
const SAMPLES: usize = RATE as usize / 100;
/// How often the car is looked at while there is nothing to hear.
const IDLE: Duration = Duration::from_millis(50);
/// Sound that is later than this is left out: a phone that was away must not hear the past.
const LATE: Duration = Duration::from_millis(100);

/// The page's delay in ms; 0 until it has told.
pub(super) type Delay = Arc<AtomicU32>;

pub(super) fn heard(message: &Result<Message, WsError>, delay: &Delay) {
    if let Ok(Message::Text(text)) = message {
        if let Ok(ms) = text.parse::<u16>() {
            delay.store(ms.into(), Ordering::Relaxed);
        }
    }
}

/// The next message: a piece of sound, once an empty one when a sound is over, or none.
fn next(voice: &mut Voice, sounding: &mut bool) -> Option<Message> {
    let before = std::mem::replace(sounding, voice.active());
    if !*sounding {
        return before.then(|| Message::binary(Vec::new()));
    }
    let mut block = [0_f32; SAMPLES];
    voice.mix(&mut block, false, 1.);
    let pcm = block.map(|sample| ((sample * 32767.) as i16).to_le_bytes());
    Some(Message::binary(pcm.concat()))
}

/// Until the page is gone: a phone that does not take the sound only holds up this task.
pub(super) async fn sender(sink: Sink, params: Option<Params>, delay: Delay) -> Result<(), Error> {
    let source = |error: String| Error::Source(error);
    let mut messages = SubMaster::for_runtime(&["carState"], Options::default())
        .map_err(|error| source(error.to_string()))?;
    let params = params.ok_or_else(|| source("Params unavailable".into()))?;
    let (mut voice, mut sounding) = (Voice::new(engine::PHONE), false);
    let mut choice = Choice::default();
    let mut due = Instant::now();
    let mut settings_due = due;
    loop {
        if due >= settings_due {
            settings_due = due + Duration::from_millis(100);
            let params = params.clone();
            choice = tokio::task::spawn_blocking(move || Choice::read(&params))
                .await
                .map_err(|error| source(error.to_string()))?;
        }
        // A failed read leaves the last state to grow stale: the voice then ends by itself.
        let _ = messages.update(Duration::ZERO);
        let now = clock::now()?;
        let car = messages
            .state
            .topic("carState")
            .map_or_else(|_| Car::default(), |topic| engine::car(topic, now));
        match delay.load(Ordering::Relaxed) {
            0 => {}
            ms => voice.latency(ms as f32 / 1000.),
        }
        if voice.update(choice, car) {
            engine::end_preview(&params);
        }
        if let Some(message) = next(&mut voice, &mut sounding) {
            let sent = sink.lock().await.send(message).await;
            sent.map_err(|error| source(error.to_string()))?;
        }
        due = (due + if sounding { PIECE } else { IDLE }).max(Instant::now() - LATE);
        tokio::time::sleep_until(due).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_engine_sound::Drive;

    const TO_PHONE: Choice = Choice {
        sound: 1,
        output: 2,
        preview: 0,
        tone: openpilot_engine_sound::Tone {
            pops: 50,
            low: 50,
            rough: 50,
        },
    };
    const PULL: Car = Car {
        drive: Drive {
            rpm: 5200.,
            load: 0.9,
            gear: 3,
            range: 2,
            free: false,
        },
        moving: true,
    };

    fn loudest(message: &Message) -> i16 {
        let Message::Binary(bytes) = message else {
            panic!("{message:?}");
        };
        assert_eq!(bytes.len(), 2 * SAMPLES);
        let samples = bytes.chunks(2).map(|x| i16::from_le_bytes([x[0], x[1]]));
        samples.map(i16::saturating_abs).max().unwrap()
    }

    #[test]
    fn only_a_sounding_engine_is_sent_and_its_end_is_told_once() {
        let (mut voice, mut sounding) = (Voice::new(engine::PHONE), false);
        // The mode is off, or another speaker plays.
        for (choice, car) in [
            (TO_PHONE, Car::default()),
            (
                Choice {
                    output: 0,
                    ..TO_PHONE
                },
                PULL,
            ),
            (
                Choice {
                    output: 1,
                    preview: 3,
                    ..TO_PHONE
                },
                PULL,
            ),
            (
                Choice {
                    sound: 0,
                    ..TO_PHONE
                },
                PULL,
            ),
        ] {
            assert!(!voice.update(choice, car));
            assert_eq!(next(&mut voice, &mut sounding), None);
        }
        let mut peak = 0;
        for _ in 0..100 {
            voice.update(TO_PHONE, PULL);
            peak = peak.max(loudest(&next(&mut voice, &mut sounding).unwrap()));
        }
        assert!(peak > 8000, "{peak}");
        // carState stops (stale), like the end of the mode: it dies away.
        let mut last = 0;
        for piece in 0.. {
            assert!(piece < 300, "never silent");
            voice.update(TO_PHONE, Car::default());
            match next(&mut voice, &mut sounding) {
                Some(end) if end.is_empty() => break,
                message => last = loudest(&message.unwrap()),
            }
        }
        assert!(last < 100, "{last}");
        voice.update(TO_PHONE, Car::default());
        assert_eq!(next(&mut voice, &mut sounding), None);
    }

    #[test]
    fn the_page_tells_its_delay_and_nothing_else() {
        let delay = Delay::default();
        for (message, ms) in [
            (Message::text("230"), 230),
            (Message::text("-5"), 230),
            (Message::text("99999999"), 230),
            (Message::text("x"), 230),
            (Message::binary(b"40".to_vec()), 230),
            (Message::text("180"), 180),
        ] {
            heard(&Ok(message), &delay);
            assert_eq!(delay.load(Ordering::Relaxed), ms);
        }
    }
}
