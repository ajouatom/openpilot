//! The engine sound of the virtual gears (`VirtualShiftTest`) and the listen button of Carrot Web, under the alerts.
//!
//! Alerts always win. `mix` only adds to a block the alert code has finished: while an alert sounds the engine fades
//! out within 20 ms, and from there the block is the alert's, bit for bit. The voice has a lock of its own and a panic
//! in it is caught, so nothing here can delay or stop an alert. With the mode off no voice exists.
use crate::Policy;
use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};
use openpilot_engine_sound::{Demo, Drive, Engine, Tone};
use openpilot_messaging::state::Topic;
use openpilot_params::Params;
use std::{
    panic::{catch_unwind, AssertUnwindSafe},
    sync::Mutex,
};

const PREVIEW: &str = "EngineSoundPreview";
/// Per sample: 20 ms to silence, 0.2 s back.
const DOWN: f32 = 1. / 960.;
const UP: f32 = DOWN / 10.;
/// card sends carState every 10 ms.
const STALE_S: f64 = 0.5;

/// A speaker, and how the voice is fitted to it.
#[derive(Clone, Copy, Debug)]
pub struct Speaker {
    /// The value of `VirtualShiftOutput` that means this one.
    output: u8,
    /// Of the volume given to `mix`.
    level: f64,
    /// How long a sample takes to the ear, s.
    latency: f32,
}

/// soundd. -12 dB under the volume of the alerts, which follows the cabin noise and `SoundVolumeAdjust`. A sample waits
/// up to one `PortAudio` block (4096, 85 ms).
pub const COMMA: Speaker = Speaker {
    output: 0,
    level: 0.25,
    latency: 0.09,
};
/// `car_audio`. As loud as music, which the car's own knob sets. Bluetooth: sent 60 to 80 ms ahead, and the car holds
/// some more (an estimate; not measured on the car).
pub const CAR: Speaker = Speaker {
    output: 1,
    level: 1.,
    latency: 0.18,
};
/// carrot-server `/ws/engine_sound`: a phone's browser, which the car plays over Bluetooth. The page says how long a sample
/// takes (`Voice::latency`).
pub const PHONE: Speaker = Speaker {
    output: 2,
    level: 1.,
    latency: 0.2,
};

/// What the user chose in Carrot Web > Tools. Also read by `car_audio` and carrot-server.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Choice {
    /// `engine-sound` preset; 0 none.
    pub sound: u8,
    /// `VirtualShiftOutput`: 0 the comma's speaker (soundd), 1 the car's (`car_audio`), 2 a phone (carrot-server). The car
    /// counts only once one is picked, like in the manager's `output`.
    pub output: u8,
    /// Preset the listen button asks for; 0 none.
    pub preview: u8,
    pub tone: Tone,
}

impl Choice {
    pub fn read(params: &Params) -> Self {
        let number = |key| {
            let value = openpilot_beepd::volume_setting(params, key).unwrap_or(0);
            u8::try_from(value).unwrap_or(0)
        };
        let picked = params.get("CarAudioAddress").ok().flatten();
        Self {
            sound: number("VirtualShiftSound"),
            output: match number("VirtualShiftOutput") {
                1 if picked.is_some_and(|car| !car.is_empty()) => 1,
                2 => 2,
                _ => 0,
            },
            preview: number(PREVIEW),
            tone: params
                .get("VirtualShiftTone")
                .ok()
                .flatten()
                .and_then(|text| Tone::parse(std::str::from_utf8(&text).ok()?))
                .unwrap_or_default(),
        }
    }
}

/// The listen request is over. In a thread: the write waits for the disk, which an alert must not.
pub fn end_preview(params: &Params) {
    let params = params.clone();
    let write = move || {
        if let Err(error) = params.put(PREVIEW, b"0") {
            eprintln!("{PREVIEW}: {error}");
        }
    };
    if let Err(error) = std::thread::Builder::new().spawn(write) {
        eprintln!("{PREVIEW}: {error}");
    }
}

/// The virtual engine and whether the car moves. Without a fresh carState (parked): engine off, standing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Car {
    pub drive: Drive,
    pub moving: bool,
}

pub fn car(topic: &Topic, now: f64) -> Car {
    if !topic.fresh(now, STALE_S) {
        return Car::default();
    }
    match topic.event().ok().and_then(|event| event.which().ok()) {
        Some(event::CarState(Ok(car))) => Car {
            drive: Drive {
                rpm: car.get_virtual_rpm(),
                load: car.get_gas(),
                gear: car.get_virtual_gear(),
                range: car.get_virtual_shift_range(),
                // The lever itself: at a stop in D the virtual gear is the first as well.
                free: matches!(
                    car.get_gear_shifter(),
                    Ok(GearShifter::Park | GearShifter::Neutral)
                ),
            },
            // The Bluetooth daemon's "stationary", which opened the listen button.
            moving: car.get_v_ego().abs() >= 0.1,
        },
        _ => Car::default(),
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Want {
    #[default]
    Nothing,
    Engine(u8),
    Demo(u8),
}

enum Source {
    Engine(Box<Engine>),
    Demo(Box<Demo>),
}

pub struct Voice {
    speaker: Speaker,
    want: Want,
    /// What `source` plays; it is exchanged only while faded out.
    playing: Want,
    source: Option<Source>,
    drive: Drive,
    tone: Tone,
    fade: f32,
    level: f32,
    block: Vec<f32>,
    /// The listen request being served, whether it is over and whether the caller has been told.
    asked: u8,
    over: bool,
    told: bool,
}

impl Voice {
    pub fn new(speaker: Speaker) -> Self {
        Self {
            speaker,
            want: Want::Nothing,
            playing: Want::Nothing,
            source: None,
            drive: Drive::default(),
            tone: Tone::default(),
            fade: 0.,
            level: 0.,
            block: Vec::new(),
            asked: 0,
            over: false,
            told: false,
        }
    }

    /// Something to hear, now or in the next block.
    pub fn active(&self) -> bool {
        self.want != Want::Nothing || self.source.is_some()
    }

    /// How long a sample takes to the ear from now on, s.
    pub fn latency(&mut self, seconds: f32) {
        self.speaker.latency = seconds;
    }

    /// The listen request cannot be served: the next `update` says it is over.
    pub fn give_up(&mut self) {
        self.over |= self.asked != 0;
    }

    /// Follows the car and the page. True once when a listen request is over: played, or the car moves.
    pub fn update(&mut self, choice: Choice, car: Car) -> bool {
        self.tone = choice.tone;
        let Choice { sound, preview, .. } = if choice.output == self.speaker.output {
            choice
        } else {
            Choice::default()
        };
        if preview != self.asked {
            (self.asked, self.over, self.told) = (preview, false, false);
        }
        self.over |= preview != 0 && car.moving;
        self.drive = car.drive;
        if sound == 0 {
            self.drive.gear = 0;
        }
        self.want = if preview != 0 && !self.over {
            Want::Demo(preview)
        } else if self.drive.gear > 0 {
            Want::Engine(sound)
        } else if matches!(self.playing, Want::Engine(_)) {
            self.playing // gear 0: the engine dies away by itself, `mix` lets it go when it is silent
        } else {
            Want::Nothing
        };
        let end = self.over && !self.told;
        self.told |= end;
        end
    }

    /// Adds the voice to a finished block. `alert`: an alert sounds in it. `volume`: that of the alerts.
    pub fn mix(&mut self, output: &mut [f32], alert: bool, volume: f64) {
        let level = (self.speaker.level * volume) as f32;
        let small = self.speaker.output == COMMA.output;
        if self.fade == 0. && self.playing != self.want {
            self.playing = self.want;
            self.level = level;
            self.source = match self.want {
                Want::Nothing => None,
                Want::Engine(id) => Some(Source::Engine(Box::new(Engine::new(id)))),
                Want::Demo(id) => Some(Source::Demo(Box::new(Demo::new(id)))),
            };
        }
        let Some(source) = &mut self.source else {
            return;
        };
        self.block.resize(output.len(), 0.);
        let done = match source {
            Source::Engine(engine) => {
                engine.tone(self.tone);
                engine.latency(self.speaker.latency);
                engine.set(self.drive);
                engine.render(&mut self.block, small);
                engine.silent()
            }
            Source::Demo(demo) => {
                demo.tone(self.tone);
                let ended = !demo.render(&mut self.block, small);
                self.over |= ended;
                ended
            }
        };
        let open = !alert && self.playing == self.want;
        for (out, voice) in output.iter_mut().zip(&self.block) {
            self.fade = if open {
                (self.fade + UP).min(1.)
            } else {
                (self.fade - DOWN).max(0.)
            };
            if self.fade > 0. {
                self.level += (level - self.level) * DOWN;
                // Never into the room an alert needs: the sum stays inside the range.
                let room = (1. - out.abs()).max(0.);
                *out += (voice * self.fade * self.level).clamp(-room, room);
            }
        }
        if done {
            (self.source, self.fade) = (None, 0.);
            (self.playing, self.want) = (Want::Nothing, Want::Nothing);
        }
    }
}

/// One block for the speaker: the alert as always, then the voice under it. False stops the stream, which only the
/// alert code may do: a panic in the voice poisons its lock, so it stays off and the alerts go on.
pub fn render(policy: &Mutex<Policy>, voice: &Mutex<Voice>, output: &mut [f32]) -> bool {
    let (alert, volume) = {
        let Ok(mut policy) = policy.lock() else {
            return false;
        };
        let playback = &mut policy.playback;
        let before = playback.frame;
        if playback.render(output).is_err() {
            return false;
        }
        // The playhead moves for real alert samples only.
        (playback.frame != before, playback.volume)
    };
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Ok(mut voice) = voice.lock() {
            voice.mix(output, alert, volume);
        }
    }));
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Input, Sound};
    use openpilot_messaging::state::{Options, State};

    /// The callback's block on the device.
    const BLOCK: usize = 4096;
    const ONCE: u16 = 6;
    const LOOP: u16 = 4;
    const FAST: Drive = Drive {
        rpm: 5200.,
        load: 0.9,
        gear: 3,
        range: 2,
        free: false,
    };

    /// An alert that is loud, full of steps and never zero.
    fn clip(length: usize) -> Vec<f32> {
        let mut state = 7_u32;
        (0..length)
            .map(|_| {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let x = (state >> 8) as f32 / 8_388_608. - 1.;
                x.signum() * x.abs().max(0.1)
            })
            .collect()
    }

    struct Speaker {
        policy: Mutex<Policy>,
        voice: Mutex<Voice>,
    }

    impl Speaker {
        fn new(volume: f64) -> Self {
            let sound = |alert, length, loops| Sound {
                alert,
                samples: clip(length),
                loops,
            };
            let sounds = vec![sound(ONCE, 10_000, Some(1)), sound(LOOP, 7_001, None)];
            let mut policy = Policy::new(sounds, false);
            policy.playback.volume = volume;
            Self {
                policy: Mutex::new(policy),
                voice: Mutex::new(Voice::new(COMMA)),
            }
        }

        fn alert(&self, alert: u16) {
            self.policy.lock().unwrap().playback.update_alert(alert);
        }

        fn update(&self, choice: Choice, drive: Drive, moving: bool) -> bool {
            let car = Car { drive, moving };
            self.voice.lock().unwrap().update(choice, car)
        }

        fn block(&self) -> Vec<f32> {
            let mut output = vec![9.; BLOCK];
            assert!(render(&self.policy, &self.voice, &mut output));
            output
        }

        fn idle(&self) -> bool {
            self.voice.lock().unwrap().source.is_none()
        }
    }

    const ON: Choice = Choice {
        sound: 1,
        output: 0,
        preview: 0,
        tone: Tone {
            pops: 50,
            low: 50,
            rough: 50,
        },
    };

    fn bits(samples: &[f32]) -> Vec<u32> {
        samples.iter().map(|x| x.to_bits()).collect()
    }

    fn peak(samples: &[f32]) -> f32 {
        samples.iter().fold(0., |peak, x| peak.max(x.abs()))
    }

    /// The old callback: only the alert code.
    fn alone(speaker: &Speaker) -> Vec<f32> {
        let mut output = vec![9.; BLOCK];
        let mut policy = speaker.policy.lock().unwrap();
        policy.playback.render(&mut output).unwrap();
        output
    }

    #[test]
    fn with_the_mode_off_every_bit_is_the_alerts() {
        let (new, old) = (Speaker::new(0.7), Speaker::new(0.7));
        for step in 0..60_u16 {
            let alert = [0, ONCE, 0, LOOP, ONCE][usize::from(step / 4 % 5)];
            for speaker in [&new, &old] {
                let input = Input {
                    updated_selfdrive: true,
                    alert,
                    pressure: Some(f64::from(step)),
                    ..Input::default()
                };
                speaker.policy.lock().unwrap().step(&input);
            }
            // The default sound is chosen and the car drives; only the engine mode is off.
            let parked = Drive { gear: 0, ..FAST };
            assert!(!new.update(ON, parked, true));
            assert_eq!(bits(&new.block()), bits(&alone(&old)), "step {step}");
            assert!(new.idle());
        }
    }

    #[test]
    fn an_alert_silences_the_engine_in_20_ms_and_keeps_every_bit() {
        for alert in [ONCE, LOOP] {
            let (new, old) = (Speaker::new(1.), Speaker::new(1.));
            for _ in 0..12 {
                new.update(ON, FAST, true);
                assert!(peak(&new.block()) <= 0.25);
            }
            assert!(peak(&new.block()) > 0.05, "no engine to silence");
            new.alert(alert);
            old.alert(alert);
            let (with, without) = (new.block(), alone(&old));
            let engine: Vec<f32> = with.iter().zip(&without).map(|(a, b)| a - b).collect();
            assert!(peak(&engine[..960]) > 0. && peak(&with) <= 1.);
            assert_eq!(bits(&with[960..]), bits(&without[960..]));
            new.update(ON, FAST, true);
            assert_eq!(bits(&new.block()), bits(&alone(&old)));
        }
    }

    #[test]
    fn the_engine_returns_after_the_alert_and_stays_12_db_below() {
        let speaker = Speaker::new(0.4);
        speaker.alert(ONCE); // 10,000 samples: over in the third block
        let mut peaks = Vec::new();
        for _ in 0..14 {
            speaker.update(ON, FAST, true);
            peaks.push(peak(&speaker.block()));
        }
        assert!(peaks[..3].iter().all(|peak| *peak > 0.3), "{peaks:?}");
        assert!(peaks[8..].iter().all(|peak| (0.02..=0.1).contains(peak)));
        speaker.update(ON, Drive { gear: 0, ..FAST }, true); // the mode ends
        for _ in 0..6 {
            speaker.block();
        }
        assert!(speaker.idle() && peak(&speaker.block()) == 0.);
    }

    #[test]
    fn no_sound_or_another_speaker_keeps_the_comma_quiet() {
        for choice in [
            Choice { sound: 0, ..ON },
            Choice { output: 1, ..ON },
            Choice { output: 2, ..ON },
        ] {
            let speaker = Speaker::new(1.);
            for _ in 0..4 {
                let choice = Choice {
                    preview: if choice.output > 0 { 2 } else { 0 },
                    ..choice
                };
                assert!(!speaker.update(choice, FAST, false)); // the other one answers its own request
                assert_eq!(peak(&speaker.block()), 0.);
            }
            for _ in 0..4 {
                speaker.update(ON, FAST, false);
                speaker.block();
            }
            assert!(peak(&speaker.block()) > 0.05 && speaker.voice.lock().unwrap().active());
            for _ in 0..8 {
                speaker.update(choice, FAST, false); // changed while it plays
                speaker.block();
            }
            assert!(speaker.idle() && !speaker.voice.lock().unwrap().active());
        }
    }

    #[test]
    fn the_car_speaker_has_a_voice_of_its_own() {
        let to_car = Choice {
            output: 1,
            preview: 3,
            ..ON
        };
        let to_phone = Choice {
            output: 2,
            ..to_car
        };
        let mut voice = Voice::new(CAR);
        assert!(!voice.update(ON, Car::default()) && !voice.active()); // soundd's
        assert!(!voice.update(to_phone, Car::default()) && !voice.active()); // carrot-server's
        assert!(!voice.update(to_car, Car::default()) && voice.active());
        let mut heard = 0_f32;
        for _ in 0..160 {
            // 3 s: into the first pull
            let mut block = [0.; 896];
            voice.mix(&mut block, false, 1.);
            heard = heard.max(peak(&block));
        }
        assert!(heard > 0.5 && heard <= 1., "{heard}"); // as loud as music
        voice.give_up(); // the car went away
        assert!(voice.update(to_car, Car::default()));
        assert!(!voice.update(to_car, Car::default()));
        voice.mix(&mut [0.; 2048], false, 1.);
        assert!(!voice.update(to_car, Car::default()));
        voice.mix(&mut [0.; 896], false, 1.);
        assert!(!voice.active());
    }

    #[test]
    fn a_listen_request_plays_once_and_is_answered_once() {
        let speaker = Speaker::new(1.);
        let listen = Choice { preview: 3, ..ON };
        let mut answers = Vec::new();
        for block in 0..200 {
            if speaker.update(listen, Drive::default(), false) {
                answers.push(block);
            }
            speaker.block();
        }
        // 11 s of 85 ms blocks; the page's request stays set until the file is written.
        assert!(matches!(answers[..], [end] if (120..140).contains(&end)));
        assert!(speaker.idle());
        assert!(!speaker.update(ON, Drive::default(), false));
        assert!(!speaker.update(listen, Drive::default(), false)); // asked again
        speaker.block();
        assert!(peak(&speaker.block()) > 0.);
    }

    #[test]
    fn listening_ends_when_stopped_or_when_the_car_moves() {
        let listen = Choice { preview: 3, ..ON };
        for moves in [false, true] {
            let speaker = Speaker::new(1.);
            for _ in 0..12 {
                assert!(!speaker.update(listen, Drive::default(), false));
                speaker.block();
            }
            let next = if moves { listen } else { ON };
            assert_eq!(speaker.update(next, Drive::default(), moves), moves);
            let last = speaker.block();
            assert!(peak(&last[..900]) > 0. && peak(&last[960..]) == 0.);
            assert!(!speaker.update(next, Drive::default(), moves));
            assert_eq!(peak(&speaker.block()), 0.);
            assert!(speaker.idle());
        }
    }

    #[test]
    fn a_panic_in_the_voice_leaves_the_alerts_alone() {
        let speaker = Speaker::new(1.);
        let old = Speaker::new(1.);
        speaker.update(ON, FAST, true);
        speaker.block();
        let crashed = std::thread::scope(|scope| {
            let voice = &speaker.voice;
            let crash = move || {
                let _voice = voice.lock().unwrap();
                panic!("fixture");
            };
            scope.spawn(crash).join()
        });
        assert!(crashed.is_err() && speaker.voice.is_poisoned());
        speaker.alert(LOOP);
        old.alert(LOOP);
        for _ in 0..3 {
            assert_eq!(bits(&speaker.block()), bits(&alone(&old)));
        }
    }

    #[test]
    fn the_car_is_read_from_a_fresh_valid_car_state() {
        let message = |valid: bool, speed: f32, lever: GearShifter| {
            let mut message = capnp::message::Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(valid);
            let mut car = root.init_car_state();
            car.set_gear_shifter(lever);
            car.set_v_ego(speed);
            car.set_gas(0.4);
            car.set_virtual_gear(2);
            car.set_virtual_rpm(3100.);
            car.set_virtual_shift_range(1);
            capnp::serialize::write_message_to_words(&message)
        };
        let mut state = State::new(&["carState"], Options::default()).unwrap();
        let topic = |state: &State, now| car(state.topic("carState").unwrap(), now);
        assert_eq!(topic(&state, 1.), Car::default());
        let drives = GearShifter::Drive;
        state.update(1., &[message(true, 0.05, drives)]).unwrap();
        let drive = Drive {
            rpm: 3100.,
            load: 0.4,
            gear: 2,
            range: 1,
            free: false,
        };
        let still = Car {
            drive,
            moving: false,
        };
        assert_eq!(topic(&state, 1.01), still);
        assert_eq!(topic(&state, 1.6), Car::default()); // card stopped
        state.update(2., &[message(true, -0.2, drives)]).unwrap();
        assert!(topic(&state, 2.).moving);
        state.update(2.01, &[message(false, 9., drives)]).unwrap();
        assert_eq!(topic(&state, 2.01), Car::default());
        // The lever says whether the engine pulls something, not the gear.
        for (now, lever, free) in [
            (3., GearShifter::Park, true),
            (3.1, GearShifter::Neutral, true),
            (3.2, GearShifter::Reverse, false),
            (3.3, GearShifter::Drive, false),
        ] {
            state.update(now, &[message(true, 0., lever)]).unwrap();
            assert_eq!(topic(&state, now).drive.free, free);
        }
    }

    #[test]
    fn the_choice_and_the_answer_go_through_the_params() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        for (key, value) in [
            ("VirtualShiftSound", "4"),
            ("VirtualShiftOutput", "1"),
            ("CarAudioAddress", "AA:BB:CC:DD:EE:FF"),
            (PREVIEW, "6"),
        ] {
            params.put(key, value.as_bytes()).unwrap();
        }
        let choice = Choice {
            sound: 4,
            output: 1,
            preview: 6,
            tone: Tone::default(),
        };
        assert_eq!(Choice::read(&params), choice);
        params.remove("CarAudioAddress").unwrap(); // a restored backup has no car
        assert_eq!(Choice::read(&params).output, 0);
        for (stored, output) in [("2", 2), ("3", 0), ("x", 0)] {
            params.put("VirtualShiftOutput", stored.as_bytes()).unwrap();
            assert_eq!(Choice::read(&params).output, output, "{stored}");
        }
        end_preview(&params);
        let end = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while Choice::read(&params).preview != 0 {
            assert!(std::time::Instant::now() < end, "never written");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        for bad in ["", "x", "-1", "300"] {
            params.put("VirtualShiftSound", bad.as_bytes()).unwrap();
            assert!(Choice::read(&params).sound <= 1, "{bad}");
        }
    }
}
