//! The listen button: start, first gear, two upshifts, lift-off, one downshift.
use crate::{Drive, Engine, Tone, RATE};

/// Seconds, gear, engine speed at the start and end of the stretch, pedal.
const RUN: &[(f32, u8, f32, f32, f32)] = &[
    (1.3, 1, 800., 800., 0.),
    (1.7, 1, 1500., 6300., 0.85),
    (2.2, 2, 3835., 6300., 0.95),
    (2.2, 3, 4328., 5800., 0.95),
    (1.7, 3, 5800., 4250., 0.),
    (1.4, 2, 6190., 4300., 0.),
];
/// The needle leaves the old speed this long after a shift and takes `GLIDE`.
const WAIT: f32 = 0.2;
const GLIDE: f32 = 0.17;
/// The voice is faded out by then.
const TAIL: f32 = 0.45;

pub struct Demo {
    engine: Engine,
    time: f32,
}

impl Demo {
    pub fn new(id: u8) -> Self {
        Self {
            engine: Engine::new(id),
            time: 0.,
        }
    }

    pub fn tone(&mut self, tone: Tone) {
        self.engine.tone(tone);
    }

    fn drive(&self) -> Option<Drive> {
        let mut t = self.time;
        let mut before = 800.;
        let mut gear_before = 1;
        for &(seconds, gear, from, to, load) in RUN {
            if t < seconds {
                let mut rpm = from + (to - from) * t / seconds;
                if gear != gear_before {
                    let k = ((t - WAIT) / GLIDE).clamp(0., 1.);
                    rpm = before + (rpm - before) * k;
                }
                // Nobody floors it in no time.
                let load = if gear == 1 {
                    load * (t / 0.4).min(1.)
                } else {
                    load
                };
                return Some(Drive {
                    rpm,
                    load,
                    gear,
                    range: 2,
                    free: false,
                });
            }
            t -= seconds;
            (before, gear_before) = (to, gear);
        }
        (t < TAIL).then_some(Drive {
            rpm: before,
            load: 0.,
            gear: 0,
            range: 2,
            free: false,
        })
    }

    /// Fills `out`; false when the run is over (the rest of `out` is silent).
    pub fn render(&mut self, out: &mut [f32], small_speaker: bool) -> bool {
        for part in out.chunks_mut(RATE as usize / 100) {
            let Some(drive) = self.drive() else {
                part.fill(0.);
                continue;
            };
            self.engine.set(drive);
            self.engine.render(part, small_speaker);
            self.time += part.len() as f32 / RATE as f32;
        }
        self.drive().is_some()
    }
}
