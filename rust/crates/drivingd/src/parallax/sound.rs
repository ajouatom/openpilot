//! Microphone input for the Jetson policy (`parallax/audio.py`): the last
//! 1.6 s of rawAudioData as 16 log-mel steps, without the steps in which
//! openpilot's own alert sound plays. No samples leave the comma.
use crate::Error;
use openpilot_jetlink::parallax::{MELS, STEPS};
use openpilot_pocketfft::{Complex, Transform};
use std::collections::VecDeque;

const RATE: f64 = 16000.;
const NFFT: usize = 512;
const WIN: usize = 400;
const HOP: usize = 160;
const PER: usize = 10;
const NMEL: usize = MELS / 2;
const FRAMES: usize = STEPS * PER;
const NEED: usize = WIN + HOP * (FRAMES - 1);
const KEEP: usize = 32000;
const STALE_NS: u64 = 150_000_000;
const GAP_NS: u64 = 100_000_000;
const LAG: [f64; 2] = [-0.10e9, 0.40e9];

pub type Mel = [[f32; MELS]; STEPS];

/// AudibleAlert raw value: sound length in ns, and whether it plays once
/// (a looped sound plays while the alert stays).
fn sound(alert: u16) -> Option<(f64, bool)> {
    Some(match alert {
        1..=3 | 9 => (1.0e9, true),
        4 | 5 | 11 => (0.536e9, false),
        6 => (0.75e9, true),
        7 | 8 => (0.75e9, false),
        _ => return None,
    })
}

#[derive(Default)]
struct Alerts {
    value: u16,
    onset: u64,
    done: VecDeque<[f64; 2]>,
}
impl Alerts {
    fn interval(&self, now: u64) -> Option<[f64; 2]> {
        let (length, once) = sound(self.value)?;
        let onset = self.onset as f64;
        let end = if once {
            onset + length
        } else {
            (now as f64).max(onset + length)
        };
        Some([onset + LAG[0], end + LAG[1]])
    }
    fn update(&mut self, now: u64, alert: u16) {
        if alert == self.value {
            return;
        }
        if let Some(interval) = self.interval(now) {
            if self.done.len() == 8 {
                self.done.pop_front();
            }
            self.done.push_back(interval);
        }
        (self.value, self.onset) = (alert, now);
    }
    fn overlap(&self, now: u64, low: f64, high: f64) -> bool {
        self.done
            .iter()
            .copied()
            .chain(self.interval(now))
            .any(|[start, end]| start < high && end > low)
    }
}

struct Spectrum {
    kernel: Transform,
    window: [f64; WIN],
    /// Per mel band: its first FFT bin and triangular weights.
    bank: Vec<(usize, Vec<f64>)>,
}
impl Spectrum {
    fn new() -> Result<Self, Error> {
        let mel = |f: f64| 2595. * (1. + f / 700.).log10();
        let (low, high) = (mel(50.), mel(8000.));
        let step = (high - low) / (NMEL + 1) as f64;
        let points: Vec<f64> = (0..NMEL + 2)
            .map(|i| 700. * (10f64.powf((low + i as f64 * step) / 2595.) - 1.))
            .collect();
        let bank = points
            .windows(3)
            .map(|edge| {
                let weight = |bin: usize| {
                    let f = bin as f64 * RATE / NFFT as f64;
                    ((f - edge[0]) / (edge[1] - edge[0]))
                        .min((edge[2] - f) / (edge[2] - edge[1]))
                        .max(0.)
                };
                let bins = 0..NFFT / 2 + 1;
                let first = bins.clone().find(|&bin| weight(bin) > 0.).unwrap_or(0);
                (
                    first,
                    bins.skip(first)
                        .map(weight)
                        .take_while(|&w| w > 0.)
                        .collect(),
                )
            })
            .collect();
        Ok(Self {
            kernel: Transform::new(NFFT).map_err(|_| Error::Contract("sound transform"))?,
            window: std::array::from_fn(|i| {
                0.5 - 0.5 * (2. * std::f64::consts::PI * i as f64 / (WIN - 1) as f64).cos()
            }),
            bank,
        })
    }
    fn mel(&mut self, samples: &[i16]) -> Result<[f64; NMEL], Error> {
        let mut data = vec![Complex::default(); NFFT];
        for ((slot, &sample), window) in data.iter_mut().zip(samples).zip(&self.window) {
            slot.re = f64::from(sample) / 32768. * window;
        }
        self.kernel
            .execute(&mut data, 1., true)
            .map_err(|_| Error::Contract("sound transform"))?;
        Ok(std::array::from_fn(|band| {
            let (first, weights) = &self.bank[band];
            let power: f64 = weights
                .iter()
                .zip(&data[*first..])
                .map(|(weight, value)| weight * (value.re * value.re + value.im * value.im))
                .sum();
            (power + 1e-9).ln()
        }))
    }
}

pub struct Sound {
    alerts: Alerts,
    spectrum: Spectrum,
    pcm: VecDeque<i16>,
    /// Message time and samples of the messages in the buffer, oldest first.
    times: VecDeque<(u64, usize)>,
    total: u64,
    /// Log-mel of consecutive hops up to sample `frame_end`, newest last.
    frames: VecDeque<[f64; NMEL]>,
    frame_end: u64,
}
impl Sound {
    pub fn new() -> Result<Self, Error> {
        Ok(Self {
            alerts: Alerts::default(),
            spectrum: Spectrum::new()?,
            pcm: VecDeque::with_capacity(KEEP),
            times: VecDeque::new(),
            total: 0,
            frames: VecDeque::with_capacity(FRAMES),
            frame_end: 0,
        })
    }
    /// Forget the sound, not the alerts. Features return after 1.6 s.
    pub fn reset(&mut self) {
        self.pcm.clear();
        self.times.clear();
        self.total = 0;
        self.frames.clear();
        self.frame_end = 0;
    }
    pub fn alert(&mut self, at_ns: u64, alert: u16) {
        self.alerts.update(at_ns, alert);
    }
    pub fn audio(&mut self, at_ns: u64, data: &[u8]) -> Result<(), Error> {
        if !data.len().is_multiple_of(2) {
            return Err(Error::Contract("odd byte count in rawAudioData"));
        }
        if self.times.back().is_some_and(|&(last, _)| at_ns < last) {
            self.reset();
        }
        self.pcm.extend(
            data.chunks_exact(2)
                .map(|pair| i16::from_le_bytes([pair[0], pair[1]])),
        );
        let samples = data.len() / 2;
        self.pcm.drain(..self.pcm.len().saturating_sub(KEEP));
        self.total += samples as u64;
        self.times.push_back((at_ns, samples));
        while self.times.iter().skip(1).map(|&(_, n)| n).sum::<usize>() >= KEEP {
            self.times.pop_front();
        }
        Ok(())
    }
    /// Adds only the hops that arrived; a partial hop moves every window, so
    /// everything is computed again.
    fn update_frames(&mut self) -> Result<(), Error> {
        let count = match self.pcm.len().checked_sub(WIN) {
            Some(rest) => (1 + rest / HOP).min(FRAMES),
            None => return Ok(()),
        };
        let arrived = self.total - self.frame_end;
        if arrived == 0 {
            return Ok(());
        }
        let hops = usize::try_from(arrived / HOP as u64).unwrap_or(FRAMES);
        let keep = if arrived.is_multiple_of(HOP as u64) {
            self.frames.len().min(count.saturating_sub(hops))
        } else {
            0
        };
        self.frames.drain(..self.frames.len() - keep);
        let new = count - keep;
        let start = self.pcm.len() - (WIN + (new - 1) * HOP);
        let tail: Vec<i16> = self.pcm.range(start..).copied().collect();
        for window in tail.windows(WIN).step_by(HOP) {
            let frame = self.spectrum.mel(window)?;
            self.frames.push_back(frame);
        }
        self.frame_end = self.total;
        Ok(())
    }
    /// The 16 steps and which hold no alert sound of our own. None hold
    /// anything when the sound is stale, has a gap or is under 1.6 s long.
    pub fn features(&mut self, now_ns: u64) -> Result<(Box<Mel>, [bool; STEPS]), Error> {
        let mut mel = Box::new([[0.; MELS]; STEPS]);
        let nothing = [false; STEPS];
        let Some(&(last, _)) = self.times.back() else {
            return Ok((mel, nothing));
        };
        if now_ns.saturating_sub(last) > STALE_NS {
            return Ok((mel, nothing));
        }
        self.update_frames()?;
        let (mut got, mut first) = (0, self.times.len());
        while first > 0 && got < NEED {
            first -= 1;
            got += self.times[first].1;
        }
        if got < NEED {
            return Ok((mel, nothing));
        }
        if (first + 1..self.times.len()).any(|i| self.times[i].0 - self.times[i - 1].0 > GAP_NS) {
            return Ok((mel, nothing));
        }
        if self.frames.len() != FRAMES {
            return Err(Error::Contract("sound frames"));
        }
        for (step, row) in mel.iter_mut().enumerate() {
            for band in 0..NMEL {
                let values = || {
                    self.frames
                        .range(step * PER..(step + 1) * PER)
                        .map(|f| f[band])
                };
                row[band] = (values().sum::<f64>() / PER as f64) as f32;
                row[NMEL + band] = values().fold(f64::MIN, f64::max) as f32;
            }
        }
        if !mel.iter().flatten().all(|value| value.is_finite()) {
            return Err(Error::Contract("nonfinite sound features"));
        }
        let heard = std::array::from_fn(|step| {
            let high = last as f64 - (STEPS - 1 - step) as f64 * 0.1e9;
            let low = high - 0.1e9 - WIN as f64 / RATE * 1e9;
            !self.alerts.overlap(now_ns, low, high)
        });
        Ok((mel, heard))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    /// The same noise on both ends: a fixed linear congruential sequence.
    struct Noise(u32);
    impl Noise {
        fn bytes(&mut self, samples: usize) -> Vec<u8> {
            (0..samples)
                .flat_map(|_| {
                    self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    ((self.0 >> 18) as i16 - 8192).to_le_bytes()
                })
                .collect()
        }
    }
    fn fill(sound: &mut Sound, mut at: u64, messages: usize) -> u64 {
        let mut noise = Noise(at as u32);
        for _ in 0..messages {
            at += 50 * MS;
            sound.audio(at, &noise.bytes(800)).unwrap();
        }
        at
    }
    fn heard(sound: &mut Sound, at: u64) -> [bool; STEPS] {
        sound.features(at).unwrap().1
    }

    #[test]
    fn features_need_a_full_fresh_window_without_gaps() {
        let mut sound = Sound::new().unwrap();
        assert_eq!(heard(&mut sound, 1_000 * MS), [false; STEPS]);
        let at = fill(&mut sound, 0, NEED / 800);
        assert_eq!(heard(&mut sound, at), [false; STEPS]);
        let at = fill(&mut sound, at, 2);
        assert_eq!(heard(&mut sound, at), [true; STEPS]);
        assert_eq!(heard(&mut sound, at + 200 * MS), [false; STEPS]);
        let at = fill(&mut sound, at + 150 * MS, 20);
        assert_eq!(heard(&mut sound, at), [false; STEPS]);
        assert!(sound.audio(at + MS, &[1, 2, 3]).is_err());
        // An earlier clock starts over.
        let at = fill(&mut sound, 0, 40);
        assert_eq!(heard(&mut sound, at), [true; STEPS]);
    }

    #[test]
    fn hops_added_one_message_at_a_time_equal_a_full_window() {
        let mut sound = Sound::new().unwrap();
        let mut noise = Noise(142);
        let (mut at, mut all) = (0, Vec::new());
        for samples in [
            vec![800; 40],
            vec![0, 1600, 7, 153, 801, 799, 160, 32000, 800],
        ]
        .concat()
        {
            at += 50 * MS;
            let bytes = noise.bytes(samples);
            sound.audio(at, &bytes).unwrap();
            all.extend(bytes);
            let (mel, ok) = sound.features(at).unwrap();
            if all.len() / 2 < NEED {
                assert_eq!(ok, [false; STEPS]);
                continue;
            }
            let mut fresh = Sound::new().unwrap();
            fresh.audio(at, &all[all.len() - 2 * NEED..]).unwrap();
            assert_eq!(fresh.features(at).unwrap().0, mel);
        }
    }

    #[test]
    fn the_steps_of_our_own_alert_are_left_out() {
        let mut sound = Sound::new().unwrap();
        sound.alert(0, 0);
        let at = fill(&mut sound, 0, 40);
        sound.alert(at - 500 * MS, 2);
        let ok = heard(&mut sound, at);
        assert!(ok[0] && !ok[STEPS - 1]);
        // A one-shot sound stays masked for its length after the alert ends.
        sound.alert(at + 20 * MS, 0);
        assert!(!heard(&mut sound, at + 20 * MS)[STEPS - 1]);
    }

    /// `fixtures/sound.json` comes from carrot's audio.py on the same noise.
    #[test]
    fn log_mel_steps_match_the_python_features() {
        let expected: Vec<Vec<f32>> =
            serde_json::from_slice(include_bytes!("fixtures/sound.json")).unwrap();
        let mut sound = Sound::new().unwrap();
        let at = fill(&mut sound, 0, 40);
        let (mel, _) = sound.features(at).unwrap();
        for (row, expected) in mel.iter().step_by(5).zip(expected) {
            for (value, expected) in row.iter().zip(expected) {
                assert!((value - expected).abs() < 2e-5, "{value} {expected}");
            }
        }
    }
}
