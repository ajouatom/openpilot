//! Parallax V4 microphone features. Keep at most two seconds of PCM in
//! memory and reuse the overlapping 10 ms hops between camera frames.
use crate::math::{add_scaled, dot, silu, softmax, Error, Linear, Weights};
use rustfft::{num_complex::Complex, Fft, FftPlanner};
use std::{collections::VecDeque, sync::Arc};

const WIN: usize = 400;
const HOP: usize = 160;
const NFFT: usize = 512;
const STEPS: usize = 16;
const FRAMES: usize = STEPS * 10;
const NEED: usize = WIN + (FRAMES - 1) * HOP;
const KEEP: usize = 32000;
const MS: u64 = 1_000_000;

pub struct Features {
    mel: [[f32; 128]; STEPS],
    valid: [bool; STEPS],
}
impl Features {
    #[must_use]
    pub fn mel(&self) -> &[[f32; 128]; STEPS] {
        &self.mel
    }
    #[must_use]
    pub fn valid(&self) -> &[bool; STEPS] {
        &self.valid
    }
}

#[derive(Default)]
struct Alerts {
    current: u16,
    since: u64,
    done: VecDeque<(u64, u64)>,
}
impl Alerts {
    fn interval(&self, now: u64) -> Option<(u64, u64)> {
        let (ms, once) = match self.current {
            1..=3 | 9 => (1000, true),
            4 | 5 | 11 => (536, false),
            6 => (750, true),
            7 | 8 => (750, false),
            _ => return None,
        };
        let end = self.since.saturating_add(ms * MS);
        Some((
            self.since.saturating_sub(100 * MS),
            (if once { end } else { end.max(now) }).saturating_add(400 * MS),
        ))
    }
    fn update(&mut self, t: u64, sound: u16) {
        if self.current == sound {
            return;
        }
        if let Some(range) = self.interval(t) {
            self.done.push_back(range);
            if self.done.len() > 8 {
                self.done.pop_front();
            }
        }
        self.current = sound;
        self.since = t;
    }
}
#[derive(Default)]
struct History {
    pcm: VecDeque<i16>,
    last: Option<u64>,
    added: usize,
    frames: VecDeque<[f64; 64]>,
}
pub struct Buffer {
    fft: Arc<dyn Fft<f64>>,
    window: [f64; WIN],
    filters: [Vec<(usize, f64)>; 64],
    alerts: Alerts,
    history: History,
}
impl Default for Buffer {
    fn default() -> Self {
        let mel = |hz: f64| (1. + hz / 700.).log10();
        let hz = |i: usize| {
            700. * (10f64.powf(mel(50.) + (mel(8000.) - mel(50.)) * i as f64 / 65.) - 1.)
        };
        let filters = std::array::from_fn(|i| {
            let (lo, c, hi) = (hz(i), hz(i + 1), hz(i + 2));
            (0..=NFFT / 2)
                .filter_map(|bin| {
                    let f = bin as f64 * 16000. / NFFT as f64;
                    let w = ((f - lo) / (c - lo)).min((hi - f) / (hi - c));
                    (w > 0.).then_some((bin, w))
                })
                .collect()
        });
        Self {
            fft: FftPlanner::new().plan_fft_forward(NFFT),
            window: std::array::from_fn(|i| {
                0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / (WIN - 1) as f64).cos()
            }),
            filters,
            alerts: Alerts::default(),
            history: History::default(),
        }
    }
}

impl Buffer {
    pub fn reset(&mut self) {
        self.history = History::default();
    }
    pub fn alert(&mut self, t: u64, sound: u16) {
        self.alerts.update(t, sound);
    }
    pub fn push(&mut self, t: u64, bytes: &[u8]) {
        if bytes.is_empty() || bytes.len() % 2 != 0 || bytes.len() > 2 * KEEP {
            self.reset();
            return;
        }
        if self
            .history
            .last
            .is_some_and(|last| t < last || t - last > 100 * MS)
        {
            self.reset();
        }
        let h = &mut self.history;
        let n = bytes.len() / 2;
        h.last = Some(t);
        h.added = h.added.saturating_add(n);
        h.pcm.extend(
            bytes
                .chunks_exact(2)
                .map(|v| i16::from_le_bytes([v[0], v[1]])),
        );
        h.pcm.drain(..h.pcm.len().saturating_sub(KEEP));
    }

    pub fn features(&mut self, now: u64) -> Option<Features> {
        let h = &mut self.history;
        let last = h.last?;
        if now.checked_sub(last)? > 150 * MS || h.pcm.len() < WIN {
            return None;
        }
        let count = FRAMES.min(1 + (h.pcm.len() - WIN) / HOP);
        let keep = if h.added % HOP == 0 {
            count.saturating_sub(h.added / HOP).min(h.frames.len())
        } else {
            0
        };
        h.frames.drain(..h.frames.len() - keep);
        h.added = 0;
        let mut buf = [Complex::<f64>::default(); NFFT];
        for back in (0..count - keep).rev() {
            let start = h.pcm.len() - WIN - back * HOP;
            for (i, v) in buf.iter_mut().enumerate().take(WIN) {
                *v = Complex::new(f64::from(h.pcm[start + i]) * self.window[i] / 32768., 0.);
            }
            buf[WIN..].fill(Complex::default());
            self.fft.process(&mut buf);
            let power: [f64; 257] = std::array::from_fn(|i| buf[i].norm_sqr());
            h.frames.push_back(std::array::from_fn(|i| {
                (1e-9
                    + self.filters[i]
                        .iter()
                        .map(|&(j, w)| power[j] * w)
                        .sum::<f64>())
                .ln()
            }));
        }
        if h.pcm.len() < NEED {
            return None;
        }
        let valid = std::array::from_fn(|i| {
            let hi = last.saturating_sub((STEPS - i - 1) as u64 * 100 * MS);
            let lo = hi.saturating_sub(125 * MS);
            !self
                .alerts
                .done
                .iter()
                .copied()
                .chain(self.alerts.interval(now))
                .any(|(start, end)| start < hi && end > lo)
        });
        if !valid.iter().any(|x| *x) {
            return None;
        }
        let mut mel = [[0.; 128]; STEPS];
        for (i, row) in mel.iter_mut().enumerate() {
            for b in 0..64 {
                let cells = (0..10).map(|j| h.frames[10 * i + j][b]);
                row[b] = (cells.clone().sum::<f64>() / 10.) as f32;
                row[64 + b] = cells.fold(f64::NEG_INFINITY, f64::max) as f32;
            }
        }
        Some(Features { mel, valid })
    }
}

/// audio.read, single ensemble member. The extra softmax entry represents
/// silence. Mask positions only after convolution, as during training.
pub(crate) struct Reader {
    mean: [f32; 128],
    sd: [f32; 128],
    embed: Linear,
    kernel: Vec<f32>,
    bias: [f32; 32],
    position: Vec<f32>,
    key: Linear,
    value: Linear,
    out: Linear,
}
impl Reader {
    pub fn load(w: &Weights) -> Result<Self, Error> {
        Ok(Self {
            mean: w.fixed("audio.mu")?,
            sd: w.fixed("audio.sd")?,
            embed: w.linear("audio.embed")?,
            kernel: w.values("audio.conv.weight")?,
            bias: w.fixed("audio.conv.bias")?,
            position: w.values("audio.position")?,
            key: w.linear("audio.key")?,
            value: w.linear("audio.value")?,
            out: w.linear("audio.out")?,
        })
    }
    pub fn read(&self, ask: &[f32], input: &Features) -> Vec<f32> {
        let mut z = [[0.; 32]; STEPS + 2];
        for (row, mel) in z[1..].iter_mut().zip(&input.mel) {
            let x: [f32; 128] = std::array::from_fn(|i| (mel[i] - self.mean[i]) / self.sd[i]);
            row.copy_from_slice(&self.embed.silu(&x));
        }
        let mut score = [0.; STEPS + 1];
        let mut values = [[0.; 24]; STEPS];
        for i in 0..STEPS {
            if !input.valid[i] {
                score[i] = f32::NEG_INFINITY;
                continue;
            }
            let mut y = self.bias;
            for (v, filter) in y.iter_mut().zip(self.kernel.chunks_exact(96)) {
                for (j, w) in filter.chunks_exact(3).enumerate() {
                    *v += z[i][j] * w[0] + z[i + 1][j] * w[1] + z[i + 2][j] * w[2];
                }
            }
            silu(&mut y);
            add_scaled(&mut y, 1., &z[i + 1]);
            add_scaled(&mut y, 1., &self.position[i * 32..][..32]);
            score[i] = dot(ask, &self.key.apply(&y)) / (ask.len() as f32).sqrt();
            values[i].copy_from_slice(&self.value.apply(&y));
        }
        softmax(&mut score);
        let mut value = [0.; 24];
        for (w, row) in score.iter().zip(values) {
            add_scaled(&mut value, *w, &row);
        }
        self.out.apply(&value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cached_samples_match_audio_py_and_discard_stale_or_masked_input() {
        let mut audio = Buffer::default();
        let mut time = 1_000_000_000;
        for i in 0..35 {
            let bytes: Vec<u8> = (i * 800..(i + 1) * 800)
                .flat_map(|n| (((n * 71) % 8192 - 4096) as i16).to_le_bytes())
                .collect();
            time += 50 * MS;
            audio.push(time, &bytes);
            assert_eq!(audio.features(time).is_some(), i >= 32);
        }
        let f = audio.features(time).unwrap();
        for (i, value) in [(0, 1.6782511), (30, -0.7372734), (80, 0.83805615)] {
            assert!((f.mel[0][i] - value).abs() < 1e-5);
        }
        let read = Reader::load(&Weights::embedded().unwrap()).unwrap();
        let out = read.read(&[1.; 32], &f);
        // V4.2.6's training left the microphone's reading about 1e-24, so
        // compare to audio.py relatively.
        for (v, w) in out.iter().step_by(13).zip([
            1.4166724e-25,
            1.6598136e-24,
            -1.2489279e-24,
            -6.776892e-25,
            8.5306393e-25,
            -6.7294795e-25,
            2.6850355e-25,
            6.2281007e-25,
        ]) {
            assert!((v - w).abs() <= 1e-4 * w.abs(), "{v} {w}");
        }
        assert!(audio.features(time + 151 * MS).is_none());
        audio.alert(time - 1600 * MS, 4);
        assert!(audio.features(time).is_none());
        audio.push(time + 101 * MS, &[0; 1600]);
        assert!(audio.features(time + 101 * MS).is_none());
    }
}
