//! Springbock NOO v8 lateral readout (`jetlink/noo_readout.py`): the driver's
//! right-turn calibration over the model's own curvature and Parallax's.
//! The coefficients are carrot's weights7.json and weights8.json.
use crate::{parallax, Error};
use std::collections::VecDeque;

const PX_WEIGHT: f64 = 0.23095250520733987;
const TEMPORAL: [f64; 3] = [
    0.48050146064319915,
    0.5469436517943339,
    -0.06951101132545222,
];
const RECOVERY: [f64; 5] = [
    0.9493300703876095,
    1.4046784858802928,
    0.022967464797489144,
    0.8572981610407735,
    -1.5345514021347118,
];
const RESIDUAL_OFF: [f64; 5] = [
    0.062048486725761985,
    0.04445369596024397,
    0.017594790765371803,
    0.0,
    -0.01873768150277667,
];
const RESIDUAL_ON: [f64; 5] = [
    0.0491752111624904,
    0.03063241013020555,
    0.018542801032327538,
    0.014780476044052405,
    -0.014454540186296907,
];
/// The right turn's slot in the maneuver command.
const RIGHT: usize = 10;

/// The camera frame a reply answers.
#[derive(Clone, Debug)]
pub struct Frame {
    pub id: u32,
    pub timestamp: u64,
    pub speed: f64,
    pub curvature: f64,
    /// The maneuver slot, when a map and one clear turn came with it.
    pub command: Option<usize>,
}
/// Curvatures to use instead of the model's own and Parallax's.
#[derive(Clone, Debug, PartialEq)]
pub struct Corrections {
    pub base: Option<f64>,
    pub steering: Option<f64>,
}

fn dot<const N: usize>(a: [f64; N], b: [f64; N]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}
/// `np.interp` of samples at 0, 1, 2, ...
fn at(values: &[f64], x: f64) -> f64 {
    let last = values.len() - 1;
    if x <= 0. {
        return values[0];
    }
    if x >= last as f64 {
        return values[last];
    }
    let i = x as usize;
    (values[i + 1] - values[i]) * (x - i as f64) + values[i]
}
/// NumPy's sum of nine contiguous values, so near ties pick the same delay.
fn sum9(v: [f64; 9]) -> f64 {
    ((v[0] + v[1]) + (v[2] + v[3])) + ((v[4] + v[5]) + (v[6] + v[7])) + v[8]
}

struct Readout {
    last: Option<(u32, u64)>,
    grace: u32,
    base: VecDeque<f64>,
    history: VecDeque<[f64; 2]>,
    delay: f64,
    peak: f64,
    phase: u8,
    yaw: f64,
    travel: f64,
    tail: f64,
    mix: f64,
    prev: Option<f64>,
    loss: f64,
}
impl Default for Readout {
    fn default() -> Self {
        Self {
            last: None,
            grace: 0,
            base: VecDeque::with_capacity(6),
            history: VecDeque::with_capacity(35),
            delay: 0.29,
            peak: 0.,
            phase: 0,
            yaw: 0.,
            travel: 0.,
            tail: 0.,
            mix: 0.,
            prev: None,
            loss: 0.,
        }
    }
}
fn push<T>(queue: &mut VecDeque<T>, value: T, limit: usize) {
    if queue.len() == limit {
        queue.pop_front();
    }
    queue.push_back(value);
}

impl Readout {
    /// Fits the steering delay to past requests alone, not the current one.
    fn estimate(&mut self, curvature: f64) {
        let n = self.history.len();
        if n < 22 {
            return;
        }
        let commands: Vec<f64> = self.history.iter().map(|pair| pair[0]).collect();
        let observed: Vec<f64> = self
            .history
            .iter()
            .map(|pair| pair[1])
            .chain([curvature])
            .collect();
        let recent = &observed[n - 8..];
        let highest = recent.iter().copied().fold(f64::MIN, f64::max);
        let lowest = recent.iter().copied().fold(f64::MAX, f64::min);
        if highest - lowest <= 0.002 || highest <= 0.002 {
            return;
        }
        let r = (-0.05f64 / 0.08).exp();
        let step = (0.17 + 0.005) - 0.17;
        let mut best = (f64::INFINITY, 0.);
        for i in 0..51 {
            let lag = 0.17 + f64::from(i) * step;
            let error = sum9(std::array::from_fn(|j| {
                let k = n - 9 + j;
                let sampled = at(&commands, k as f64 + 0.5 - (lag - 0.08) / 0.05);
                (observed[k + 1] - r * observed[k] - (1. - r) * sampled).powi(2)
            })) / 9.;
            if error < best.0 {
                best = (error, lag);
            }
        }
        self.delay += 0.47 * (best.1 - self.delay);
    }

    /// The curvature to steer and whether the turn readout is in use.
    fn select(&mut self, frame: &Frame, row: &[f32], parallax: Option<f64>) -> (f64, bool) {
        let (v, k) = (frame.speed, frame.curvature);
        if let Some((id, timestamp)) = self.last {
            let elapsed = i128::from(frame.timestamp) - i128::from(timestamp);
            if i64::from(frame.id) != i64::from(id) + 1
                || !(35_000_000..=65_000_000).contains(&elapsed)
            {
                *self = Self::default();
            }
        }
        self.last = Some((frame.id, frame.timestamp));
        let spread = f64::from(row[1563]).exp();
        let smooth = 0.11 + (0.22 / (0.25 - 0.15) * (spread.min(0.25) - 0.15)).max(0.);
        let raw = f64::from(row[2062]) / v.max(2.5).powi(2);
        let prev = match self.prev {
            None => raw,
            Some(prev) => prev + (1. - (-0.05 / smooth).exp()) * (raw - prev),
        };
        self.prev = Some(prev);
        let standard = parallax.unwrap_or(prev);
        let right = frame.command == Some(RIGHT);
        if frame.command.is_some() && !right || v <= 2.5 || k < -0.015 || self.travel > 88. {
            self.phase = 0;
            self.peak = 0.;
            self.yaw = 0.;
            self.travel = 0.;
            self.tail = 0.;
            self.mix = 0.;
        }
        if right && self.phase == 0 && v > 2.5 && k >= -0.015 {
            self.phase = 1;
        }
        // A turn can be under way before the distance cue expires.
        self.grace = if right {
            0
        } else {
            self.grace.saturating_add(1)
        };
        let continuing = self.peak >= 0.028
            || (self.grace <= 24 && self.peak >= 0.014 && k >= 0.010 && self.yaw >= 0.028);
        if self.phase != 0 && !right && !continuing {
            self.phase = 0;
            self.peak = 0.;
            self.yaw = 0.;
            self.travel = 0.;
        }
        let mut request = standard;
        if self.phase != 0 {
            self.estimate(k);
            self.peak = self.peak.max(k);
            self.yaw += k.max(0.) * v * 0.05;
            if self.peak > 0.028 {
                self.travel += v * 0.05;
            }
            if self.phase == 1 && self.peak > 0.035 && self.yaw > 0.75 && k < self.peak * 0.68 {
                self.phase = 2;
            }
            self.mix = (self.mix + 0.08).min(1.);
            if self.travel > 76. {
                self.mix = self.mix.min(((88. - self.travel) / 12.).max(0.));
            }
            let mut base = parallax.map_or(prev, |px| prev + PX_WEIGHT * (px - prev));
            // Only after a right turn has physically started; never from a
            // cancelled route. Fades with the observed yaw.
            if !right && self.peak >= 0.014 && self.yaw >= 0.028 {
                self.loss = (self.loss + 0.125).min(1.);
            } else {
                self.loss *= 0.81;
            }
            if self.loss > 0.001 && self.phase == 1 && prev > 0. {
                let gate =
                    ((0.99 - self.yaw) / 0.37).clamp(0., 1.) * ((k - 0.010) / 0.010).clamp(0., 1.);
                let features = [
                    prev * v * v,
                    k * v * v,
                    (prev - k) * v * v,
                    (standard - prev) * v * v,
                    prev * 30.,
                ];
                let weight = if parallax.is_some() {
                    RESIDUAL_ON
                } else {
                    RESIDUAL_OFF
                };
                let delta = dot(features, weight)
                    .max(0.)
                    .min((0.12 * prev * v * v).min(0.25));
                base += delta * self.loss * gate / v.powi(2);
            }
            push(&mut self.base, base, 6);
            let mut timed = base;
            if self.base.len() == 6 && self.base.iter().any(|&value| value > 0.0005) {
                let slope = [1usize, 3, 5].map(|j| (base - self.base[5 - j]) / (j as f64 * 0.05));
                let mut change = (self.delay - 0.29) * dot(TEMPORAL, slope);
                // A falling request while the car still curves right is not a
                // straight-line recovery: the unwind is not advanced.
                if self.peak > 0.035 && self.yaw > 0.75 && k > 0.012 && slope[1] < 0. {
                    change = change.max(0.);
                }
                let limit = 0.40 / v.powi(2);
                timed += change.clamp(-limit, limit);
            }
            if self.phase == 2 {
                timed += self.recover(row, v, k, timed);
            }
            request = standard + self.mix * (timed - standard);
        } else {
            self.loss = 0.;
            self.base.clear();
            self.delay = 0.29;
        }
        push(&mut self.history, [request, k], 35);
        (request, self.phase != 0)
    }

    /// Straightening out of the turn between the ego lane lines.
    fn recover(&mut self, row: &[f32], v: f64, k: f64, timed: f64) -> f64 {
        let (left, right) = (f64::from(row[66]), f64::from(row[132]));
        let width = right - left;
        let offset = 0.5 * (left + right);
        let ahead = 0.5 * f64::from(row[82] + row[148]);
        let heading = (ahead - offset) / 12.;
        let ok = (2.35..=4.5).contains(&width)
            && offset.abs() < 1.7
            && heading.abs() < 0.18
            && row[531].max(row[533]) > -2.2;
        let target = if ok {
            ((0.047 - k) / 0.032).clamp(0., 1.)
        } else {
            0.
        };
        self.tail += (target - self.tail).clamp(-0.12, 0.055);
        let candidate = dot(
            RECOVERY,
            [
                offset,
                heading * v,
                k * v * v,
                self.delay * heading * v,
                self.delay * k * v * v,
            ],
        ) / v.powi(2);
        let limit = 1.05 / v.powi(2);
        let mut delta = (candidate - timed).clamp(-limit, limit);
        // Keep the steering for the bend until it has nearly straightened.
        if delta < 0. && ahead > 0.25 {
            delta *= ((0.020 - k) / 0.010).clamp(0., 1.);
        }
        // Favor a positive forward lane offset at the end of a right turn.
        let preview = if ok {
            ((ahead - 0.40) / 0.7).clamp(0., 1.)
        } else {
            0.
        };
        let lift = ((k - 0.004) / 0.012).clamp(0., 1.);
        self.tail * (0.90 * delta + 0.17 * preview * lift / v.powi(2))
    }
}

/// One readout over the model's own curvature and one over Parallax's: a
/// missed or decel-only Parallax frame never enters the steering history.
#[derive(Default)]
pub struct Readouts {
    off: Readout,
    on: Readout,
}
impl Readouts {
    pub fn predict(
        &mut self,
        frame: Option<&Frame>,
        row: &[f32],
    ) -> Result<Option<Corrections>, Error> {
        let Some(frame) = frame else {
            *self = Self::default();
            return Ok(None);
        };
        if row.len() != parallax::REPLY {
            return Err(Error::Contract("NOO output"));
        }
        let steers = row[parallax::PREFIX] == 2.;
        let steering = steers.then(|| f64::from(row[parallax::PREFIX + 2]));
        let base = self.off.select(frame, row, None);
        let steering = self.on.select(frame, row, steering);
        if !base.0.is_finite() || !steering.0.is_finite() {
            return Err(Error::Contract("NOO readout is not finite"));
        }
        let used = |(curvature, active): (f64, bool)| active.then_some(curvature);
        Ok(Some(Corrections {
            base: used(base),
            // apply_readout asks for a steering answer too.
            steering: used(steering).filter(|_| steers),
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::Value;

    /// Right turns answered by carrot's noo_readout.py: frame, timestamp,
    /// speed, curvature, maneuver, the eight row values it reads, Parallax's
    /// curvature, then both readouts' request and use.
    #[test]
    fn readouts_match_the_python_calibration() {
        const READ: [usize; 8] = [66, 82, 132, 148, 531, 533, 1563, 2062];
        let mut readouts = Readouts::default();
        let mut used = 0;
        for line in include_str!("../data/noo_readout_cases.jsonl").lines() {
            let case: Value = serde_json::from_str(line).unwrap();
            let number = |i: usize| case[i].as_f64().unwrap();
            let frame = Frame {
                id: case[0].as_u64().unwrap() as u32,
                timestamp: case[1].as_u64().unwrap(),
                speed: number(2),
                curvature: number(3),
                command: case[4].as_u64().map(|slot| slot as usize),
            };
            let mut row = vec![0.; parallax::REPLY];
            for (at, value) in READ.into_iter().zip(case[5].as_array().unwrap()) {
                row[at] = value.as_f64().unwrap() as f32;
            }
            if let Some(curvature) = case[6].as_f64() {
                row[parallax::PREFIX] = 2.;
                row[parallax::PREFIX + 2] = curvature as f32;
            }
            let actual = readouts.predict(Some(&frame), &row).unwrap().unwrap();
            let expected = |value: usize, active: usize| {
                (case[active] == true).then(|| case[value].as_f64().unwrap())
            };
            let steering = expected(9, 10).filter(|_| case[6].is_number());
            for (actual, expected) in [(actual.base, expected(7, 8)), (actual.steering, steering)] {
                assert_eq!(actual.is_some(), expected.is_some(), "{line}");
                if let (Some(actual), Some(expected)) = (actual, expected) {
                    used += 1;
                    assert!(
                        (actual - expected).abs() < 1e-11,
                        "{actual} {expected} {line}"
                    );
                }
            }
        }
        assert!(used > 100);
        assert!(readouts.predict(None, &[]).unwrap().is_none());
        assert!(readouts.on.last.is_none());
    }
}
