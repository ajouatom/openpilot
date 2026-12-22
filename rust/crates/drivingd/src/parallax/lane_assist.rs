//! Highway lane centering for the Parallax steering candidate
//! (`modeld/lane_assist.py`): a small bounded curvature toward the lane
//! center, faded in and out. Signs: y and curvature are positive to the right.
use openpilot_modeld::{geometry::DISTANCE, prediction::DrivingPrediction};

const DT: f64 = 0.05;
const MIN_SPEED: f64 = 20.;
const FULL_SPEED: f64 = 22.;
const MIN_PROB: f64 = 0.5;
const FULL_PROB: f64 = 0.7;
const WIDTH: std::ops::RangeInclusive<f64> = 2.8..=4.5;
const MAX_OFFSET: f64 = 1.5;
/// Lane line points nearer than this give the lane center fit.
const FIT_DISTANCE: f64 = 61.;
const LOOK_AHEAD_S: f64 = 2.5;
/// m/s^2 of lateral acceleration per m of error, and its bound.
const GAIN: f64 = 0.3;
const MAX_LAT_ACCEL: f64 = 0.3;
const BLINKER_HOLD_S: f64 = 3.;
const FADE_IN_S: f64 = 2.;
const FADE_OUT_S: f64 = 0.5;
const FILTER_S: f64 = 0.2;

/// Offset and slope at the car of the quadratic least-squares fit.
fn fit(x: &[f64], y: &[f64]) -> (f64, f64) {
    // Gram-Schmidt on 1, s, s^2 with s = x / scale.
    let scale = x.last().copied().unwrap_or(1.);
    let mut basis: Vec<(Vec<f64>, [f64; 3])> = Vec::with_capacity(3);
    let mut value = [0.; 3];
    for power in 0..3 {
        let mut column: Vec<f64> = x.iter().map(|x| (x / scale).powi(power)).collect();
        let mut terms = [0.; 3];
        terms[power as usize] = 1.;
        for (other, other_terms) in &basis {
            let along: f64 = column.iter().zip(other).map(|(a, b)| a * b).sum();
            column
                .iter_mut()
                .zip(other)
                .for_each(|(a, b)| *a -= along * b);
            terms
                .iter_mut()
                .zip(other_terms)
                .for_each(|(a, b)| *a -= along * b);
        }
        let norm = column.iter().map(|a| a * a).sum::<f64>().sqrt();
        column.iter_mut().for_each(|a| *a /= norm);
        terms.iter_mut().for_each(|a| *a /= norm);
        let along: f64 = column.iter().zip(y).map(|(a, b)| a * b).sum();
        value
            .iter_mut()
            .zip(terms)
            .for_each(|(sum, term)| *sum += along * term);
        basis.push((column, terms));
    }
    (value[0], value[1] / scale)
}

fn ramp(x: f64, from: f64, to: f64) -> f64 {
    ((x - from) / (to - from)).clamp(0., 1.)
}

pub struct Sample<'a> {
    pub frame: u32,
    pub speed: f64,
    pub blinker: bool,
    /// Parallax steering is admitted, lateral control is on and fresh, and
    /// neither the driver nor a lane change is steering.
    pub allowed: bool,
    pub prediction: &'a DrivingPrediction,
    /// ParallaxLaneAssist.
    pub enabled: bool,
}

pub struct LaneAssist {
    weight: f64,
    correction: f64,
    blinker_s: f64,
    frame: Option<u32>,
}
impl Default for LaneAssist {
    fn default() -> Self {
        Self {
            weight: 0.,
            correction: 0.,
            blinker_s: BLINKER_HOLD_S,
            frame: None,
        }
    }
}
impl LaneAssist {
    fn reset(&mut self) {
        self.weight = 0.;
        self.correction = 0.;
    }
    /// Curvature to add to the Parallax steering candidate.
    pub fn update(&mut self, input: &Sample<'_>) -> f64 {
        if self
            .frame
            .is_some_and(|last| i64::from(input.frame) != i64::from(last) + 1)
        {
            self.reset();
            self.blinker_s = 0.;
        }
        self.frame = Some(input.frame);
        if input.blinker {
            self.blinker_s = 0.;
        }
        let line = |base: usize| -> [f32; 33] {
            std::array::from_fn(|i| input.prediction.lanes.mean[base + 2 * i])
        };
        let (left, right) = (line(66), line(132));
        let probs = [input.prediction.lane_prob[3], input.prediction.lane_prob[5]];
        if !input.allowed
            || !left
                .iter()
                .chain(&right)
                .chain(&probs)
                .all(|v| v.is_finite())
        {
            self.reset();
            return 0.;
        }
        let prob = f64::from(probs[0].max(probs[1]));
        self.step(
            input.speed,
            &left,
            &right,
            prob,
            input.blinker,
            input.enabled,
        )
    }
    fn step(
        &mut self,
        speed: f64,
        left: &[f32; 33],
        right: &[f32; 33],
        prob: f64,
        blinker: bool,
        enabled: bool,
    ) -> f64 {
        self.blinker_s = if blinker { 0. } else { self.blinker_s + DT };
        let mut target = 0.;
        if enabled && speed > MIN_SPEED && self.blinker_s >= BLINKER_HOLD_S {
            let near = DISTANCE.iter().take_while(|&&x| x <= FIT_DISTANCE).count();
            let pairs = || left[..near].iter().zip(&right[..near]);
            let center: Vec<f64> = pairs().map(|(l, r)| f64::from((l + r) / 2.)).collect();
            let mut widths: Vec<f32> = pairs().map(|(l, r)| r - l).collect();
            widths.sort_by(f32::total_cmp);
            let width = f64::from(widths[near / 2]);
            let (offset, slope) = fit(&DISTANCE[..near], &center);
            let error = offset + slope * speed * LOOK_AHEAD_S;
            if error.is_finite()
                && offset.abs() <= MAX_OFFSET
                && WIDTH.contains(&width)
                && prob > MIN_PROB
            {
                target = ramp(speed, MIN_SPEED, FULL_SPEED) * ramp(prob, MIN_PROB, FULL_PROB);
                let accel = (GAIN * error).clamp(-MAX_LAT_ACCEL, MAX_LAT_ACCEL);
                self.correction += (accel - self.correction) * DT / (FILTER_S + DT);
            }
        }
        let step = DT
            / if target > self.weight {
                FADE_IN_S
            } else {
                FADE_OUT_S
            };
        self.weight = target.clamp(self.weight - step, self.weight + step);
        if self.weight == 0. {
            self.correction = 0.;
        }
        self.weight * self.correction / speed.max(1.).powi(2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const V: f64 = 30.;

    #[derive(Clone, Copy)]
    struct Road {
        offset: f64,
        width: f64,
        heading: f64,
        curvature: f64,
    }
    const LANE: Road = Road {
        offset: 0.,
        width: 3.5,
        heading: 0.,
        curvature: 0.,
    };
    fn lines(road: Road) -> [[f32; 33]; 2] {
        [-0.5, 0.5].map(|side| {
            DISTANCE.map(|x| {
                (-road.offset - road.heading * x + road.curvature * x * x / 2. + side * road.width)
                    as f32
            })
        })
    }
    struct Run {
        assist: LaneAssist,
        speed: f64,
        prob: f64,
        blinker: bool,
        enabled: bool,
    }
    impl Default for Run {
        fn default() -> Self {
            Self {
                assist: LaneAssist::default(),
                speed: V,
                prob: 0.95,
                blinker: false,
                enabled: true,
            }
        }
    }
    impl Run {
        fn frames(&mut self, frames: usize, road: Road) -> Vec<f64> {
            let [left, right] = lines(road);
            (0..frames)
                .map(|_| {
                    self.assist.step(
                        self.speed,
                        &left,
                        &right,
                        self.prob,
                        self.blinker,
                        self.enabled,
                    )
                })
                .collect()
        }
    }
    fn last(run: Run, road: Road) -> f64 {
        let mut run = run;
        *run.frames(100, road).last().unwrap()
    }
    fn off(offset: f64) -> Road {
        Road { offset, ..LANE }
    }

    #[test]
    fn it_steers_to_the_center_within_the_bound() {
        assert!(last(Run::default(), off(-0.5)) > 0.);
        assert!(last(Run::default(), off(0.5)) < 0.);
        let left = Road {
            heading: -0.01,
            ..LANE
        };
        assert!(last(Run::default(), left) > 0.);
        assert!(last(Run::default(), LANE).abs() < 1e-9);
        // The road's own curve is not an error.
        let curve = Road {
            curvature: 1e-3,
            ..LANE
        };
        assert!(last(Run::default(), curve).abs() < 1e-6);
        for offset in [-1.4, 1.4] {
            let accel = last(Run::default(), off(offset)).abs() * V * V;
            assert!(accel <= MAX_LAT_ACCEL + 1e-6 && accel > 0.9 * MAX_LAT_ACCEL);
        }
    }

    #[test]
    fn speed_lines_width_blinker_and_the_switch_gate_it() {
        let road = off(0.5);
        let run = Run::default;
        assert_eq!(
            last(
                Run {
                    speed: 15.,
                    ..run()
                },
                road
            ),
            0.
        );
        assert_eq!(last(Run { prob: 0.4, ..run() }, road), 0.);
        assert_eq!(last(run(), Road { width: 2.5, ..road }), 0.);
        assert_eq!(last(run(), Road { width: 5., ..road }), 0.);
        assert_eq!(
            last(
                Run {
                    blinker: true,
                    ..run()
                },
                road
            ),
            0.
        );
        assert_eq!(
            last(
                Run {
                    enabled: false,
                    ..run()
                },
                road
            ),
            0.
        );
        assert_eq!(last(run(), off(2.)), 0.);
        // Off for 3 s after a blinker, then it fades in.
        let mut run = Run {
            blinker: true,
            ..run()
        };
        run.frames(10, road);
        run.blinker = false;
        assert!(run.frames(55, road).iter().all(|&value| value == 0.));
        assert!(run.frames(60, road).last().unwrap() < &0.);
    }

    #[test]
    fn it_never_steps_and_ends_at_exactly_zero() {
        let mut run = Run::default();
        let mut all = vec![0.];
        all.extend(run.frames(100, off(0.5)));
        run.enabled = false;
        all.extend(run.frames(40, off(0.5)));
        let step = all
            .windows(2)
            .map(|pair| (pair[1] - pair[0]).abs())
            .fold(0., f64::max);
        assert!(step * V * V < 0.1 * MAX_LAT_ACCEL);
        assert_eq!(*all.last().unwrap(), 0.);
    }

    /// Values of carrot's lane_assist.py for a drifting car.
    #[test]
    fn corrections_match_the_python_assist() {
        let expected: Vec<f64> =
            serde_json::from_slice(include_bytes!("fixtures/lane_assist.json")).unwrap();
        let mut run = Run::default();
        for (i, expected) in expected.into_iter().enumerate() {
            let t = i as f64 * DT;
            run.speed = 21. + 8. * (t / 3.).sin().abs();
            run.prob = 0.6 + 0.3 * (t / 5.).cos();
            let road = Road {
                offset: 0.6 * (t / 4.).sin(),
                heading: 0.004 * (t / 2.).cos(),
                curvature: 1e-4 * (t / 6.).sin(),
                ..LANE
            };
            let actual = run.frames(1, road)[0];
            assert!(
                (actual - expected).abs() < 1e-10,
                "{i}: {actual} {expected}"
            );
        }
    }
}
