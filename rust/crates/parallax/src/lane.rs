//! carrot's `lane_assist.py`: on the highway Parallax can drift slowly off
//! the lane's centre; a small, bounded curvature brings it back.
const DT: f64 = 0.05;
const MIN_SPEED: f64 = 20.;
const FULL_SPEED: f64 = 22.;
/// Probability of the better ego line, off below and in full above.
const MIN_PROB: f64 = 0.5;
const FULL_PROB: f64 = 0.7;
const WIDTH: std::ops::RangeInclusive<f64> = 2.8..=4.5;
/// Farther from the centre is a lane change or a wrong line.
const MAX_OFFSET: f64 = 1.5;
const FIT_M: f64 = 61.;
const LOOK_AHEAD_S: f64 = 2.5;
/// m/s² of lateral acceleration per metre, and its bound.
const GAIN: f64 = 0.3;
const MAX_ACCEL: f64 = 0.3;
const BLINKER_HOLD_S: f64 = 3.;
const FADE_IN_S: f64 = 2.;
const FADE_OUT_S: f64 = 0.5;
const FILTER_S: f64 = 0.2;

/// The ego lane's lines at `x` metres ahead, positive to the right.
#[derive(Clone, Copy)]
pub struct Lanes<'a> {
    pub x: &'a [f64],
    pub left: &'a [f64],
    pub right: &'a [f64],
    /// Probability of the better of the two.
    pub probability: f64,
}

/// The lane centre `LOOK_AHEAD_S` ahead without the road's own curve, its
/// offset at the car and the lane width, from a quadratic fit.
fn error(speed: f64, lanes: &Lanes) -> Option<[f64; 3]> {
    let points: Vec<[f64; 3]> = lanes
        .x
        .iter()
        .zip(lanes.left.iter().zip(lanes.right))
        .filter(|(x, _)| **x <= FIT_M)
        .map(|(x, (left, right))| [x / FIT_M, (left + right) / 2., right - left])
        .collect();
    if points.len() < 3 {
        return None;
    }
    // Normal equations, over x scaled to 0..1.
    let mut rows = [[0.; 4]; 3];
    for [x, y, _] in &points {
        let powers = [1., *x, x * x];
        for (row, a) in rows.iter_mut().zip(powers) {
            for (cell, b) in row.iter_mut().zip([powers[0], powers[1], powers[2], *y]) {
                *cell += a * b;
            }
        }
    }
    for i in 0..3 {
        let pivot = rows[i][i];
        rows[i].iter_mut().for_each(|x| *x /= pivot);
        for j in 0..3 {
            if j != i {
                let factor = rows[j][i];
                let from = rows[i];
                rows[j]
                    .iter_mut()
                    .zip(from)
                    .for_each(|(x, y)| *x -= factor * y);
            }
        }
    }
    let (offset, slope) = (rows[0][3], rows[1][3] / FIT_M);
    let mut widths: Vec<f64> = points.iter().map(|point| point[2]).collect();
    widths.sort_by(f64::total_cmp);
    let middle = widths.len() / 2;
    let width = if widths.len() % 2 == 1 {
        widths[middle]
    } else {
        (widths[middle - 1] + widths[middle]) / 2.
    };
    Some([offset + slope * speed * LOOK_AHEAD_S, offset, width])
}

pub struct LaneAssist {
    weight: f64,
    correction: f64,
    since_blinker: f64,
    frame: Option<u32>,
}
impl Default for LaneAssist {
    fn default() -> Self {
        Self {
            weight: 0.,
            correction: 0.,
            since_blinker: BLINKER_HOLD_S,
            frame: None,
        }
    }
}
impl LaneAssist {
    /// The curvature to add to Parallax's own. `lanes` is None whenever
    /// Parallax does not steer, or the driver or a lane change does: that
    /// ends the correction at once. `on` is the driver's switch
    /// (`ParallaxLaneAssist`): off, the correction fades out.
    pub fn update(
        &mut self,
        frame: u32,
        speed: f64,
        blinker: bool,
        lanes: Option<Lanes>,
        on: bool,
    ) -> f64 {
        if self.frame.is_some_and(|last| frame != last.wrapping_add(1)) {
            (self.weight, self.correction, self.since_blinker) = (0., 0., 0.);
        }
        self.frame = Some(frame);
        if blinker {
            self.since_blinker = 0.;
        }
        let Some(lanes) = lanes else {
            (self.weight, self.correction) = (0., 0.);
            return 0.;
        };
        if !blinker {
            self.since_blinker += DT;
        }
        let mut target = 0.;
        if on
            && speed > MIN_SPEED
            && self.since_blinker >= BLINKER_HOLD_S
            && lanes.probability > MIN_PROB
        {
            if let Some([error, offset, width]) = error(speed, &lanes) {
                if error.is_finite() && offset.abs() <= MAX_OFFSET && WIDTH.contains(&width) {
                    let ramp =
                        |x: f64, low: f64, high: f64| ((x - low) / (high - low)).clamp(0., 1.);
                    target = ramp(speed, MIN_SPEED, FULL_SPEED)
                        * ramp(lanes.probability, MIN_PROB, FULL_PROB);
                    let wanted = (GAIN * error).clamp(-MAX_ACCEL, MAX_ACCEL);
                    self.correction += (wanted - self.correction) * DT / (FILTER_S + DT);
                }
            }
        }
        // The weight moves at a limited rate, so the correction never steps.
        let step = DT
            / if target > self.weight {
                FADE_IN_S
            } else {
                FADE_OUT_S
            };
        self.weight = target.clamp(self.weight - step, self.weight + step).max(0.);
        if self.weight == 0. {
            self.correction = 0.;
        }
        self.weight * self.correction / speed.max(1.).powi(2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_steers_to_the_centre_of_a_curved_lane_on_the_highway_only() {
        let x: Vec<f64> = (0..33)
            .map(|i| 192. * (f64::from(i) / 32.).powi(2))
            .collect();
        // The centre is 0.4 m to the right, the road bends left.
        let line = |side: f64| {
            x.iter()
                .map(|x| 0.4 + side - 0.0005 * x * x)
                .collect::<Vec<_>>()
        };
        let (left, right) = (line(-1.75), line(1.75));
        let lanes = Lanes {
            x: &x,
            left: &left,
            right: &right,
            probability: 0.9,
        };
        let [ahead, offset, width] = error(25., &lanes).unwrap();
        assert!(
            (ahead - 0.4).abs() < 1e-9 && (offset - 0.4).abs() < 1e-9 && (width - 3.5).abs() < 1e-9
        );
        let run = |speed: f64, blinker: bool, steering: bool| {
            let mut assist = LaneAssist::default();
            (0..100)
                .map(|f| assist.update(f, speed, blinker, steering.then_some(lanes), true))
                .last()
                .unwrap()
        };
        assert!((run(25., false, true) - 0.12 / 625.).abs() < 1e-6);
        assert_eq!(run(19., false, true), 0.);
        assert_eq!(run(25., true, true), 0.);
        assert_eq!(run(25., false, false), 0.);
        // Switched off, the correction fades out instead of stopping.
        let mut assist = LaneAssist::default();
        let on = (0..100)
            .map(|f| assist.update(f, 25., false, Some(lanes), true))
            .last()
            .unwrap();
        let off: Vec<f64> = (100..140)
            .map(|f| assist.update(f, 25., false, Some(lanes), false))
            .collect();
        assert!(off[0] > 0. && off[0] < on);
        assert!(off.windows(2).all(|w| w[1] <= w[0]));
        assert_eq!(*off.last().unwrap(), 0.);
    }
}
