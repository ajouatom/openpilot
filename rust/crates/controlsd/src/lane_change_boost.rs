//! Lane-change boost for Jetlink models (`JetlinkLaneChangeBoost`, %, 100 =
//! off, up to 250).
//!
//! On the Seoul round trip 00000cf5, during the first seconds of
//! `laneChangeStarting`, the Jetlink models (N16, LS2-nav) planned about
//! 55-60 % of the internal model's sideways move: 1 s into the change their
//! path 1 s ahead was 0.18 m off the car (internal 0.34 m), and 2 s in their
//! path 2 s ahead was 1.34 m off the lane centre (internal 2.29 m). Controls
//! followed the model's curvature exactly. The driver pushed 10 of 39 Jetlink
//! lane changes further (internal model 1 of 15).
//!
//! While a Jetlink model drives a lane change that is starting, this scales
//! the model's lane-change steering by the setting: it adds `(gain - 1) ×
//! (model curvature - road curvature)`, the road's curvature taken from the
//! ego lane lines (second difference over 1 s of travel, 10..30 m, either
//! line with probability ≥ 0.3). A first version that pushed the path point
//! 1 s ahead further counted the move the car's heading already makes and
//! added 1.56 times the model's curvature on the same log; this one adds
//! exactly `gain - 1` of it, in both directions (a counter-steer or an abort
//! is scaled too). Off in curves tighter than a 150 m radius, at most
//! `ACCEL_MAX` lateral acceleration, changing at most `RATE` per second so it
//! fades when the change finishes. At least 20 km/h.

const DT: f64 = 0.01;
const MIN_SPEED: f64 = 20. / 3.6;
const LOOKAHEAD_S: f64 = 1.;
const LOOKAHEAD_MIN: f64 = 10.;
const LOOKAHEAD_MAX: f64 = 30.;
const GAIN_MAX: f64 = 2.5;
/// m/s² of added lateral acceleration, and how fast it may change per second.
pub const ACCEL_MAX: f64 = 0.6;
const RATE: f64 = 1.5;
const LINE_PROB_MIN: f64 = 0.3;
const ROAD_CURVATURE_MAX: f64 = 1. / 150.;

pub struct Sample<'a> {
    /// `JetlinkLaneChangeBoost` / 100; 1 or less is off.
    pub gain: f64,
    pub speed: f64,
    /// A Jetlink model is the published one.
    pub jetlink: bool,
    /// `laneChangeStarting` (without the driver steering).
    pub starting: bool,
    /// The model's desired curvature (1/m, + right).
    pub model_curvature: f64,
    pub lane_x: &'a [f64],
    pub left_y: &'a [f64],
    pub right_y: &'a [f64],
    pub left_prob: f64,
    pub right_prob: f64,
}

/// The road's curvature (1/m, + right like the model's) from the lane lines seen.
fn road_curvature(s: &Sample<'_>, lookahead: f64) -> Option<f64> {
    let start = s.lane_x.first().copied()?.max(0.);
    let half = lookahead / 2.;
    let bend = |ys: &[f64]| -> Option<f64> {
        let y0 = crate::centering::at(s.lane_x, ys, start)?;
        let ym = crate::centering::at(s.lane_x, ys, start + half)?;
        let yl = crate::centering::at(s.lane_x, ys, start + lookahead)?;
        // Model y and curvature are both positive to the right (curvature
        // against steeringAngleDeg: -0.98 on 00000cf5).
        Some((yl - 2. * ym + y0) / half.powi(2))
    };
    let mut sum = 0.;
    let mut count = 0_u8;
    for (prob, ys) in [(s.left_prob, s.left_y), (s.right_prob, s.right_y)] {
        if (LINE_PROB_MIN..=1.).contains(&prob) {
            if let Some(curvature) = bend(ys).filter(|k| k.is_finite()) {
                sum += curvature;
                count += 1;
            }
        }
    }
    (count > 0).then(|| sum / f64::from(count))
}

/// The curvature (1/m, + right) one step should add; see the module notes.
#[must_use]
pub fn target(s: &Sample<'_>) -> f64 {
    if !s.gain.is_finite()
        || s.gain <= 1.
        || !s.jetlink
        || !s.starting
        || !s.speed.is_finite()
        || s.speed < MIN_SPEED
        || !s.model_curvature.is_finite()
    {
        return 0.;
    }
    let lookahead = (s.speed * LOOKAHEAD_S).clamp(LOOKAHEAD_MIN, LOOKAHEAD_MAX);
    let Some(road) = road_curvature(s, lookahead) else {
        return 0.;
    };
    if road.abs() > ROAD_CURVATURE_MAX {
        return 0.;
    }
    let gain = s.gain.min(GAIN_MAX);
    let limit = ACCEL_MAX / s.speed.powi(2);
    ((gain - 1.) * (s.model_curvature - road)).clamp(-limit, limit)
}

/// The added curvature, rate limited in lateral acceleration.
#[derive(Default)]
pub struct LaneChangeBoost {
    pub value: f64,
}

impl LaneChangeBoost {
    pub fn update(&mut self, sample: &Sample<'_>) -> f64 {
        if !sample.speed.is_finite() || sample.speed < 0. {
            self.value = 0.;
            return 0.;
        }
        let target = target(sample);
        let speed_sq = sample.speed.max(MIN_SPEED).powi(2);
        let step = RATE * DT / speed_sq;
        self.value += (target - self.value).clamp(-step, step);
        // A curvature retained from a lower speed can exceed the cap at this speed.
        let limit = ACCEL_MAX / speed_sq;
        self.value = self.value.clamp(-limit, limit);
        if !self.value.is_finite() {
            self.value = 0.;
        }
        self.value
    }
}

#[cfg(test)]
mod tests {
    use super::{target, LaneChangeBoost, Sample, ACCEL_MAX};

    const XS: [f64; 33] = {
        let mut x = [0.; 33];
        let mut i = 0;
        while i < 33 {
            x[i] = i as f64 * 3.;
            i += 1;
        }
        x
    };

    /// Lane lines of a road bending with `curvature` (+ right), the car
    /// heading `heading` rad off the road.
    fn lines(curvature: f64, heading: f64) -> ([f64; 33], [f64; 33]) {
        let c = XS.map(|x| curvature * x * x / 2. + heading * x);
        (c.map(|y| y - 1.8), c.map(|y| y + 1.8))
    }

    fn sample<'a>(gain: f64, model: f64, l: &'a [f64], r: &'a [f64]) -> Sample<'a> {
        Sample {
            gain,
            speed: 17.5,
            jetlink: true,
            starting: true,
            model_curvature: model,
            lane_x: &XS,
            left_y: l,
            right_y: r,
            left_prob: 0.9,
            right_prob: 0.9,
        }
    }

    #[test]
    fn scales_only_the_lane_change_part_of_the_steering() {
        // A straight road, the car already turned 2° towards the change.
        let (l, r) = lines(0., 0.035);
        let k = target(&sample(1.7, 1.2e-3, &l, &r));
        assert!((k - 0.7 * 1.2e-3).abs() < 1e-6, "heading adds nothing: {k}");
        assert!((target(&sample(1.7, -1.2e-3, &l, &r)) + 0.7 * 1.2e-3).abs() < 1e-6);
        // A 400 m bend: only what the model steers beyond it.
        let (l, r) = lines(1. / 400., 0.);
        let k = target(&sample(1.7, 1. / 400. + 1e-3, &l, &r));
        assert!((k - 0.7e-3).abs() < 2e-5, "{k}");
        // One line seen is enough.
        let mut s = sample(1.7, 1. / 400. + 1e-3, &l, &r);
        s.right_prob = 0.1;
        assert!((target(&s) - 0.7e-3).abs() < 2e-5);
    }

    #[test]
    fn nothing_without_the_setting_lines_or_in_a_tight_curve() {
        let (l, r) = lines(0., 0.);
        assert_eq!(target(&sample(1., 1e-3, &l, &r)), 0., "100 % is off");
        let mut s = sample(1.7, 1e-3, &l, &r);
        s.jetlink = false;
        assert_eq!(target(&s), 0., "internal model");
        let mut s = sample(1.7, 1e-3, &l, &r);
        s.starting = false;
        assert_eq!(target(&s), 0., "finishing or driver steering");
        let mut s = sample(1.7, 1e-3, &l, &r);
        s.left_prob = 0.1;
        s.right_prob = 0.2;
        assert_eq!(target(&s), 0., "no line seen");
        let (l, r) = lines(1. / 100., 0.);
        assert_eq!(
            target(&sample(1.7, 1. / 100. + 1e-3, &l, &r)),
            0.,
            "100 m radius"
        );
    }

    #[test]
    fn malformed_inputs_do_not_request_extra_steering() {
        let (l, r) = lines(0., 0.);
        let mut s = sample(1.7, 1e-3, &l, &r);
        for invalid in [f64::NAN, f64::INFINITY] {
            s.gain = invalid;
            assert_eq!(target(&s), 0.);
            s.gain = 1.7;
            s.speed = invalid;
            assert_eq!(target(&s), 0.);
            s.speed = 17.5;
        }
        s.left_prob = 1.1;
        s.right_prob = f64::NAN;
        assert_eq!(target(&s), 0.);
        s.right_prob = 0.9;
        assert!(target(&s) > 0.);
    }

    #[test]
    fn retained_boost_respects_the_current_speed_in_both_directions() {
        let (l, r) = lines(0., 0.);
        for k in [-4e-3, 4e-3] {
            let mut s = sample(2.5, k, &l, &r);
            let mut boost = LaneChangeBoost::default();
            for _ in 0..100 {
                boost.update(&s);
            }
            assert!((boost.value.abs() * s.speed.powi(2) - ACCEL_MAX).abs() < 1e-9);
            s.speed = 25.;
            s.starting = false;
            let accel = boost.update(&s) * s.speed.powi(2);
            assert!(accel * k > 0. && accel.abs() <= ACCEL_MAX + 1e-12);
            s.speed = f64::NAN;
            assert_eq!(boost.update(&s), 0.);
            s.speed = 17.5;
            assert_eq!(boost.update(&s), 0.);
        }
    }

    #[test]
    fn bounded_and_fading_at_a_bounded_rate() {
        let (l, r) = lines(0., 0.);
        let k = target(&sample(2.5, 4e-3, &l, &r));
        assert!((k * 17.5_f64.powi(2) - ACCEL_MAX).abs() < 1e-9, "{k}");
        let mut boost = LaneChangeBoost::default();
        let first = boost.update(&sample(1.7, 1.2e-3, &l, &r));
        assert!(first > 0. && first < 0.7 * 1.2e-3, "ramps in: {first}");
        for _ in 0..100 {
            boost.update(&sample(1.7, 1.2e-3, &l, &r));
        }
        assert!((boost.value - 0.7 * 1.2e-3).abs() < 1e-9);
        let held = boost.value;
        let mut s = sample(1.7, 1.2e-3, &l, &r);
        s.starting = false;
        let after = boost.update(&s);
        assert!(after < held && held - after <= 1.5 * 0.01 / 17.5_f64.powi(2) + 1e-12);
    }
}
