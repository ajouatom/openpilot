//! Laneless lane centring (`LanelessCentering`, 0 = off, 100 = the gains below).
//!
//! In laneless mode controlsd follows the model's own curvature, and the driving
//! models hold a line of their own: N16 sat 0.19 m left of the lane centre on
//! drive 00000ccb and 0.32 m inside firm curves on 00000cdf. This adds a small,
//! bounded curvature on top of the model's:
//!
//! * P: the pure-pursuit curvature that moves the model's path point at
//!   lookahead `L` (2 s of travel, 15..50 m) onto the lane centre at `L`,
//!   `2 (centre - path) / L²`. Path and centre bend together in a curve, so
//!   only their offset counts, not the road's curvature.
//! * I: the car's own offset from the lane centre (5 m ahead), integrated, to
//!   remove what the model pulls back.
//!
//! Both work in lateral acceleration (curvature × v²) so a setting feels the
//! same at any speed. The sum is capped at 0.15 m/s² at 100 % plus 0.2 per
//! m/s² of the road's own lateral acceleration (up to 3 m/s²): the models cut a
//! firm curve harder than they lean on a straight. The road's is what the lane
//! lines and the model agree on, so a turn at a junction does not raise the cap.
//!
//! No switching (2026-12). Until then centring was on or off: off when a line's
//! probability went below 0.5, the curvature past 1/80 (1/50 with sure lines),
//! the width or an offset past its limit. On 171 one-minute logs of five cars
//! where it really ran, the push changed by more than 0.1 m/s² within 0.5 s 7.8
//! times a minute in curves (0.9 on straights), which drivers felt as a wheel
//! that jerks in curves, and in 6 % of the 6 s before a turn it pushed against
//! the turn. Now every condition is a weight that moves between 0 and 1:
//!
//! * The centre comes from both lines; as one fades, from the other line and
//!   the width driven so far. With neither, the push dies out over
//!   `HOLD_S` instead of stopping.
//! * It lets go gradually from a 75 m to a 40 m radius and from 36 to 28 km/h,
//!   as the path leaves the lane (a turn or a lane change the model has begun),
//!   and as the car's offset or the width stops being plausible.
//! * The push itself changes by at most `OUT_RATE`; `RELEASE_RATE` when the
//!   driver steers, a turn, lane change or ATC starts or the path leaves the lane.
//! * A path within 5 cm of the centre is left alone.
//!
//! Never away from the centre: the pursuit looks at the path 2 s ahead, and in
//! a firm curve that path stays inside even when the car has already gone wide
//! (Niro HEV 00000a0f seg 12, 0.2-0.5 m outside and still pushed out). So a push
//! that would take the car further from the centre than it is fades out by
//! 0.2 m of car offset on that side.
//!
//! Model y and curvature are positive to the right.

const DT: f64 = 0.01;
const MIN_SPEED: f64 = 30. / 3.6;
const LOOKAHEAD_S: f64 = 2.;
const LOOKAHEAD_MIN: f64 = 15.;
const LOOKAHEAD_MAX: f64 = 50.;
const CAR_POINT: f64 = 5.;
/// m/s² of integral per metre of car offset per second, at 100 %.
const INTEGRAL_GAIN: f64 = 0.02;
const INTEGRAL_MAX: f64 = 0.08;
const INTEGRAL_LEAK_S: f64 = 2.;
/// At 100 %; scales with the setting up to `STRENGTH_MAX`.
const ACCEL_MAX: f64 = 0.15;
const STRENGTH_MAX: f64 = 2.;
/// m/s² of cap added per m/s² of the road's lateral acceleration, at 100 %.
const CURVE_CAP_GAIN: f64 = 0.2;
/// The road's lateral acceleration past which the cap stops growing.
const CURVE_ACCEL_MAX: f64 = 3.;
/// How fast the bend of the lane lines is followed.
const BEND_TAU_S: f64 = 0.3;
/// Below these nothing happens, above them the condition counts in full.
const SPEED_RANGE: (f64, f64) = (28. / 3.6, 36. / 3.6);
const LINE_PROB_RANGE: (f64, f64) = (0.25, 0.6);
const WIDTH_LOW_RANGE: (f64, f64) = (2.3, 2.6);
/// The other way round: in full up to the first, nothing past the second.
const WIDTH_HIGH_RANGE: (f64, f64) = (4.2, 4.6);
/// The model's curvature is the road's plus its pull toward its own line:
/// where N16 cuts a 95 m curve it asks for a 60 m one.
const CURVATURE_RANGE: (f64, f64) = (1. / 75., 1. / 40.);
const CAR_OFFSET_RANGE: (f64, f64) = (1., 1.5);
/// The path's offset from the centre: past the second value (0.9 m more in a
/// curve of 1.5 m/s² with sure lines: PHEV 0000000f seg 64, where N16 went 1.6 m
/// inside a 95 m curve) the model is leaving the lane, or the lines are wrong.
const PATH_OFFSET_RANGE: (f64, f64) = (0.9, 1.5);
const PATH_OFFSET_CURVE: f64 = 0.9;
const CURVE_FULL: f64 = 1.5;
const SURE_RANGE: (f64, f64) = (0.5, 0.7);
/// Together the lines must be at least this sure (1 = one clear line).
const LINES_MIN: f64 = 0.3;
const LINES_FULL: f64 = 0.8;
/// The width the car has driven in, learnt while both lines are clear.
const WIDTH_START: f64 = 3.3;
const WIDTH_TAU_S: f64 = 2.;
const DEADBAND: f64 = 0.05;
/// This far off the centre the driver's setting takes over from the learnt
/// strength: staying in the lane counts for more than a quiet wheel.
const FAR_RANGE: (f64, f64) = (0.3, 0.8);
/// Car offset (m) on the far side of the centre at which a push that would
/// take the car further that way is gone.
const AWAY_FADE: f64 = 0.2;
/// A move of the lane centre at the car point this large between two steps
/// is the model swapping lanes, not the car moving: hold off `LANE_JUMP_HOLD_S`.
const LANE_JUMP: f64 = 0.5;
const LANE_JUMP_HOLD_S: f64 = 1.;
/// Without a lane to follow the last push dies out with this time constant.
const HOLD_S: f64 = 1.5;
const FRAME_S: f64 = 0.05;
/// The correction's time constant: it acts over seconds, the model's frames
/// jitter within 0.1-0.2 s.
const ACCEL_TAU_S: f64 = 0.5;
/// m/s² per second the correction may change at 100 %; scales with the setting.
const ACCEL_RATE_MAX: f64 = 0.4;
const RAMP_IN_S: f64 = 1.5;
const RAMP_OUT_S: f64 = 0.7;
/// The same limit on what is finally added, ramps included.
const OUT_RATE: f64 = 0.25;
/// The same two as the correction lets go of a turn, a lane change or the driver.
const RELEASE_TAU_S: f64 = 0.15;
const RELEASE_RATE: f64 = 1.;
/// The limits above do not get slower than at 50 %.
const RATE_STRENGTH_MIN: f64 = 0.5;
/// What `clear` asks of the road: nearly straight, over 36 km/h.
const CLEAR_ROAD_ACCEL: f64 = 0.6;
const CLEAR_ROAD_TAU_S: f64 = 1.;

/// 0 at `range.0` and below, 1 at `range.1` and above; 0 for NaN.
fn rising(value: f64, range: (f64, f64)) -> f64 {
    let t = (value - range.0) / (range.1 - range.0);
    if t.is_nan() {
        0.
    } else {
        t.clamp(0., 1.)
    }
}

/// 1 at `range.0` and below, 0 at `range.1` and above; 0 for NaN.
fn falling(value: f64, range: (f64, f64)) -> f64 {
    if value.is_nan() {
        0.
    } else {
        1. - rising(value, range)
    }
}

/// What one control step needs from modelV2, carState and the lateral state.
pub struct Sample<'a> {
    /// How hard to pull, 1 = the gains above: `LanelessCentering` / 100 or the
    /// learnt strength; 0 switches it off.
    pub strength: f64,
    /// What the push may reach, 1 = the caps above: the driver's setting, also
    /// where the learnt strength is lower. It takes over as the car gets far
    /// from the centre.
    pub limit: f64,
    /// Laneless lateral control is active and nothing else owns the path
    /// (no lane change, turn desire or ATC, no driver steering).
    pub allowed: bool,
    pub speed: f64,
    pub model_curvature: f64,
    /// Ego lane lines (laneLines[1] left, [2] right): shared x, each y.
    pub lane_x: &'a [f64],
    pub left_y: &'a [f64],
    pub right_y: &'a [f64],
    pub left_prob: f64,
    pub right_prob: f64,
    /// modelV2.position.
    pub path_x: &'a [f64],
    pub path_y: &'a [f64],
}

/// Where the lane centre is, as far as the lines tell.
struct Lane {
    /// The centre from the car (5 m ahead, less the car's own bend).
    car: f64,
    /// The centre from the model's path at the lookahead.
    path: f64,
    /// The lane's own curvature between the two.
    bend: f64,
    /// 0..1: how far to believe it.
    trust: f64,
    /// 0..1: how normal the width is; a pocket opening beside the lane widens it.
    plausible: f64,
    /// Both lines clear and a normal width.
    both: bool,
}

pub struct Centering {
    /// The width the car has driven in.
    width: f64,
    /// 0..1: how far speed, curvature and `allowed` let the correction act.
    blend: f64,
    integral: f64,
    /// m/s² asked for by the last believable lane, and the same smoothed.
    target: f64,
    smoothed: f64,
    /// The lane centre at the car point last step, to see a lane swap.
    last_car: Option<f64>,
    /// Seconds left of a hold after a lane swap.
    hold: f64,
    /// The lane lines' curvature, smoothed.
    bend: f64,
    /// The model's lateral acceleration, smoothed, for `clear`.
    road: f64,
    /// Lateral acceleration added this step (m/s²).
    pub accel: f64,
    /// Acting in full on a nearly straight road with both lines clear: what
    /// the strength is learnt from (see `centering_strength.rs`).
    pub clear: bool,
}

impl Default for Centering {
    fn default() -> Self {
        Self {
            width: WIDTH_START,
            blend: 0.,
            integral: 0.,
            target: 0.,
            smoothed: 0.,
            last_car: None,
            hold: 0.,
            bend: 0.,
            road: 0.,
            accel: 0.,
            clear: false,
        }
    }
}

impl Centering {
    /// The curvature to add to the model's this step.
    pub fn update(&mut self, sample: &Sample<'_>) -> f64 {
        if !sample.strength.is_finite()
            || !sample.speed.is_finite()
            || !sample.model_curvature.is_finite()
            || sample.speed < 0.
        {
            *self = Self::default();
            return 0.;
        }
        // Above 100 % the limits grow too (to 2×): a model that pulls back to
        // its own line hard needs more than 0.15 m/s².
        let scale = sample.strength.clamp(0., STRENGTH_MAX);
        let reach = if scale > 0. && sample.limit.is_finite() {
            sample.limit.clamp(scale, STRENGTH_MAX)
        } else {
            scale
        };
        let gate = if sample.allowed && scale > 0. {
            rising(sample.speed, SPEED_RANGE)
                * falling(sample.model_curvature.abs(), CURVATURE_RANGE)
        } else {
            0.
        };
        let lane = (scale > 0.).then(|| self.lane(sample)).flatten();
        if let Some(lane) = &lane {
            self.bend += (lane.bend - self.bend) * DT / BEND_TAU_S;
            if self
                .last_car
                .is_some_and(|before| (lane.car - before).abs() > LANE_JUMP)
            {
                self.hold = LANE_JUMP_HOLD_S;
            }
            self.last_car = Some(lane.car);
        }
        // The road's lateral acceleration, as far as the lane lines and the
        // model agree on it: at a junction the model bends, the lane does not.
        let along = self.bend * sample.model_curvature.signum();
        let curve = (sample.model_curvature.abs().min(along.max(0.)) * sample.speed.powi(2))
            .min(CURVE_ACCEL_MAX);
        let cap = (ACCEL_MAX + CURVE_CAP_GAIN * curve) * reach;
        let held = self.hold > 0.;
        self.hold = (self.hold - DT).max(0.);
        let trust = lane
            .as_ref()
            .filter(|_| !held)
            .map_or(0., |lane| lane.trust);
        // The driver steers, or a turn or a lane change begins: let go now.
        let mut leaving = gate == 0.;
        if let Some(lane) = lane.as_ref().filter(|_| trust > 0.) {
            if gate > 0. {
                let limit = INTEGRAL_MAX * scale;
                self.integral = (self.integral + INTEGRAL_GAIN * scale * lane.car * DT * trust)
                    .clamp(-limit, limit);
            }
            let path = lane.path.signum() * (lane.path.abs() - DEADBAND).max(0.);
            let pursuit = 2. * path * sample.speed.powi(2) / lookahead(sample.speed).powi(2);
            let strength = scale + (reach - scale) * rising(lane.car.abs(), FAR_RANGE);
            let push = (strength * pursuit + self.integral).clamp(-cap, cap);
            // + car: the centre is to the right; a - push would take the car
            // further left, away from it.
            let push = if push * lane.car < 0. {
                push * (1. - lane.car.abs() / AWAY_FADE).max(0.)
            } else {
                push
            };
            let wider = PATH_OFFSET_CURVE
                * (curve / CURVE_FULL).min(1.)
                * rising(sample.left_prob.min(sample.right_prob), SURE_RANGE);
            let staying = falling(
                lane.path.abs(),
                (PATH_OFFSET_RANGE.0 + wider, PATH_OFFSET_RANGE.1 + wider),
            );
            leaving |= staying < 0.5;
            // a lane half believed moves the target half as fast
            self.target += (push * staying * lane.plausible - self.target) * trust * DT / FRAME_S;
        }
        if trust < LINES_MIN {
            self.target *= (-DT / HOLD_S).exp();
        }
        self.target = self.target.clamp(-cap, cap);
        if gate == 0. {
            self.integral *= (-DT / INTEGRAL_LEAK_S).exp();
        }
        self.blend += (gate - self.blend).clamp(-DT / RAMP_OUT_S, DT / RAMP_IN_S);
        // The lane centre and the path 25-30 m ahead move a little from one
        // model frame to the next; taken as they come the correction shook at
        // 2-3 Hz (PHEV 0000000f seg 14 at 150 %: 0.17, 0.26, 0.12, 0.20 m/s²
        // 0.2 s apart), which drivers felt as a tapping wheel.
        let rate = scale.max(RATE_STRENGTH_MIN) * DT;
        let (tau, change, out) = if leaving && self.target.abs() < self.smoothed.abs() {
            (RELEASE_TAU_S, RELEASE_RATE * rate, RELEASE_RATE * rate)
        } else {
            (ACCEL_TAU_S, ACCEL_RATE_MAX * rate, OUT_RATE * rate)
        };
        self.smoothed += ((self.target - self.smoothed) * DT / tau).clamp(-change, change);
        if self.blend <= 0. {
            self.smoothed = 0.;
            self.target = 0.;
        }
        self.accel += (self.blend * self.smoothed - self.accel).clamp(-out, out);
        self.road +=
            (sample.model_curvature * sample.speed.powi(2) - self.road) * DT / CLEAR_ROAD_TAU_S;
        self.clear = !held
            && self.blend > 0.9
            && self.road.abs() < CLEAR_ROAD_ACCEL
            && sample.speed > SPEED_RANGE.1
            && lane.is_some_and(|lane| lane.both && lane.car.abs() < CAR_OFFSET_RANGE.0);
        self.accel / sample.speed.max(MIN_SPEED).powi(2)
    }

    /// The lane centre from both lines, or from the clearer one and the width
    /// driven so far as the other fades; None without usable geometry.
    fn lane(&mut self, sample: &Sample<'_>) -> Option<Lane> {
        let ahead = lookahead(sample.speed);
        let near_left = at(sample.lane_x, sample.left_y, CAR_POINT)?;
        let near_right = at(sample.lane_x, sample.right_y, CAR_POINT)?;
        let far_left = at(sample.lane_x, sample.left_y, ahead)?;
        let far_right = at(sample.lane_x, sample.right_y, ahead)?;
        let half = (ahead - CAR_POINT) / 2.;
        let middle_left = at(sample.lane_x, sample.left_y, CAR_POINT + half)?;
        let middle_right = at(sample.lane_x, sample.right_y, CAR_POINT + half)?;
        let path = at(sample.path_x, sample.path_y, ahead)?;
        let weight = |prob: f64| {
            if (0. ..=1.).contains(&prob) {
                rising(prob, LINE_PROB_RANGE)
            } else {
                0.
            }
        };
        let (left, right) = (weight(sample.left_prob), weight(sample.right_prob));
        let width = near_right - near_left;
        let both = left > 0.9 && right > 0.9;
        if both && (2.5..4.4).contains(&width) {
            self.width += (width - self.width) * DT / WIDTH_TAU_S;
        }
        let plausible = rising(width, WIDTH_LOW_RANGE) * falling(width, WIDTH_HIGH_RANGE);
        if left + right <= LINES_MIN || plausible <= 0. {
            return None;
        }
        let shared = left.min(right) / left.max(right);
        let centre = |l: f64, r: f64| {
            let alone = if left >= right {
                l + self.width / 2.
            } else {
                r - self.width / 2.
            };
            shared * (l + r) / 2. + (1. - shared) * alone
        };
        // The centre 5 m ahead, less the bend the car's own curvature puts
        // there: on a curve it is already κ·5²/2 to the inside (8 cm at a
        // 150 m radius), which is not an offset of the car.
        let near = centre(near_left, near_right);
        let car = near - sample.model_curvature * CAR_POINT * CAR_POINT / 2.;
        let far = centre(far_left, far_right);
        Some(Lane {
            car,
            path: far - path,
            bend: (near - 2. * centre(middle_left, middle_right) + far) / half.powi(2),
            trust: plausible
                * ((left + right) / LINES_FULL).min(1.)
                * falling(car.abs(), CAR_OFFSET_RANGE),
            plausible,
            both: both && plausible >= 1.,
        })
    }
}

fn lookahead(speed: f64) -> f64 {
    (speed * LOOKAHEAD_S).clamp(LOOKAHEAD_MIN, LOOKAHEAD_MAX)
}

/// Linear interpolation of y at x along increasing xs; None outside the data.
pub(crate) fn at(xs: &[f64], ys: &[f64], x: f64) -> Option<f64> {
    if xs.len() < 2 || xs.len() != ys.len() || !x.is_finite() {
        return None;
    }
    if !(xs[0]..=xs[xs.len() - 1]).contains(&x) {
        return None;
    }
    let index = xs.windows(2).position(|w| x <= w[1])?;
    let (x0, x1) = (xs[index], xs[index + 1]);
    if !x0.is_finite() || !x1.is_finite() || x1 <= x0 || x < x0 {
        return None;
    }
    let t = (x - x0) / (x1 - x0);
    let value = ys[index] + t * (ys[index + 1] - ys[index]);
    value.is_finite().then_some(value)
}

#[cfg(test)]
mod tests {
    use super::{Centering, Sample, ACCEL_MAX, CURVE_CAP_GAIN};

    const XS: [f64; 33] = {
        let mut xs = [0.; 33];
        let mut i = 0;
        while i < 33 {
            // modelV2's x grid is quadratic in index up to ~192 m.
            xs[i] = 192. * (i as f64 / 32.) * (i as f64 / 32.);
            i += 1;
        }
        xs
    };

    /// A straight lane 3.5 m wide whose centre is `centre` m left of the car,
    /// with the model's path `path` m left of the car everywhere.
    fn straight(centre: f64, path: f64) -> ([f64; 33], [f64; 33], [f64; 33]) {
        (
            XS.map(|_| centre - 1.75),
            XS.map(|_| centre + 1.75),
            XS.map(|_| path),
        )
    }

    fn sample<'a>(speed: f64, lines: &'a ([f64; 33], [f64; 33], [f64; 33])) -> Sample<'a> {
        Sample {
            strength: 1.,
            limit: 1.,
            allowed: true,
            speed,
            model_curvature: 0.,
            lane_x: &XS,
            left_y: &lines.0,
            right_y: &lines.1,
            left_prob: 0.9,
            right_prob: 0.9,
            path_x: &XS,
            path_y: &lines.2,
        }
    }

    fn settle(centering: &mut Centering, sample: &Sample<'_>, steps: usize) -> f64 {
        (0..steps)
            .map(|_| centering.update(sample))
            .last()
            .unwrap_or(0.)
    }

    #[test]
    fn steers_toward_the_centre_when_the_model_holds_to_one_side() {
        // Drive 00000ccb without a lead: the car and the path 0.19 m off.
        for side in [1., -1.] {
            let lines = straight(0.19 * side, 0.);
            let mut c = Centering::default();
            let curvature = settle(&mut c, &sample(70. / 3.6, &lines), 300);
            assert!(curvature * side > 0., "{curvature}");
            // 2 s lookahead at 70 km/h, 5 cm left alone: 2 × 0.14 / 2² = 0.07
            // m/s², plus a little integral
            assert!((0.07..0.10).contains(&(c.accel * side)), "{}", c.accel);
        }
    }

    #[test]
    fn a_path_within_five_centimetres_is_left_alone() {
        let lines = straight(0., 0.04);
        let mut c = Centering::default();
        assert_eq!(settle(&mut c, &sample(70. / 3.6, &lines), 300), 0.);
    }

    #[test]
    fn a_fading_line_changes_the_push_little_and_never_at_once() {
        // The car in a 3.5 m lane, 0.3 m off its centre; the right line fades
        // to nothing over 1 s, wandering off as it goes, and comes back.
        let speed = 60. / 3.6;
        let mut c = Centering::default();
        let lines = straight(0.3, 0.);
        let steady = {
            settle(&mut c, &sample(speed, &lines), 1500);
            c.accel
        };
        let mut before = c.accel;
        for step in 0..600 {
            let t = f64::from(step) * super::DT;
            let gone = t.min(1.) - (t - 5.).clamp(0., 1.);
            let faint = (lines.0, lines.1.map(|y| y + 0.5 * gone), lines.2);
            let s = Sample {
                right_prob: 0.9 - 0.9 * gone,
                ..sample(speed, &faint)
            };
            c.update(&s);
            assert!((c.accel - before).abs() <= super::OUT_RATE * super::DT + 1e-12);
            before = c.accel;
            assert!(
                (0.6..1.4).contains(&(c.accel / steady)),
                "{t} s: {} vs {steady}",
                c.accel
            );
        }
    }

    #[test]
    fn without_any_line_the_push_dies_out_and_the_model_drives_alone() {
        // a junction: both lines gone
        let lines = straight(0.3, 0.);
        let mut c = Centering::default();
        settle(&mut c, &sample(60. / 3.6, &lines), 1500);
        let push = c.accel;
        let none = Sample {
            left_prob: 0.05,
            right_prob: 0.05,
            ..sample(60. / 3.6, &lines)
        };
        settle(&mut c, &none, 50);
        assert!((0.5..1.).contains(&(c.accel / push)), "{}", c.accel / push);
        settle(&mut c, &none, 450);
        assert!((c.accel / push).abs() < 0.1, "{}", c.accel / push);
        settle(&mut c, &none, 1500);
        assert!(c.accel.abs() < 1e-5);
    }

    #[test]
    fn a_turn_the_model_begins_is_not_steered_against() {
        // 35 km/h, the lane straight and clear, the model bending into a 20 m
        // turn over 1.5 s: its path leaves the lane long before the car does.
        let speed = 35. / 3.6;
        let mut c = Centering::default();
        settle(&mut c, &sample(speed, &straight(0., 0.)), 300);
        for step in 0..200 {
            let curvature = (f64::from(step) / 150.).min(1.) / 20.;
            let mut lines = straight(0., 0.);
            lines.2 = XS.map(|x| curvature * x * x / 2.);
            let s = Sample {
                model_curvature: curvature,
                ..sample(speed, &lines)
            };
            c.update(&s);
            assert!(c.accel > -0.06, "{step}: {}", c.accel);
        }
        assert_eq!(c.accel, 0.);
    }

    #[test]
    fn far_from_the_centre_the_drivers_setting_counts_not_the_learnt_strength() {
        let speed = 55. / 3.6;
        let push = |offset: f64, strength: f64, limit: f64| {
            let lines = curve(1. / 95., offset);
            // the car as far inside as the path
            let shifted = (
                lines.0.map(|y| y - offset),
                lines.1.map(|y| y - offset),
                XS.map(|x| x * x / 95. / 2.),
            );
            let mut c = Centering::default();
            settle(
                &mut c,
                &Sample {
                    strength,
                    limit,
                    model_curvature: 1. / 95.,
                    ..sample(speed, &shifted)
                },
                600,
            );
            c.accel.abs()
        };
        // near the centre as strong as learnt, 0.8 m off as strong as set
        assert!(push(0.2, 0.6, 1.5) < 0.75 * push(0.2, 1.5, 1.5));
        assert!(push(0.85, 0.6, 1.5) > 0.9 * push(0.85, 1.5, 1.5));
    }

    /// A curve of `curvature` (+ the same side as + y): lane centre and car on
    /// it, the model's path `inside` m to the curve's inside all the way.
    fn curve(curvature: f64, inside: f64) -> ([f64; 33], [f64; 33], [f64; 33]) {
        let centre = |x: f64| curvature * x * x / 2.;
        (
            XS.map(|x| centre(x) - 1.75),
            XS.map(|x| centre(x) + 1.75),
            XS.map(|x| centre(x) + inside * curvature.signum() * (x / 10.).min(1.)),
        )
    }

    #[test]
    fn steers_out_of_a_curve_the_model_cuts_and_past_the_straight_cap() {
        // 50 km/h on a 150 m radius (1.29 m/s²), the path 0.5 m inside, as
        // N16's sharpest frames on 00000cdf segment 11.
        let speed = 50. / 3.6;
        for curvature in [1. / 150., -1. / 150.] {
            let lines = curve(curvature, 0.5);
            let s = Sample {
                model_curvature: curvature,
                ..sample(speed, &lines)
            };
            let mut c = Centering::default();
            let correction = settle(&mut c, &s, 300);
            // toward the outside: against the curve's own sign
            assert!(correction * curvature < 0., "{curvature}: {correction}");
            let road = curvature.abs() * speed * speed;
            assert!(
                c.accel.abs() > ACCEL_MAX,
                "no more than the straight cap: {}",
                c.accel
            );
            assert!(
                c.accel.abs() <= ACCEL_MAX + CURVE_CAP_GAIN * road + 1e-12,
                "{}",
                c.accel
            );
        }
    }

    #[test]
    fn a_path_that_jitters_from_frame_to_frame_moves_the_correction_slowly() {
        // A curve the model cuts 0.4 m inside, its path 30 m ahead jumping
        // ±0.12 m from one 20 Hz model frame to the next as on PHEV 0000000f
        // seg 14; controls run at 100 Hz, so each frame holds 5 steps.
        let speed = 46. / 3.6;
        let curvature = 1. / 120.;
        let strength = 1.5;
        let mut c = Centering::default();
        let mut seed: u32 = 12345;
        let mut accels = vec![];
        for frame in 0..400 {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
            let jitter = (f64::from(seed >> 16) / 65535. - 0.5) * 0.24;
            let lines = curve(curvature, 0.4 + jitter);
            let s = Sample {
                strength,
                model_curvature: curvature,
                ..sample(speed, &lines)
            };
            for _ in 0..5 {
                c.update(&s);
                if frame >= 200 {
                    accels.push(c.accel);
                }
            }
        }
        let steps = accels.windows(2).map(|w| (w[1] - w[0]).abs() / super::DT);
        let fastest = steps.fold(0., f64::max);
        assert!(
            fastest <= super::ACCEL_RATE_MAX * strength + 1e-9,
            "{fastest} m/s² per s"
        );
        // and it still pulls outward as hard as the steady path asks, on average
        let mean = accels.iter().sum::<f64>() / accels.len() as f64;
        let mut steady = Centering::default();
        let lines = curve(curvature, 0.4);
        settle(
            &mut steady,
            &Sample {
                strength,
                model_curvature: curvature,
                ..sample(speed, &lines)
            },
            2000,
        );
        assert!(
            (mean - steady.accel).abs() < 0.03,
            "{mean} vs {}",
            steady.accel
        );
    }

    #[test]
    fn a_curve_driven_on_its_centre_gets_next_to_nothing() {
        // Only the lane grid's linear interpolation of the bend at 5 m is
        // left (a few mm), well under a twentieth of the straight cap. Without
        // taking the car's own bend off the 5 m point the integral would lean
        // the car 8 cm into this curve.
        let lines = curve(1. / 150., 0.);
        let s = Sample {
            model_curvature: 1. / 150.,
            ..sample(50. / 3.6, &lines)
        };
        let mut c = Centering::default();
        settle(&mut c, &s, 300);
        assert!(c.accel.abs() < ACCEL_MAX / 20., "{}", c.accel);
    }

    #[test]
    fn a_path_far_off_the_lane_on_a_straight_is_still_taken_for_bad_lines() {
        // 1.5 m off is accepted in a firm curve, not on a straight road
        let mut lines = straight(0., -1.5);
        let mut c = Centering::default();
        assert_eq!(settle(&mut c, &sample(70. / 3.6, &lines), 300), 0.);
        // nor a car that far from the centre
        lines = straight(-1.5, 0.);
        let mut c = Centering::default();
        assert_eq!(settle(&mut c, &sample(70. / 3.6, &lines), 300), 0.);
    }

    #[test]
    fn invalid_geometry_cannot_supply_a_lane_point() {
        let ys = [2., 3., 4.];
        assert_eq!(super::at(&[0., 1., 2.], &ys, 0.), Some(2.));
        assert_eq!(super::at(&[0., 1., 2.], &ys, 2.), Some(4.));
        assert_eq!(super::at(&[0., 0., 2.], &ys, 0.), None);
        assert_eq!(super::at(&[0., f64::NAN, 2.], &ys, 1.), None);
        assert_eq!(super::at(&[0., 1., f64::INFINITY], &ys, 1.5), None);
    }

    #[test]
    fn invalid_samples_do_not_build_a_correction_or_replay_it_after_a_bad_speed() {
        let lines = straight(-0.19, 0.);
        let mut s = sample(20., &lines);
        let mut c = Centering::default();
        s.left_prob = f64::NAN;
        s.right_prob = 1.1;
        assert_eq!(settle(&mut c, &s, 100), 0.);
        s.left_prob = 0.9;
        s.right_prob = 0.9;
        s.model_curvature = f64::NAN;
        assert_eq!(settle(&mut c, &s, 100), 0.);
        s.model_curvature = 0.;
        assert!(settle(&mut c, &s, 100) < 0.);
        s.speed = f64::NAN;
        assert_eq!(c.update(&s), 0.);
        s.speed = 20.;
        s.allowed = false;
        assert_eq!(c.update(&s), 0.);
        let bad = [f64::NAN; 33];
        s.allowed = true;
        s.left_y = &bad;
        assert_eq!(settle(&mut c, &s, 300), 0.);
    }

    #[test]
    fn a_centred_path_and_car_get_nothing() {
        let lines = straight(0., 0.);
        let mut c = Centering::default();
        assert_eq!(settle(&mut c, &sample(70. / 3.6, &lines), 300), 0.);
    }

    #[test]
    fn the_correction_never_exceeds_its_lateral_acceleration_cap() {
        let lines = straight(-0.55, 0.);
        let mut c = Centering::default();
        let speed = 50. / 3.6;
        let curvature = settle(&mut c, &sample(speed, &lines), 3000);
        assert!(c.accel.abs() <= ACCEL_MAX + 1e-12, "{}", c.accel);
        assert!((curvature * speed * speed).abs() <= ACCEL_MAX + 1e-12);
    }

    #[test]
    fn comes_in_slowly_and_is_gone_within_a_second_when_the_driver_steers() {
        let lines = straight(-0.5, 0.);
        let mut c = Centering::default();
        let first = c.update(&sample(70. / 3.6, &lines));
        let full = settle(&mut c, &sample(70. / 3.6, &lines), 300);
        assert!(first.abs() < full.abs() * 0.05, "{first} vs {full}");
        let mut off = sample(70. / 3.6, &lines);
        off.allowed = false;
        let part = settle(&mut c, &off, 10);
        assert!(part.abs() < full.abs() && part.abs() > full.abs() * 0.4);
        assert_eq!(settle(&mut c, &off, 70), 0.);
    }

    #[test]
    fn does_nothing_when_switched_off_slow_curved_or_unsure_of_the_lane() {
        let lines = straight(-0.19, 0.);
        let wide = straight(-0.19, 0.);
        let wide = (wide.0.map(|y| y - 1.2), wide.1, wide.2);
        for (why, s) in [
            (
                "off",
                Sample {
                    strength: 0.,
                    ..sample(70. / 3.6, &lines)
                },
            ),
            ("slow", sample(25. / 3.6, &lines)),
            (
                "a curve tighter than 40 m",
                Sample {
                    model_curvature: 0.03,
                    ..sample(50. / 3.6, &lines)
                },
            ),
            (
                "both lines faint",
                Sample {
                    left_prob: 0.25,
                    right_prob: 0.25,
                    ..sample(70. / 3.6, &lines)
                },
            ),
            ("lane too wide", sample(70. / 3.6, &wide)),
            (
                "not allowed",
                Sample {
                    allowed: false,
                    ..sample(70. / 3.6, &lines)
                },
            ),
        ] {
            let mut c = Centering::default();
            assert_eq!(settle(&mut c, &s, 300), 0., "{why}");
            assert!(!c.clear, "{why}");
        }
        let mut c = Centering::default();
        settle(&mut c, &sample(70. / 3.6, &lines), 300);
        assert!(c.clear);
    }

    /// A model that steers by pure pursuit toward its own line 0.19 m to one
    /// side of the lane centre, looking `model_seconds` ahead, a first-order
    /// steering lag of 0.25 s, 70 km/h. Returns the car's offset from the
    /// centre (+ that side) after `seconds` and the largest overshoot to the right.
    fn simulate(strength: f64, model_seconds: f64, seconds: f64) -> (f64, f64) {
        let v = 70. / 3.6;
        let preferred = 0.19;
        let model_lookahead = v * model_seconds;
        let (mut y, mut psi, mut curvature) = (preferred, 0., 0.);
        let mut c = Centering::default();
        let mut overshoot: f64 = 0.;
        for _ in 0..(seconds / super::DT) as usize {
            // The lane and the model's path as the car sees them (car frame).
            let left = XS.map(|x| -y - psi * x - 1.75);
            let right = XS.map(|x| -y - psi * x + 1.75);
            let path = XS.map(|x| {
                let toward = (preferred - y) * (x / model_lookahead).min(1.);
                toward - psi * x * (1. - (x / model_lookahead).min(1.))
            });
            let model = 2. * ((preferred - y) - psi * model_lookahead) / model_lookahead.powi(2);
            let sample = Sample {
                strength,
                limit: strength,
                allowed: true,
                speed: v,
                model_curvature: model,
                lane_x: &XS,
                left_y: &left,
                right_y: &right,
                left_prob: 0.9,
                right_prob: 0.9,
                path_x: &XS,
                path_y: &path,
            };
            let target = model + c.update(&sample);
            curvature += (target - curvature) * super::DT / 0.25;
            psi += v * curvature * super::DT;
            y += v * psi * super::DT;
            overshoot = overshoot.max(-y);
        }
        (y, overshoot)
    }

    /// A model that cuts a curve: on a road of `curvature` (+ left) it steers
    /// by pure pursuit, `model_seconds` ahead, toward its own line `inside` m
    /// to the curve's inside, with a first-order steering lag of `lag` s (what
    /// lagd measures, 0.30-0.34 s on the cars logged). Returns the car's
    /// offset from the lane centre toward the inside after `seconds`, and the
    /// furthest it went toward the outside.
    fn simulate_curve(
        strength: f64,
        curvature: f64,
        speed: f64,
        inside: f64,
        model_seconds: f64,
        lag: f64,
        seconds: f64,
    ) -> (f64, f64) {
        simulate_curve_from(
            strength,
            curvature,
            speed,
            inside,
            inside,
            model_seconds,
            lag,
            seconds,
        )
    }

    /// `simulate_curve` with the car starting `start` m to the inside.
    #[allow(clippy::too_many_arguments)]
    fn simulate_curve_from(
        strength: f64,
        curvature: f64,
        speed: f64,
        inside: f64,
        start: f64,
        model_seconds: f64,
        lag: f64,
        seconds: f64,
    ) -> (f64, f64) {
        let mut c = Centering::default();
        let mut update = |sample: &Sample<'_>| {
            c.update(&Sample {
                strength,
                limit: strength,
                ..*sample
            })
        };
        simulate_curve_with(
            &mut update,
            curvature,
            speed,
            inside,
            start,
            model_seconds,
            lag,
            seconds,
        )
    }

    /// `simulate_curve_from` with the centring to use.
    #[allow(clippy::too_many_arguments)]
    fn simulate_curve_with(
        update: &mut dyn FnMut(&Sample<'_>) -> f64,
        curvature: f64,
        speed: f64,
        inside: f64,
        start: f64,
        model_seconds: f64,
        lag: f64,
        seconds: f64,
    ) -> (f64, f64) {
        let preferred = inside * curvature.signum();
        let model_lookahead = speed * model_seconds;
        // y: the car's offset from the centre (+ left), psi: its heading
        // against the road's tangent, starting on the model's own line
        let (mut y, mut psi, mut steer) = (start * curvature.signum(), 0., curvature);
        let mut outside: f64 = 0.;
        for _ in 0..(seconds / super::DT) as usize {
            // the lane centre and the model's path in the car's frame
            let centre = |x: f64| -y - psi * x + curvature * x * x / 2.;
            let left = XS.map(|x| centre(x) - 1.75);
            let right = XS.map(|x| centre(x) + 1.75);
            let path = XS.map(|x| centre(x) + y + (preferred - y) * (x / model_lookahead).min(1.));
            let model = curvature
                + 2. * ((preferred - y) - psi * model_lookahead) / model_lookahead.powi(2);
            let sample = Sample {
                strength: 1.,
                limit: 1.,
                allowed: true,
                speed,
                model_curvature: model,
                lane_x: &XS,
                left_y: &left,
                right_y: &right,
                left_prob: 0.9,
                right_prob: 0.9,
                path_x: &XS,
                path_y: &path,
            };
            let target = model + update(&sample);
            steer += (target - steer) * super::DT / lag;
            psi += speed * (steer - curvature) * super::DT;
            y += speed * psi * super::DT;
            outside = outside.max(-y * curvature.signum());
        }
        (y * curvature.signum(), outside)
    }

    #[test]
    fn a_model_that_cuts_a_firm_curve_is_drawn_toward_the_centre() {
        // 00000cdf segment 11: 50 km/h, a 150 m radius (1.29 m/s²), N16
        // 0.35 m inside. 30 s of the same curve, both directions.
        let speed = 50. / 3.6;
        for curvature in [1. / 150., -1. / 150.] {
            let (off, _) = simulate_curve(0., curvature, speed, 0.35, 1.5, 0.3, 30.);
            assert!((off - 0.35).abs() < 0.02, "uncorrected {off}");
            let (on, outside) = simulate_curve(1., curvature, speed, 0.35, 1.5, 0.3, 30.);
            let (raised, outside_raised) =
                simulate_curve(2., curvature, speed, 0.35, 1.5, 0.3, 30.);
            assert!(on < 0.6 * off, "100 %: still {on} m inside");
            assert!(raised < on, "200 %: {raised} m vs {on} m");
            // 100 % stays inside the centre; 200 % may lean a few cm past it
            assert!(outside < 0.05, "100 % swung out {outside} m");
            assert!(outside_raised < 0.12, "200 % swung out {outside_raised} m");
        }
    }

    #[test]
    fn a_hard_cut_with_sure_lines_is_held_inside_the_lane() {
        // PHEV 0000000f seg 64: 55 km/h, a 95 m radius, N16 heading for a line
        // 1.6 m inside, the car starting on the centre. The lane is 3.5 m and
        // the car about 1.8 m wide, so past 0.85 m a wheel is over the line.
        let speed = 55. / 3.6;
        for curvature in [1. / 95., -1. / 95.] {
            let (off, _) = simulate_curve_from(0., curvature, speed, 1.6, 0., 1.5, 0.3, 30.);
            assert!(off > 1.5, "uncorrected {off}");
            let (on, outside) = simulate_curve_from(1.5, curvature, speed, 1.6, 0., 1.5, 0.3, 30.);
            assert!(
                on < 0.7,
                "150 %: {on} m inside, a wheel over the line past 0.85"
            );
            assert!(outside < 0.05, "{outside}");
        }
    }

    #[test]
    fn a_learnt_strength_still_holds_a_hard_cut_to_the_drivers_setting() {
        // the same cut with 80 % learnt under a setting of 150 %
        let speed = 55. / 3.6;
        let mut c = Centering::default();
        let mut learnt = |sample: &Sample<'_>| {
            c.update(&Sample {
                strength: 0.8,
                limit: 1.5,
                ..*sample
            })
        };
        let (on, outside) =
            simulate_curve_with(&mut learnt, 1. / 95., speed, 1.6, 0., 1.5, 0.3, 30.);
        assert!(on < 0.75 && outside < 0.05, "{on}, {outside}");
    }

    #[test]
    fn unsure_lines_keep_the_tight_limits() {
        // a 1.6 m cut with lines at 0.5 is taken for lines gone wrong
        let lines = curve(1. / 95., 1.6);
        let s = Sample {
            model_curvature: 1. / 95.,
            left_prob: 0.5,
            right_prob: 0.5,
            ..sample(55. / 3.6, &lines)
        };
        let mut c = Centering::default();
        assert_eq!(settle(&mut c, &s, 300), 0.);
        let sure = Sample {
            left_prob: 0.8,
            right_prob: 0.8,
            ..s
        };
        let mut c = Centering::default();
        assert!(settle(&mut c, &sure, 300) != 0.);
    }

    #[test]
    fn a_car_already_wide_of_the_centre_is_not_pushed_further_out() {
        // Niro HEV 00000a0f seg 12: 38 km/h, the model asking for a 55 m
        // radius (below the 1/50 cut-off), the car 0.4 m outside the centre
        // and the model's path 1.0 m inside 20 m ahead.
        let speed = 38. / 3.6;
        for curvature in [1. / 55., -1. / 55.0_f64] {
            let side = curvature.signum();
            let centre = |x: f64| curvature * x * x / 2. + 0.4 * side;
            let lines = (
                XS.map(|x| centre(x) - 1.75),
                XS.map(|x| centre(x) + 1.75),
                XS.map(|x| centre(x) - 0.4 * side + 1.4 * side * (x / 20.).min(1.)),
            );
            let s = Sample {
                strength: 1.2,
                model_curvature: curvature,
                ..sample(speed, &lines)
            };
            let mut c = Centering::default();
            let correction = settle(&mut c, &s, 300);
            assert!(correction * curvature >= 0., "pushed out: {correction}");
            // on the centre the same path still draws the car out
            let centred = (
                XS.map(|x| curvature * x * x / 2. - 1.75),
                XS.map(|x| curvature * x * x / 2. + 1.75),
                XS.map(|x| curvature * x * x / 2. + 1.0 * side * (x / 20.).min(1.)),
            );
            let mut c = Centering::default();
            let drawn = settle(
                &mut c,
                &Sample {
                    strength: 1.2,
                    model_curvature: curvature,
                    ..sample(speed, &centred)
                },
                300,
            );
            assert!(drawn * curvature < 0., "{drawn}");
        }
    }

    #[test]
    fn a_lane_the_model_swaps_for_its_neighbour_holds_the_correction_off() {
        // seg 64 at 14 s: the lines jump between two frames (a lane over
        // there; 0.8 m here, so the offset limits alone would still allow it)
        let here = curve(1. / 150., 0.4);
        let next = (here.0.map(|y| y - 0.8), here.1.map(|y| y - 0.8), here.2);
        fn at(lines: &([f64; 33], [f64; 33], [f64; 33])) -> Sample<'_> {
            Sample {
                model_curvature: 1. / 150.,
                ..sample(55. / 3.6, lines)
            }
        }
        let mut c = Centering::default();
        settle(&mut c, &at(&here), 300);
        assert!(c.accel.abs() > 0.05);
        // 0.5 s after the swap the correction is fading out, not chasing the new lane
        let after = settle(&mut c, &at(&next), 50);
        let mut fresh = Centering::default();
        let chasing = settle(&mut fresh, &at(&next), 300);
        assert!(after.abs() < chasing.abs() * 0.5, "{after} vs {chasing}");
    }

    #[test]
    fn a_slower_or_quicker_steering_lag_changes_little() {
        // lagd's estimate moves with the car and the road; the correction
        // looks 2 s ahead and integrates over seconds, so 0.2-0.6 s of lag
        // must not undo it or swing the car out of the curve
        let speed = 50. / 3.6;
        for lag in [0.2, 0.3, 0.45, 0.6] {
            let (on, outside) = simulate_curve(1., 1. / 150., speed, 0.35, 1.5, lag, 30.);
            assert!(
                on < 0.15 && outside < 0.05,
                "lag {lag}: {on} m inside, {outside} m out"
            );
        }
    }

    /// The same curve at each setting, for the drivers' guide:
    /// `cargo test -p openpilot-controlsd curve_settings -- --nocapture --ignored`.
    #[test]
    #[ignore]
    fn curve_settings() {
        for (kmh, radius) in [(50., 150.), (60., 200.), (40., 100.)] {
            let speed = kmh / 3.6;
            for lag in [0.3, 0.45, 0.6] {
                for strength in [0., 1., 1.5, 2.] {
                    let (on, outside) =
                        simulate_curve(strength, 1. / radius, speed, 0.35, 1.5, lag, 30.);
                    eprintln!("{kmh} km/h, {radius} m radius, lag {lag} s, {:>3.0} %: {on:+.2} m inside after 30 s, at most {outside:.2} m outside", strength * 100.);
                }
            }
        }
        // PHEV 0000000f seg 64: 55 km/h, a 95 m radius, N16 1.6 m inside
        for strength in [0., 1., 1.5, 2.] {
            let (on, outside) =
                simulate_curve_from(strength, 1. / 95., 55. / 3.6, 1.6, 0., 1.5, 0.3, 30.);
            eprintln!(
                "seg 64: {:>3.0} %: {on:+.2} m inside after 30 s, at most {outside:.2} m outside",
                strength * 100.
            );
        }
    }

    #[test]
    fn a_left_holding_model_is_brought_to_the_centre_without_swinging_past() {
        let (uncorrected, _) = simulate(0., 1.5, 30.);
        assert!((uncorrected - 0.19).abs() < 0.01, "{uncorrected}");
        let (corrected, overshoot) = simulate(1., 1.5, 30.);
        // the last 5 cm are left alone
        assert!(corrected.abs() < 0.06, "still {corrected} m off after 30 s");
        assert!(overshoot < 0.05, "swung {overshoot} m past the centre");
    }

    #[test]
    fn a_stiffer_model_needs_and_gets_more_from_a_higher_setting() {
        let (default, _) = simulate(1., 1., 30.);
        let (raised, overshoot) = simulate(2., 1., 30.);
        assert!(raised.abs() < default.abs(), "{raised} vs {default}");
        assert!(raised < 0.12 && overshoot < 0.05, "{raised}, {overshoot}");
    }
}
