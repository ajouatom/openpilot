//! Springbock NOO v8. For the author-supplied ONNX add-ons use apply_addons.
//! Compatibility with the earlier reconstructed graph: the original turn and
//! curb networks as Jetson-only TensorRT plans; the phone runs the large part
//! rebuilt from public weights (Springbock, N16's map encoder and the plan's
//! own 128x1024 correction), and this file is the small rest, read out of the
//! two plans' compiled kernels, plus carrot's own `noo_math.py` and
//! `noo_readout.py`.
//!
//! Rows are Springbock's: `plan` at 917, 33 times of 15 numbers.
use crate::math::{Error, Weights};
use std::collections::VecDeque;

const PLAN: usize = 917;
const STEPS: usize = 33;
/// Columns of one plan step: forward, right, speeds, accelerations, heading.
const Y: usize = 1;
const HEADING: usize = 11;
const HEADING_RATE: usize = 14;
/// The lateral columns the turn pass replaces.
const LATERAL: [usize; 5] = [Y, 4, 7, HEADING, HEADING_RATE];
const ACTION: usize = 2062;
/// The turn pass's outputs: its plan means, action and steering read-out.
pub const PLAN_FLOATS: usize = STEPS * 15;
pub const COMMANDS: usize = 46;
const RIGHT: usize = 10;
const LEFT: usize = 15;

fn time(step: usize) -> f64 {
    10. * (step as f64 / 32.).powi(2)
}
fn smooth(x: f64) -> f64 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}
/// `np.gradient` over the plan's times.
fn gradient(values: &[f64; STEPS]) -> [f64; STEPS] {
    std::array::from_fn(|i| {
        if i == 0 || i == STEPS - 1 {
            let (a, b) = if i == 0 { (0, 1) } else { (i - 1, i) };
            return (values[b] - values[a]) / (time(b) - time(a));
        }
        let (before, after) = (time(i) - time(i - 1), time(i + 1) - time(i));
        (before * before * values[i + 1] + (after * after - before * before) * values[i]
            - after * after * values[i - 1])
            / (before * after * (before + after))
    })
}

/// The turn ahead: which way, metres / 100, and the route it belongs to.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Route {
    /// `navigation`: 46 maneuver kinds and the distance in hundreds of metres.
    pub distance: f32,
    pub right: bool,
    pub left: bool,
    /// The model's map shows a route now.
    pub map: bool,
    pub id: u64,
}
impl Route {
    #[must_use]
    pub fn read(navigation: &[f32], id: u64, map: bool) -> Self {
        let one = navigation[..COMMANDS].iter().map(|x| x.abs()).sum::<f32>() == 1.;
        Self {
            distance: navigation[COMMANDS],
            right: one && navigation[RIGHT] == 1.,
            left: one && navigation[LEFT] == 1.,
            map,
            id,
        }
    }
    fn near(&self) -> bool {
        (0. ..=1.).contains(&self.distance)
    }
    /// The turn the corrections act on: `(route, right)`.
    #[must_use]
    pub fn active(&self) -> Option<(u64, bool)> {
        (self.near() && self.map && self.id != 0 && (self.right || self.left))
            .then_some((self.id, self.right))
    }
}

/// Room on the left for the wide right turn, metres.
fn room(row: &[f32]) -> f64 {
    let left = [66, 74, 536, 544]
        .map(|i| f64::from(row[i]))
        .into_iter()
        .fold(f64::MIN, f64::max);
    -left - 1.2 + f64::from(row[1098]).min(0.)
}

/// `noo_host.Policy.reply` after the networks.
pub struct Corrections {
    shape: [f32; STEPS],
    curb: Curb,
    last: Option<(u64, bool)>,
    /// The wide right turn's size and the steering taken back, last frame.
    amplitude: f64,
    steer: f64,
}
struct Curb {
    w1: [f32; 25],
    b1: [f32; 5],
    w2: [f32; 5],
    shape: [f32; STEPS],
}

impl Curb {
    /// How far to the left each plan point moves before a right turn.
    fn shift(&self, row: &[f32], route: &Route) -> [f64; STEPS] {
        if !route.right || !route.near() {
            return [0.; STEPS];
        }
        let r = |i: usize| f64::from(row[i]);
        let edge = (r(608) + r(610) + r(612)) / 3.;
        let speed = r(920);
        let inputs = [
            3. - edge,
            r(616) - r(604),
            r(1098),
            r(1158) * 0.25,
            (speed - 7.) / 5.,
        ]
        .map(|x| x.clamp(-2., 2.));
        let mut score = 0.019_555_987_790_226_936;
        for (k, row) in self.w1.chunks_exact(5).enumerate() {
            let sum: f64 = row.iter().zip(inputs).map(|(w, x)| f64::from(*w) * x).sum();
            score += f64::from(self.w2[k]) * (sum + f64::from(self.b1[k])).tanh();
        }
        let wanted = 0.24 / (1. + (-score).exp());
        let weight = smooth((speed - 1.) / 2.)
            * smooth((14. - speed) / 3.)
            * smooth((r(1218) - 1.5) / 5.)
            * smooth((4.6 - edge) / 1.4)
            * smooth((edge - 0.5) / 0.7)
            * smooth((0.46 - f64::from(route.distance)) / 0.16);
        let amount = wanted.min(room(row).clamp(0., 0.24)) * weight;
        self.shape.map(|s| amount * f64::from(s))
    }
}

impl Corrections {
    pub fn load(w: &Weights) -> Result<Self, Error> {
        Ok(Self {
            shape: w.fixed("noo.shape")?,
            curb: Curb {
                w1: w.fixed("noo.curb.w1")?,
                b1: w.fixed("noo.curb.b1")?,
                w2: w.fixed("noo.curb.w2")?,
                shape: w.fixed("noo.curb.shape")?,
            },
            last: None,
            amplitude: 0.,
            steer: 0.,
        })
    }
    pub fn reset(&mut self) {
        self.last = None;
        self.amplitude = 0.;
        self.steer = 0.;
    }

    /// How far the right turn is widened now, metres.
    #[must_use]
    pub fn wide(&self) -> f32 {
        self.amplitude as f32
    }

    /// The turn pass's `lateral_values`: its path pulled toward the turn.
    fn lateral(&self, row: &[f32], turn: &[f32], route: &Route) -> [[f64; STEPS]; 5] {
        let p = |step: usize, column: usize| f64::from(turn[step * 15 + column]);
        let s = |step: usize, column: usize| f64::from(row[PLAN + step * 15 + column]);
        let mut out = LATERAL.map(|column| std::array::from_fn(|step| p(step, column)));
        if !route.near() || !route.map || !(route.right || route.left) {
            return out;
        }
        let side = if route.right { 1. } else { -1. };
        let speed = s(0, 3).clamp(0., 25.);
        let arrival = f64::from(route.distance) * 100. / speed.max(2.);
        let y = p(24, Y);
        let score = 0.647_949_218_75 + 0.373_535_156_25 * (arrival / 5.).clamp(0., 1.5)
            - 1.154_296_875 * ((speed - 8.) / 6.).clamp(-1., 1.)
            + 0.539_062_5 * (y * side / 25.).clamp(-1., 2.)
            + 1.059_570_312_5 * ((y - s(24, Y)) * side / 12.).clamp(-1., 1.)
            + 0.713_867_187_5 * (p(28, HEADING) * side / 1.599_609_375).clamp(-1., 1.)
            + 0.529_296_875 * (p(20, HEADING) * side / 1.599_609_375).clamp(-1., 1.)
            - 0.486_572_265_625 * ((s(24, 3) - speed) / 6.).clamp(-1., 1.);
        let amount = score.tanh()
            * (0.950_195_312_5 * speed).clamp(0., 10.)
            * side
            * smooth(1. - y.abs() / 28.);
        for (step, y) in out[0].iter_mut().enumerate() {
            *y += amount * f64::from(self.shape[step]) * smooth((time(step) - arrival + 1.5) / 4.);
        }
        out
    }

    /// The supplied turn graph already applied the maneuver gate. Copy only
    /// the five lateral columns and lateral action, exactly as noo_math.merge.
    /// In particular, the car's longitudinal plan and action stay untouched.
    pub fn apply_addons(
        &mut self,
        row: &mut [f32],
        lateral: &[f32],
        candidate: f32,
        delta: &[f32],
        speed: f64,
        route: &Route,
    ) -> Result<(), Error> {
        if row.len() < ACTION + 4
            || lateral.len() != 166
            || delta.len() != STEPS
            || !lateral.iter().all(|v| v.is_finite())
            || !candidate.is_finite()
            || !delta.iter().all(|v| (-0.24001..=1e-6).contains(v))
            || !speed.is_finite()
        {
            self.reset();
            return Err(Error("invalid NOO v8 add-on outputs"));
        }
        for (column, values) in LATERAL.into_iter().zip(lateral.chunks_exact(STEPS)) {
            for (step, value) in values.iter().enumerate() {
                row[PLAN + step * 15 + column] = *value;
            }
        }
        row[ACTION] = lateral[165];
        let shift = if route.right && route.active().is_some() {
            std::array::from_fn(|i| f64::from(delta[i]))
        } else {
            [0.; STEPS]
        };
        self.correct(row, candidate, speed, route, shift);
        Ok(())
    }

    /// Writes the turn corrections into Springbock's own row. `turn` holds
    /// the turn pass's plan means, `action` its first action (the curvature
    /// output), `candidate` the steering read-out. An error leaves the row.
    pub fn apply(
        &mut self,
        row: &mut [f32],
        turn: &[f32],
        action: f32,
        candidate: f32,
        speed: f64,
        route: &Route,
    ) -> Result<(), Error> {
        if row.len() < ACTION + 4 || turn.len() != PLAN_FLOATS {
            return Err(Error("turn pass shape"));
        }
        let lateral = self.lateral(row, turn, route);
        if !lateral
            .iter()
            .flatten()
            .chain([&f64::from(action), &f64::from(candidate)])
            .all(|x| x.is_finite())
        {
            self.reset();
            return Err(Error("nonfinite turn pass"));
        }
        for (values, column) in lateral.iter().zip(LATERAL) {
            for (step, value) in values.iter().enumerate() {
                row[PLAN + step * 15 + column] = *value as f32;
            }
        }
        row[ACTION] = action;
        let shift = route
            .active()
            .map_or([0.; STEPS], |_| self.curb.shift(row, route));
        self.correct(row, candidate, speed, route, shift);
        Ok(())
    }

    fn correct(
        &mut self,
        row: &mut [f32],
        candidate: f32,
        speed: f64,
        route: &Route,
        shift: [f64; STEPS],
    ) {
        let active = route.active();
        if self.last != active {
            self.steer = 0.;
            self.amplitude = 0.;
        }
        self.last = active;
        self.widen(row, shift);
        self.steer = self.hold(row, speed, f64::from(candidate));
    }

    /// `curb_adjust`: at most 2.5 cm more or less each frame.
    fn widen(&mut self, row: &mut [f32], shift: [f64; STEPS]) {
        let wanted = -shift.iter().copied().fold(0., f64::min);
        if wanted <= 0. {
            self.amplitude = 0.;
            return;
        }
        self.amplitude = room(row)
            .max(0.)
            .min(wanted.clamp(self.amplitude - 0.025, self.amplitude + 0.025));
        let scale = self.amplitude / wanted.max(1e-7);
        let shift = shift.map(|y| y * scale);
        let column = |c: usize| std::array::from_fn(|step| f64::from(row[PLAN + step * 15 + c]));
        let (forward, sideways) = (gradient(&column(0)), gradient(&column(Y)));
        let slope = gradient(&shift);
        // The heading turns with the path's own tangent.
        let mut heading: [f64; STEPS] = std::array::from_fn(|i| {
            (forward[i] * slope[i])
                .atan2((forward[i].powi(2) + sideways[i] * (sideways[i] + slope[i])).max(1.))
        });
        heading[0] = 0.;
        let mut rate = gradient(&heading);
        rate[0] = 0.;
        for step in 0..STEPS {
            let point = &mut row[PLAN + step * 15..];
            point[Y] += shift[step] as f32;
            point[HEADING] += heading[step] as f32;
            point[HEADING_RATE] += rate[step] as f32;
        }
    }

    /// `direct_adjust`: steers less into the corner while the path is wide.
    fn hold(&self, row: &mut [f32], speed: f64, candidate: f64) -> f64 {
        let base = f64::from(row[ACTION]);
        if !(speed > 2.5 && self.amplitude > 0. && base > 0.) {
            return 0.;
        }
        let gain = (self.amplitude / 0.2).min(room(row) / 0.2).clamp(0., 1.);
        let cap = 0.16f64.min(0.18 * base).min(0.0025 * speed * speed);
        let amount = (self.steer + 0.02).min(gain * cap.min((base - candidate).max(0.)));
        row[ACTION] = (base - amount) as f32;
        amount
    }
}

/// `noo_readout.Readout`: the steering through a right turn, from the model's
/// curvature output and how the car has turned so far. weights7/8.json.
#[derive(Clone, Debug)]
pub struct Readout {
    last: Option<(u64, u64)>,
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
    direct: Option<f64>,
    loss: f64,
}
impl Default for Readout {
    fn default() -> Self {
        Self {
            last: None,
            grace: 0,
            base: VecDeque::new(),
            history: VecDeque::new(),
            delay: DELAY,
            peak: 0.,
            phase: 0,
            yaw: 0.,
            travel: 0.,
            tail: 0.,
            mix: 0.,
            direct: None,
            loss: 0.,
        }
    }
}
const DELAY: f64 = 0.29;
const PARALLAX_WEIGHT: f64 = 0.230_952_505_207_339_87;
const TEMPORAL: [f64; 3] = [
    0.480_501_460_643_199_15,
    0.546_943_651_794_333_9,
    -0.069_511_011_325_452_22,
];
const RECOVERY: [f64; 5] = [
    0.949_330_070_387_609_5,
    1.404_678_485_880_292_8,
    0.022_967_464_797_489_144,
    0.857_298_161_040_773_5,
    -1.534_551_402_134_711_8,
];
const RESIDUAL_ALONE: [f64; 5] = [
    0.062_048_486_725_761_985,
    0.044_453_695_960_243_97,
    0.017_594_790_765_371_803,
    0.,
    -0.018_737_681_502_776_67,
];
const RESIDUAL_WITH: [f64; 5] = [
    0.049_175_211_162_490_4,
    0.030_632_410_130_205_55,
    0.018_542_801_032_327_538,
    0.014_780_476_044_052_405,
    -0.014_454_540_186_296_907,
];
fn weighted<const N: usize>(weights: &[f64; N], values: [f64; N]) -> f64 {
    weights.iter().zip(values).map(|(w, x)| w * x).sum()
}

impl Readout {
    /// Fits the steering delay to the last seconds' requests and the
    /// curvature that followed.
    fn estimate(&mut self, curvature: f64) {
        let n = self.history.len();
        if n < 22 {
            return;
        }
        let seen: Vec<f64> = self
            .history
            .iter()
            .map(|pair| pair[1])
            .chain([curvature])
            .collect();
        let first = 11.max(n - 9);
        let (mut low, mut high) = (f64::MAX, f64::MIN);
        for value in &seen[first + 1..=n] {
            (low, high) = (low.min(*value), high.max(*value));
        }
        if !(high - low > 0.002 && high > 0.002) {
            return;
        }
        let decay = (-0.05f64 / 0.08).exp();
        let mut best = (f64::MAX, DELAY);
        // np.arange(0.17, 0.421, 0.005)
        for step in 0..51 {
            let lag = 0.17 + 0.005 * f64::from(step);
            let error: f64 = (first..n)
                .map(|i| {
                    let at = (i as f64 + 0.5 - (lag - 0.08) / 0.05).clamp(0., (n - 1) as f64);
                    let before = (at as usize).min(n - 2);
                    let (a, b) = (self.history[before][0], self.history[before + 1][0]);
                    let request = a + (b - a) * (at - before as f64);
                    (seen[i + 1] - decay * seen[i] - (1. - decay) * request).powi(2)
                })
                .sum();
            if error < best.0 {
                best = (error, lag);
            }
        }
        self.delay += 0.47 * (best.1 - self.delay);
    }

    /// The curvature to steer while a right turn is under way, else None.
    /// `parallax` is Parallax's own request when it steers.
    #[expect(
        clippy::too_many_arguments,
        reason = "Keep the existing Parallax readout API"
    )]
    pub fn select(
        &mut self,
        frame: u64,
        timestamp: u64,
        speed: f64,
        curvature: f64,
        row: &[f32],
        parallax: Option<f64>,
        route: Option<(u64, bool)>,
    ) -> Option<f64> {
        let (v, k) = (speed, curvature);
        if self.last.is_some_and(|(f, t)| {
            frame != f + 1 || !(35_000_000..=65_000_000).contains(&timestamp.saturating_sub(t))
        }) {
            *self = Self::default();
        }
        self.last = Some((frame, timestamp));
        let r = |i: usize| f64::from(row[i]);
        let spread = ((r(1563).exp() - 0.15) / 0.1).clamp(0., 1.) * 0.22;
        let raw = r(ACTION) / v.max(2.5).powi(2);
        let direct = self.direct.map_or(raw, |last| {
            last + (1. - (-0.05 / (0.11 + spread)).exp()) * (raw - last)
        });
        self.direct = Some(direct);
        let standard = parallax.unwrap_or(direct);
        let right = route.is_some_and(|(_, right)| right);
        if (route.is_some() && !right) || v <= 2.5 || k < -0.015 || self.travel > 88. {
            self.phase = 0;
            (self.peak, self.yaw, self.travel, self.tail, self.mix) = (0., 0., 0., 0., 0.);
        }
        if right && self.phase == 0 && v > 2.5 && k >= -0.015 {
            self.phase = 1;
        }
        self.grace = if right {
            0
        } else {
            self.grace.saturating_add(1)
        };
        // A turn can be under way after its instruction has gone.
        let continuing = self.peak >= 0.028
            || (self.grace <= 24 && self.peak >= 0.014 && k >= 0.010 && self.yaw >= 0.028);
        if self.phase != 0 && !right && !continuing {
            self.phase = 0;
            (self.peak, self.yaw, self.travel) = (0., 0., 0.);
        }
        let mut request = standard;
        if self.phase == 0 {
            self.loss = 0.;
            self.base.clear();
            self.delay = DELAY;
        } else {
            request = self.turn(v, k, direct, standard, right, row, parallax);
        }
        self.history.push_back([request, k]);
        if self.history.len() > 35 {
            self.history.pop_front();
        }
        (self.phase != 0 && request.is_finite()).then_some(request)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Keep each turn signal explicit at the readout call"
    )]
    fn turn(
        &mut self,
        v: f64,
        k: f64,
        direct: f64,
        standard: f64,
        right: bool,
        row: &[f32],
        parallax: Option<f64>,
    ) -> f64 {
        let r = |i: usize| f64::from(row[i]);
        let square = v * v;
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
        let mut base = parallax.map_or(direct, |p| direct + PARALLAX_WEIGHT * (p - direct));
        // Only after the car has begun to turn, and fading as it comes round.
        if !right && self.peak >= 0.014 && self.yaw >= 0.028 {
            self.loss = (self.loss + 0.125).min(1.);
        } else {
            self.loss *= 0.81;
        }
        if self.loss > 0.001 && self.phase == 1 && direct > 0. {
            let gate =
                ((0.99 - self.yaw) / 0.37).clamp(0., 1.) * ((k - 0.010) / 0.010).clamp(0., 1.);
            let other = parallax.unwrap_or(direct);
            let weights = if parallax.is_some() {
                &RESIDUAL_WITH
            } else {
                &RESIDUAL_ALONE
            };
            let features = [
                direct * square,
                k * square,
                (direct - k) * square,
                (other - direct) * square,
                direct * 30.,
            ];
            let extra = weighted(weights, features).clamp(0., (0.12 * direct * square).min(0.25));
            base += extra * self.loss * gate / square;
        }
        self.base.push_back(base);
        if self.base.len() > 6 {
            self.base.pop_front();
        }
        let mut timed = base;
        if self.base.len() == 6 && self.base.iter().any(|x| *x > 0.0005) {
            let slope = [1, 3, 5].map(|j| (base - self.base[5 - j]) / (j as f64 * 0.05));
            let mut change = (self.delay - DELAY) * weighted(&TEMPORAL, slope);
            // A falling request while the lane still bends right is no exit.
            if self.peak > 0.035 && self.yaw > 0.75 && k > 0.012 && slope[1] < 0. {
                change = change.max(0.);
            }
            timed += change.clamp(-0.40 / square, 0.40 / square);
        }
        if self.phase == 2 {
            let (left, right_line) = (r(66), r(132));
            let width = right_line - left;
            let centre = 0.5 * (left + right_line);
            let ahead = 0.5 * (r(82) + r(148));
            let heading = (ahead - centre) / 12.;
            let lane = (2.35..=4.5).contains(&width)
                && centre.abs() < 1.7
                && heading.abs() < 0.18
                && r(531).max(r(533)) > -2.2;
            let target = if lane {
                ((0.047 - k) / 0.032).clamp(0., 1.)
            } else {
                0.
            };
            self.tail += (target - self.tail).clamp(-0.12, 0.055);
            let inputs = [
                centre,
                heading * v,
                k * square,
                self.delay * heading * v,
                self.delay * k * square,
            ];
            let mut delta =
                (weighted(&RECOVERY, inputs) / square - timed).clamp(-1.05 / square, 1.05 / square);
            // Keep the bend's steering until it has nearly straightened.
            if delta < 0. && ahead > 0.25 {
                delta *= ((0.020 - k) / 0.010).clamp(0., 1.);
            }
            let preview = if lane {
                ((ahead - 0.40) / 0.7).clamp(0., 1.)
            } else {
                0.
            };
            let lift = ((k - 0.004) / 0.012).clamp(0., 1.);
            timed += self.tail * (0.90 * delta + 0.17 * preview * lift / square);
        }
        standard + self.mix * (timed - standard)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn author_addons_preserve_longitudinal_outputs_and_reject_bad_rows() {
        let mut c = Corrections::load(&Weights::embedded().unwrap()).unwrap();
        let original = vec![0.5; 22040];
        let mut row = original.clone();
        let mut lateral = [0.01; 166];
        lateral[165] = 0.1;
        let run = |c: &mut Corrections, row: &mut [f32], delta: f32| {
            c.apply_addons(row, &lateral, 0., &[delta; 33], 10., &Route::default())
        };
        run(&mut c, &mut row, -0.2).unwrap();
        assert_eq!(c.wide(), 0.);
        assert_eq!(row[ACTION], 0.1);
        for (i, &x) in row.iter().enumerate() {
            if i == ACTION {
                continue;
            }
            let change =
                (PLAN..PLAN + PLAN_FLOATS).contains(&i) && LATERAL.contains(&((i - PLAN) % 15));
            assert_eq!(x, if change { 0.01 } else { original[i] });
        }
        for invalid in [f32::NAN, 0.01, -0.3] {
            let mut row = original.clone();
            assert!(run(&mut c, &mut row, invalid).is_err());
            assert_eq!(row, original);
        }
    }
}
