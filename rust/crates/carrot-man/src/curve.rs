//! Source: curve_speed.py, geometry envelope and fresh-frame release policy.
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

pub const NO_LIMIT_KPH: f64 = 250.;
/// Lateral acceleration (m/s2) a curve is taken at, divided by AutoCurveSpeedFactor.
pub const LATERAL_BUDGET: f64 = 1.9;
/// curve_speed.py RESPONSE_TIME (s), APPROACH_DECEL (m/s2), APPROACH_JERK (m/s3):
/// the distance kept for the response, 1.6-2.4 s of travel.
const RESPONSE_TIME: f64 = 1.;
const RESPONSE_DECEL: f64 = 1.;
const APPROACH_JERK: f64 = 0.8;
/// Deceleration (m/s2) of the approach itself. The planner follows a falling
/// target late, so at carrot's 1.0 the rest of the slowing came in the curve.
const APPROACH_DECEL: f64 = 0.8;

/// The model reads a far curve gentler than it is: against the curvature then
/// driven, 0.97 at 30-50 m, 0.92 at 50-75 m, 0.88 at 75-100 m, 0.86 beyond
/// (bin9208 779ca69ec, 64k points of four cars). On 31k frames of the owner's
/// drives with no curve in the next 8 s this asks for no slowing that carrot's
/// rule does not ask for (6 frames each).
fn far_scale(distance: f64) -> f64 {
    1. + 0.15 * ((distance - 30.) / 70.).clamp(0., 1.)
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct ModelPath {
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub z: Vec<f64>,
    pub velocity: Vec<f64>,
    pub yaw_rate: Vec<f64>,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct CurveInput {
    pub v_ego: f64,
    pub sensitivity: f64,
    pub lower_limit_kph: f64,
    pub speed_ratio: f64,
    pub a_ego: f64,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct CurveSpeed {
    pub approach_kph: f64,
    pub curve_kph: f64,
    pub distance: f64,
    pub direction: f64,
}

impl Default for CurveSpeed {
    fn default() -> Self {
        Self {
            approach_kph: NO_LIMIT_KPH,
            curve_kph: NO_LIMIT_KPH,
            distance: 0.,
            direction: 1.,
        }
    }
}

pub fn curve_speed(model: &ModelPath, input: CurveInput) -> Option<CurveSpeed> {
    let CurveInput {
        v_ego,
        sensitivity,
        lower_limit_kph,
        speed_ratio,
        a_ego,
    } = input;
    if [v_ego, sensitivity, lower_limit_kph, speed_ratio, a_ego]
        .iter()
        .any(|v| !v.is_finite())
        || sensitivity <= 0.
        || v_ego < 0.
        || [
            &model.x,
            &model.y,
            &model.z,
            &model.velocity,
            &model.yaw_rate,
        ]
        .iter()
        .any(|v| v.len() != 33)
    {
        return None;
    }
    let ratio = if speed_ratio > 0.5 && speed_ratio <= 1.2 {
        speed_ratio
    } else {
        1.
    };
    let end = (0_u32..33)
        .take_while(|i| f64::from(*i).powi(2) / 1024. * 10. <= 6.)
        .count();
    if [&model.x, &model.y, &model.z]
        .iter()
        .any(|v| v[..end].iter().any(|x| !x.is_finite()))
    {
        return None;
    }
    let mut distance = vec![0.; end];
    for i in 1..end {
        let sum = (model.x[i] - model.x[i - 1]).powi(2)
            + (model.y[i] - model.y[i - 1]).powi(2)
            + (model.z[i] - model.z[i - 1]).powi(2);
        distance[i] = distance[i - 1] + sum.sqrt();
    }
    let valid: Vec<_> = (0..end)
        .map(|i| {
            model.velocity[i].is_finite()
                && model.yaw_rate[i].is_finite()
                && model.velocity[i] >= 3.
        })
        .collect();
    let curvature: Vec<_> = (0..end)
        .map(|i| {
            if valid[i] {
                model.yaw_rate[i] / model.velocity[i] * far_scale(distance[i])
            } else {
                0.
            }
        })
        .collect();
    let max_distance = 180_f64.min(30_f64.max(v_ego * 6.));
    // Time to unwind acceleration and build gentle braking, plus the
    // controller's response (1.6-2.4 s); the planner still enforces jerk.
    let response_time = RESPONSE_TIME + (a_ego.max(0.) + RESPONSE_DECEL) / (2. * APPROACH_JERK);
    let response_distance = v_ego * response_time;
    let floor = lower_limit_kph.max(5.) * ratio / 3.6;
    let lateral_budget = LATERAL_BUDGET / sensitivity.clamp(0.5, 3.);
    let mut best = CurveSpeed::default();
    let mut found = false;
    for i in 0..end {
        let start = i.saturating_sub(1).min(end - 3);
        if distance[i] > max_distance
            || valid[start..start + 3].iter().any(|v| !v)
            || distance[start + 2] - distance[start] < 0.05
        {
            continue;
        }
        found = true;
        let mut nodes = [curvature[start], curvature[start + 1], curvature[start + 2]];
        nodes.sort_by(f64::total_cmp);
        let curve = nodes[1];
        if curve.abs() < 1e-6 {
            continue;
        }
        let curve_ms = floor.max((lateral_budget / curve.abs()).sqrt());
        let braking = (distance[i] - response_distance).max(0.);
        let approach = (curve_ms.powi(2) + 2. * APPROACH_DECEL * braking).sqrt();
        let approach_kph = NO_LIMIT_KPH.min(approach * 3.6 / ratio);
        if approach_kph < best.approach_kph {
            best = CurveSpeed {
                approach_kph,
                curve_kph: NO_LIMIT_KPH.min(curve_ms * 3.6 / ratio),
                distance: distance[i],
                direction: 1_f64.copysign(curve),
            };
        }
    }
    found.then_some(best)
}

/// The model path's bend, 1/m: its curvature now (median of the first three
/// points) and the largest |curvature| past them as far as `curve_speed` looks
/// (points 3..=24, 0.09-5.63 s). None when any of these points is lost or
/// slower than 3 m/s: a view that is missing is not a straight road.
pub fn path_bend(model: &ModelPath) -> Option<(f64, f64)> {
    if model.velocity.len() != 33 || model.yaw_rate.len() != 33 {
        return None;
    }
    let curvature = |i: usize| {
        let (v, r) = (model.velocity[i], model.yaw_rate[i]);
        (v.is_finite() && r.is_finite() && v >= 3.).then(|| r / v)
    };
    let mut now = [curvature(0)?, curvature(1)?, curvature(2)?];
    now.sort_by(f64::total_cmp);
    let ahead = (3..=24).try_fold(0_f64, |most, i| Some(most.max(curvature(i)?.abs())))?;
    Some((now[1], ahead))
}

#[derive(Clone, Debug, Serialize)]
pub struct VisionCurveSpeed {
    pub speed: f64,
    pub direction: f64,
    pub last_time: Option<f64>,
    pub release_since: Option<f64>,
    pub geometry: VecDeque<(f64, f64)>,
    pub last_model_time: Option<f64>,
    #[serde(skip)]
    last_model_nanos: Option<u64>,
}

impl Default for VisionCurveSpeed {
    fn default() -> Self {
        Self {
            speed: NO_LIMIT_KPH,
            direction: 1.,
            last_time: None,
            release_since: None,
            geometry: VecDeque::new(),
            last_model_time: None,
            last_model_nanos: None,
        }
    }
}

impl VisionCurveSpeed {
    pub fn update(&mut self, result: Option<CurveSpeed>, now: f64, model_time: Option<f64>) -> f64 {
        let stamp = model_time.unwrap_or(now);
        let fresh = !self
            .last_model_time
            .is_some_and(|previous| stamp <= previous);
        if fresh && now.is_finite() && result.is_some_and(|r| r.approach_kph.is_finite()) {
            self.last_model_time = Some(stamp);
        }
        self.target_frame(result, now, fresh)
    }
    pub fn update_nanos(
        &mut self,
        result: Option<CurveSpeed>,
        now: f64,
        model_time: Option<u64>,
    ) -> f64 {
        let Some(stamp) = model_time else {
            return self.target_frame(result, now, true);
        };
        let fresh = self
            .last_model_nanos
            .is_none_or(|previous| stamp > previous);
        if fresh && now.is_finite() && result.is_some_and(|r| r.approach_kph.is_finite()) {
            self.last_model_nanos = Some(stamp);
        }
        self.target_frame(result, now, fresh)
    }

    /// Tighten immediately; release against a short history of fresh
    /// geometry (curve_speed.py VisionCurveSpeed.update).
    fn target_frame(&mut self, result: Option<CurveSpeed>, now: f64, fresh: bool) -> f64 {
        if !now.is_finite() {
            return self.speed * self.direction;
        }
        let dt = self
            .last_time
            .map_or(0., |previous| (now - previous).clamp(0., 0.2));
        self.last_time = Some(now);
        let result = result.filter(|r| r.approach_kph.is_finite());
        if let Some(result) = result {
            if !fresh {
                if result.approach_kph < self.speed {
                    self.speed = result.approach_kph;
                    self.direction = result.direction;
                    self.geometry.clear();
                }
                return self.speed * self.direction;
            }
            if self
                .geometry
                .back()
                .is_some_and(|(last, _)| now < *last || now - last > 0.20)
            {
                self.geometry.clear();
            }
            self.geometry.push_back((now, result.approach_kph));
            while self
                .geometry
                .front()
                .is_some_and(|(first, _)| now - first > 0.25 + 1e-9)
            {
                self.geometry.pop_front();
            }
            let confirmed = self.geometry.len() >= 3
                && self
                    .geometry
                    .front()
                    .is_some_and(|(first, _)| now - first >= 0.20 - 1e-9);
            if result.approach_kph <= self.speed {
                self.speed = result.approach_kph;
                self.direction = result.direction;
            } else if confirmed {
                self.speed = self
                    .geometry
                    .iter()
                    .map(|(_, v)| *v)
                    .fold(f64::INFINITY, f64::min);
            }
            self.release_since = None;
        } else {
            self.geometry.clear();
            let since = *self.release_since.get_or_insert(now);
            if now - since >= 0.35 {
                self.speed = NO_LIMIT_KPH.min(self.speed + 7.2 * dt);
            }
        }
        self.speed * self.direction
    }
}

#[cfg(test)]
mod tests {
    //! Scenarios from carrot tests/test_curve_speed.py.
    use super::{
        curve_speed, path_bend, CurveInput, CurveSpeed, ModelPath, VisionCurveSpeed, NO_LIMIT_KPH,
    };

    const N: usize = 33;

    /// test_curve_speed.model: constant speed, `curvature` from `start` m.
    fn model(speed: f64, curvature: f64, start: f64) -> ModelPath {
        let x: Vec<f64> = (0..N)
            .map(|i| 10. * (i as f64 / 32.).powi(2) * speed)
            .collect();
        let yaw_rate = x
            .iter()
            .map(|d| if *d >= start { curvature * speed } else { 0. })
            .collect();
        ModelPath {
            x,
            y: vec![0.; N],
            z: vec![0.; N],
            velocity: vec![speed; N],
            yaw_rate,
        }
    }

    fn input(v_ego: f64) -> CurveInput {
        CurveInput {
            v_ego,
            sensitivity: 1.,
            lower_limit_kph: 30.,
            speed_ratio: 1.,
            a_ego: 0.,
        }
    }

    fn cs(approach_kph: f64, curve_kph: f64, distance: f64, direction: f64) -> Option<CurveSpeed> {
        Some(CurveSpeed {
            approach_kph,
            curve_kph,
            distance,
            direction,
        })
    }

    #[test]
    fn the_same_curve_has_the_same_target_at_any_model_or_vehicle_speed() {
        let expected = 190_f64.sqrt() * 3.6;
        for direction in [-1., 1.] {
            for prediction in [25., 50., 75.] {
                for ego in [0., 25., 50., 75.] {
                    let r = curve_speed(
                        &model(prediction / 3.6, direction * 0.01, 0.),
                        input(ego / 3.6),
                    )
                    .unwrap();
                    // Points past 30 m count as slightly sharper (far_scale).
                    assert!(r.curve_kph <= expected + 1e-9 && r.curve_kph > 0.985 * expected);
                    assert!(r.approach_kph <= expected + 1e-9 && r.approach_kph >= r.curve_kph);
                    assert_eq!(r.direction, direction);
                }
            }
        }
    }

    #[test]
    fn remaining_distance_relaxes_the_approach_but_not_the_curve_target() {
        let results: Vec<CurveSpeed> = [0., 40., 80.]
            .iter()
            .map(|start| curve_speed(&model(20., 0.025, *start), input(60. / 3.6)).unwrap())
            .collect();
        assert!(results[0].approach_kph < results[1].approach_kph);
        assert!(results[1].approach_kph < results[2].approach_kph);
        // A far curve counts as up to 15 % tighter than the model draws it.
        for (r, scale) in results.iter().zip([1., 1. + 0.15 / 7., 1.15]) {
            assert!(r.curve_kph <= results[0].curve_kph);
            assert!(r.curve_kph >= results[0].curve_kph / f64::sqrt(scale) - 0.35);
        }
        for r in &results {
            let required = ((r.approach_kph / 3.6).powi(2) - (r.curve_kph / 3.6).powi(2))
                / (2. * r.distance.max(0.001));
            assert!(required <= 1. + 1e-9, "{required}");
        }
    }

    #[test]
    fn the_response_allowance_tightens_while_accelerating() {
        let path = model(20., 0.025, 80.);
        let coast = curve_speed(&path, input(60. / 3.6)).unwrap();
        let accelerating = curve_speed(
            &path,
            CurveInput {
                a_ego: 1.5,
                ..input(60. / 3.6)
            },
        )
        .unwrap();
        assert!(accelerating.approach_kph < coast.approach_kph);
        assert_eq!(accelerating.curve_kph, coast.curve_kph);
    }

    #[test]
    fn sensitivity_and_the_cluster_ratio_scale_the_target() {
        let path = model(15., 0.01, 0.);
        let normal = curve_speed(&path, input(15.)).unwrap();
        let soft = curve_speed(
            &path,
            CurveInput {
                sensitivity: 0.5,
                ..input(15.)
            },
        )
        .unwrap();
        let hard = curve_speed(
            &path,
            CurveInput {
                sensitivity: 2.,
                ..input(15.)
            },
        )
        .unwrap();
        assert!((soft.curve_kph - normal.curve_kph * 2_f64.sqrt()).abs() < 1e-9);
        assert!((hard.curve_kph - normal.curve_kph / 2_f64.sqrt()).abs() < 1e-9);
        let scaled = curve_speed(
            &path,
            CurveInput {
                speed_ratio: 0.9,
                ..input(15.)
            },
        )
        .unwrap();
        assert!((scaled.approach_kph * 0.9 - normal.approach_kph).abs() < 1e-9);
        let floor = CurveInput {
            lower_limit_kph: 35.,
            speed_ratio: 0.9,
            ..input(15.)
        };
        let tight = curve_speed(&model(15., 0.2, 0.), floor).unwrap();
        assert!((tight.curve_kph - 35.).abs() < 1e-9);
    }

    #[test]
    fn the_path_bend_reads_the_curvature_now_and_the_largest_ahead() {
        let mut path = model(15., 0.01, 0.);
        for rate in &mut path.yaw_rate[3..] {
            *rate = -0.004 * 15.;
        }
        let (now, ahead) = path_bend(&path).unwrap();
        assert!((now - 0.01).abs() < 1e-9 && (ahead - 0.004).abs() < 1e-9);
        for i in 3..=24 {
            let mut sharp = path.clone();
            sharp.yaw_rate[i] = 0.02 * 15.;
            let ahead = path_bend(&sharp).unwrap().1;
            assert!((ahead - 0.02).abs() < 1e-9, "{i}: {ahead}");
        }
        let straight = path_bend(&model(15., 0., 0.)).unwrap();
        assert_eq!(straight, (0., 0.), "a straight road is seen, not missing");
        for i in 0..=24 {
            for (velocity, yaw_rate) in [(2.9, 0.), (f64::NAN, 0.), (15., f64::NAN)] {
                let mut lost = path.clone();
                (lost.velocity[i], lost.yaw_rate[i]) = (velocity, yaw_rate);
                assert!(path_bend(&lost).is_none(), "{i} {velocity} {yaw_rate}");
            }
        }
        assert!(path_bend(&ModelPath::default()).is_none());
    }

    #[test]
    fn an_isolated_yaw_spike_is_no_curve_and_bad_input_is_none() {
        for index in [0, 1, 8, 17, 23] {
            let mut path = model(15., 0., 0.);
            path.yaw_rate[index] = 3.;
            assert_eq!(
                curve_speed(&path, input(15.)).unwrap().approach_kph,
                NO_LIMIT_KPH
            );
        }
        assert!(curve_speed(&model(0.5, 0.5, 0.), input(15.)).is_none());
        let mut broken = model(15., 0.01, 0.);
        broken.x.clear();
        assert!(curve_speed(&broken, input(15.)).is_none());
        assert!(curve_speed(&model(15., 0.01, 0.), input(f64::NAN)).is_none());
        for sensitivity in [f64::NAN, 0.] {
            assert!(curve_speed(
                &model(15., 0.01, 0.),
                CurveInput {
                    sensitivity,
                    ..input(15.)
                }
            )
            .is_none());
        }
    }

    #[test]
    fn a_tighter_curve_is_immediate_and_a_brief_release_does_not_jump() {
        let mut state = VisionCurveSpeed::default();
        assert_eq!(state.update(None, 0., None), NO_LIMIT_KPH);
        assert_eq!(state.update(cs(40., 35., 20., -1.), 0.05, None), -40.);
        for t in [0.1, 0.15, 0.2, 0.25] {
            assert_eq!(state.update(Some(CurveSpeed::default()), t, None), -40.);
        }
        assert_eq!(state.update(cs(40., 35., 20., -1.), 0.3, None), -40.);
        assert_eq!(state.update(cs(30., 30., 0., 1.), 0.35, None), 30.);
    }

    #[test]
    fn a_sustained_release_or_model_loss_recovers_at_a_bounded_rate() {
        let mut state = VisionCurveSpeed::default();
        state.update(cs(40., NO_LIMIT_KPH, 0., 1.), 0., None);
        let outputs: Vec<f64> = (1..=20)
            .map(|i| state.update(None, f64::from(i) * 0.05, None))
            .collect();
        assert_eq!(outputs[0], 40.);
        assert!(40. < outputs[19] && outputs[19] < 46., "{}", outputs[19]);
        assert!(outputs.windows(2).all(|w| w[1] - w[0] <= 0.360001));
        let before = state.speed;
        assert!(state.update(None, 100., None) <= before + 1.440001);
    }

    #[test]
    fn a_confirmed_exit_follows_recent_geometry_and_repeats_do_not_confirm() {
        let mut state = VisionCurveSpeed::default();
        state.update(cs(30., NO_LIMIT_KPH, 0., 1.), 0., Some(1.));
        for i in 1..7 {
            let value = state.update(
                cs(80., NO_LIMIT_KPH, 0., 1.),
                f64::from(i) * 0.05,
                Some(f64::from(i + 1)),
            );
            assert_eq!(value, if i <= 5 { 30. } else { 80. }, "{i}");
        }
        assert_eq!(
            state.update(cs(25., NO_LIMIT_KPH, 0., 1.), 0.35, Some(8.)),
            25.
        );
        let mut repeated = VisionCurveSpeed::default();
        repeated.update(cs(30., NO_LIMIT_KPH, 0., 1.), 0., Some(1.));
        for i in 1..20 {
            assert_eq!(
                repeated.update(
                    cs(100., NO_LIMIT_KPH, 0., 1.),
                    f64::from(i) * 0.05,
                    Some(2.)
                ),
                30.
            );
        }
        assert_eq!(
            repeated.update(cs(100., NO_LIMIT_KPH, 0., 1.), 10., Some(3.)),
            30.
        );
        assert_eq!(
            repeated.update(cs(100., NO_LIMIT_KPH, 0., 1.), 10.05, Some(4.)),
            30.
        );
        assert_eq!(
            repeated.update(cs(25., NO_LIMIT_KPH, 0., 1.), 10.1, Some(4.)),
            25.
        );
        let mut lost = VisionCurveSpeed::default();
        lost.update(cs(30., NO_LIMIT_KPH, 0., 1.), 0., None);
        for t in [0.05, 0.1, 0.15] {
            lost.update(cs(100., NO_LIMIT_KPH, 0., 1.), t, None);
        }
        assert_eq!(lost.update(None, 0.2, None), 30.);
        assert_eq!(lost.update(cs(100., NO_LIMIT_KPH, 0., 1.), 0.25, None), 30.);
    }
}
