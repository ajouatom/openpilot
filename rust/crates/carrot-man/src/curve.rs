//! Source: curve_speed.py, geometry envelope and fresh-frame release policy.
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

pub const NO_LIMIT_KPH: f64 = 250.;
/// Normal descent of the speed target (m/s²), not a brake command.
pub const FALL_RATE: f64 = 1.5;
/// Extra target descent only for a sustained sharp bend ahead.
const APPROACH_EXTRA_RATE: f64 = 1.5;
const CONFIRM_SECONDS: f64 = 0.20;
// Use the same definition of corner entry and lateral budget as vision_hold.
pub(crate) const HOLD_MIN_LAT: f64 = 1.0;
pub(crate) const HOLD_BUDGET_RATIO: f64 = 1.4;
/// Lateral acceleration (m/s2) a curve is taken at, divided by
/// AutoCurveSpeedFactor.
pub const LATERAL_BUDGET: f64 = 1.9;
/// Deceleration (m/s2) the approach profile assumes. The planner follows a
/// falling target about 2.5 s late, so at 1 m/s2 most of the slowing came
/// inside the curve (see far_scale); 0.8 starts it about half a second sooner.
const APPROACH_DECEL: f64 = 0.8;

/// The model reads a curve gentler the farther it is: against the curvature
/// the car then drove at that spot (12-16..12-19 logs, 64k curve points on
/// EV6, Niro HEV, Sonata HEV and IONIQ 5), its median reading is 0.97 at
/// 30-50 m, 0.92 at 50-75 m, 0.88 at 75-100 m and 0.86 beyond, so the
/// approach saw a curve's real speed only once inside it. Points past 30 m
/// are scaled up to 1.15 at 100 m. On straight road the model drew no curve
/// sharper than 300 m radius in 0.1 % of points or less, so this adds no
/// false braking.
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
    #[serde(skip)]
    pub sharp_approach: bool,
}

impl Default for CurveSpeed {
    fn default() -> Self {
        Self {
            approach_kph: NO_LIMIT_KPH,
            curve_kph: NO_LIMIT_KPH,
            distance: 0.,
            direction: 1.,
            sharp_approach: false,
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
    // carrot reserved 1.6-2.4 s of travel (v * (1 + (a + 1) / 1.6)) before
    // the 1 m/s2 approach: at 76 km/h it ignored the first ~36 m of a curve
    // it already saw and left the rest to a late, steep drop. One second
    // covers the planner's response; APPROACH_DECEL starts the slowing early.
    let _ = a_ego;
    let response_distance = v_ego;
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
        let approach = (curve_ms.powi(2)
            + 2. * APPROACH_DECEL * (distance[i] - response_distance).max(0.))
        .sqrt();
        let approach_kph = NO_LIMIT_KPH.min(approach * 3.6 / ratio);
        if approach_kph < best.approach_kph {
            best = CurveSpeed {
                approach_kph,
                curve_kph: NO_LIMIT_KPH.min(curve_ms * 3.6 / ratio),
                distance: distance[i],
                direction: 1_f64.copysign(curve),
                sharp_approach: false,
            };
        }
    }
    // The raw approach already includes a distance allowance. Only help the
    // published target catch up on the approach, never at or inside the bend.
    // At unchanged speed, lateral demand scales with (ego / curve speed)².
    let ego_kph = v_ego * 3.6 / ratio;
    best.sharp_approach = v_ego >= 40. / 3.6
        && best.distance >= 1.5 * v_ego
        && best.approach_kph < ego_kph
        && ego_kph.powi(2) > HOLD_BUDGET_RATIO * best.curve_kph.powi(2)
        && path_bend(model).is_some_and(|(now, _)| now.abs() * v_ego.powi(2) < HOLD_MIN_LAT);
    found.then_some(best)
}

/// The model path's bend, 1/m: its curvature now (median of the first three
/// points) and the largest |curvature| 1-3 s ahead (points 10..=17, 0.98-2.82
/// s). Points slower than 3 m/s count as straight; None while the path itself
/// is slow or malformed. serv::PathExit reads it to see a corner unwind.
pub fn path_bend(model: &ModelPath) -> Option<(f64, f64)> {
    if model.velocity.len() != 33 || model.yaw_rate.len() != 33 {
        return None;
    }
    let curvature = |i: usize| {
        let (v, r) = (model.velocity[i], model.yaw_rate[i]);
        if v.is_finite() && r.is_finite() && v >= 3. {
            Some(r / v)
        } else {
            None
        }
    };
    let mut now = [curvature(0)?, curvature(1)?, curvature(2)?];
    now.sort_by(f64::total_cmp);
    let ahead = (10..=17)
        .map(|i| curvature(i).map_or(0., f64::abs))
        .fold(0., f64::max);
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
    /// Published target after the fall-rate limit.
    pub output: f64,
    /// Current speed (km/h) the limited target descends from; None skips it.
    #[serde(skip)]
    pub ego_kph: Option<f64>,
    #[serde(skip)]
    last_model_nanos: Option<u64>,
    /// First fresh observation and direction of this uninterrupted approach.
    #[serde(skip)]
    approach_since: Option<(f64, f64)>,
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
            output: NO_LIMIT_KPH,
            ego_kph: None,
            last_model_nanos: None,
            approach_since: None,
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
        self.update_frame(result, now, fresh)
    }
    pub fn update_nanos(
        &mut self,
        result: Option<CurveSpeed>,
        now: f64,
        model_time: Option<u64>,
    ) -> f64 {
        let Some(stamp) = model_time else {
            return self.update_frame(result, now, true);
        };
        let fresh = self
            .last_model_nanos
            .is_none_or(|previous| stamp > previous);
        if fresh && now.is_finite() && result.is_some_and(|r| r.approach_kph.is_finite()) {
            self.last_model_nanos = Some(stamp);
        }
        self.update_frame(result, now, fresh)
    }
    /// The model sees a far curve as gentler than it is and sharpens it as the
    /// car closes in, so the raw target fell in steps of 7-10 m/s2 just before
    /// the curve (route 00000cb1), which the planner followed as a hard, late
    /// brake. Keep the normal slope for isolated changes. On a sustained
    /// approach the normal slope alone can leave the target 10 km/h high.
    fn update_frame(&mut self, result: Option<CurveSpeed>, now: f64, fresh: bool) -> f64 {
        let previous = self.last_time;
        self.target_frame(result, now, fresh);
        let approach = self.confirmed_approach(result, now, fresh);
        let target = self.speed;
        let dt = previous.map_or(0., |p| (now - p).clamp(0., 0.2));
        self.output = match self.ego_kph.filter(|v| v.is_finite()) {
            Some(ego) if now.is_finite() => {
                let from = self.output.min(ego + 3.);
                if target >= from {
                    target
                } else {
                    let normal = target.max(from - FALL_RATE * 3.6 * dt);
                    // Close only the gap seen throughout the confirmation
                    // window. Taper over 0.5 s and never bank missed ticks.
                    let gap = (normal - approach.unwrap_or(NO_LIMIT_KPH)).max(0.);
                    let extra = (gap / 0.5).min(APPROACH_EXTRA_RATE * 3.6) * dt.min(0.05);
                    target.max(normal - extra)
                }
            }
            _ => target,
        };
        self.output * self.direction
    }

    fn confirmed_approach(
        &mut self,
        result: Option<CurveSpeed>,
        now: f64,
        fresh: bool,
    ) -> Option<f64> {
        let Some(bend) = result.filter(|r| {
            r.sharp_approach
                && r.approach_kph.is_finite()
                && now.is_finite()
                && self.ego_kph.is_some_and(f64::is_finite)
        }) else {
            self.approach_since = None;
            return None;
        };
        if !fresh {
            return None;
        }
        let since = match self.approach_since {
            Some((start, side)) if side == bend.direction && self.geometry.len() > 1 => start,
            _ => now,
        };
        self.approach_since = Some((since, bend.direction));
        let recent = self.geometry.iter().rev().take_while(|(t, _)| *t >= since);
        // A single very low reading must not increase the extra descent.
        let mut highest = bend.approach_kph;
        for (index, &(time, kph)) in recent.enumerate() {
            highest = highest.max(kph);
            if index >= 2 && now - time >= CONFIRM_SECONDS - 1e-9 {
                return Some(highest);
            }
        }
        None
    }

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
                    .is_some_and(|(first, _)| now - first >= CONFIRM_SECONDS - 1e-9);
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
    use super::{path_bend, CurveSpeed, ModelPath, VisionCurveSpeed, FALL_RATE, NO_LIMIT_KPH};

    fn bend_path(now: f64, ahead: f64) -> ModelPath {
        let curvature = |i: usize| if i < 10 { now } else { ahead };
        ModelPath {
            x: vec![0.; 33],
            y: vec![0.; 33],
            z: vec![0.; 33],
            velocity: vec![15.; 33],
            yaw_rate: (0..33).map(|i| curvature(i) * 15.).collect(),
        }
    }

    #[test]
    fn the_path_bend_reads_the_curvature_now_and_the_largest_ahead() {
        let (now, ahead) = path_bend(&bend_path(0.01, -0.004)).unwrap();
        assert!((now - 0.01).abs() < 1e-9 && (ahead - 0.004).abs() < 1e-9);
        let mut slow = bend_path(0.01, 0.);
        slow.velocity[1] = 2.;
        assert!(path_bend(&slow).is_none(), "the car's own point too slow");
        slow = bend_path(0.01, 0.02);
        slow.velocity[12] = 2.;
        assert!((path_bend(&slow).unwrap().1 - 0.02).abs() < 1e-9);
        assert!(path_bend(&ModelPath::default()).is_none());
    }

    fn curve(kph: f64) -> Option<CurveSpeed> {
        Some(CurveSpeed {
            approach_kph: kph,
            curve_kph: kph,
            distance: 50.,
            direction: 1.,
            sharp_approach: false,
        })
    }

    #[test]
    fn catch_up_only_before_a_sharp_bend_at_speed() {
        let mut path = bend_path(0., 0.014);
        path.x = (0..33).map(|i| 5. * f64::from(i)).collect();
        let input = super::CurveInput {
            v_ego: 18.,
            sensitivity: 1.,
            lower_limit_kph: 25.,
            speed_ratio: 0.96,
            a_ego: 0.,
        };
        let eligible =
            |path: &ModelPath, input| super::curve_speed(path, input).unwrap().sharp_approach;
        assert!(eligible(&path, input));
        let mut slow = input;
        slow.v_ego = 10.;
        assert!(!eligible(&path, slow));
        path.yaw_rate[..3].fill(0.08);
        assert!(!eligible(&path, input), "already turning");
        path.yaw_rate[..3].fill(0.);
        path.x.iter_mut().for_each(|x| *x *= 0.3);
        assert!(!eligible(&path, input), "bend too close");
        path.yaw_rate.fill(0.);
        assert!(!eligible(&path, input));
    }

    #[test]
    fn approach_requires_consistent_fresh_frames_and_caps_each_step() {
        let mut vision = VisionCurveSpeed {
            ego_kph: Some(67.),
            ..Default::default()
        };
        let mut bend = curve(55.).unwrap();
        bend.sharp_approach = true;
        let mut step = |time, stamp, bend| {
            let before = vision.output.min(70.);
            let after = vision.update_nanos(bend, time, Some(stamp)).abs();
            before - after
        };
        let normal = FALL_RATE * 3.6 * 0.05;
        let extra = super::APPROACH_EXTRA_RATE * 3.6 * 0.05;
        assert_eq!(step(0., 1, Some(bend)), 0.);
        for i in 1..=3 {
            assert!((step(f64::from(i) * 0.05, i as u64 + 1, Some(bend)) - normal).abs() < 1e-9);
        }
        assert!((step(0.20, 5, Some(bend)) - normal - extra).abs() < 1e-9);
        assert!(
            (step(0.25, 5, Some(bend)) - normal).abs() < 1e-9,
            "duplicate"
        );
        bend.direction = -1.;
        assert!((step(0.30, 6, Some(bend)) - normal).abs() < 1e-9);
        assert!((step(0.35, 7, None) - normal).abs() < 1e-9);
        assert!((step(0.40, 8, Some(bend)) - normal).abs() < 1e-9);
        assert!((step(0.65, 9, Some(bend)) - 4. * normal).abs() < 1e-9);
    }

    #[test]
    fn one_lower_frame_does_not_accelerate_the_ramp() {
        let mut vision = VisionCurveSpeed {
            ego_kph: Some(67.),
            ..Default::default()
        };
        let mut bend = curve(64.).unwrap();
        bend.curve_kph = 50.;
        bend.sharp_approach = true;
        for i in 0..=5 {
            vision.update(Some(bend), f64::from(i) * 0.05, None);
        }
        bend.approach_kph = 42.;
        let after = vision.update(Some(bend), 0.30, None);
        assert!((after - (64. - FALL_RATE * 3.6 * 0.05)).abs() < 1e-9);
    }

    #[test]
    fn the_published_target_descends_from_the_current_speed_at_the_fall_rate() {
        let mut vision = VisionCurveSpeed {
            ego_kph: Some(76.),
            ..Default::default()
        };
        // A step from no limit to 60 km/h starts at the current speed (+3).
        let first = vision.update_nanos(curve(60.), 0.0, Some(1));
        assert!((first - 79.).abs() < 1e-9, "{first}");
        let second = vision.update_nanos(curve(60.), 0.05, Some(2));
        assert!(
            (second - (79. - FALL_RATE * 3.6 * 0.05)).abs() < 1e-9,
            "{second}"
        );
        // It never falls below the raw target and rises again at once.
        for i in 3..200 {
            vision.update_nanos(curve(60.), f64::from(i) * 0.05, Some(i as u64));
        }
        assert!((vision.output - 60.).abs() < 1e-9);
        let up = vision.update_nanos(None, 10.0, Some(300));
        assert!(up >= 60.);
        // Without a current speed the raw target is published unchanged.
        let mut raw = VisionCurveSpeed::default();
        assert_eq!(raw.update_nanos(curve(60.), 0.0, Some(1)), 60.);
        assert_eq!(VisionCurveSpeed::default().output, NO_LIMIT_KPH);
    }
}
