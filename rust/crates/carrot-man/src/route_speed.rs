//! carrot route_speed.py: distance-domain curve speeds along the navigation
//! route (TurnSpeedControlMode 2-4). The route is sampled every 10 m; each
//! sample takes a forward 80 m curvature (an isolated gentle map kink is
//! relaxed at most by half, a compact city turn is checked over a centred
//! 40 m), the radius -> speed table (no lower than the road limit below 0.02
//! 1/m), and the ceiling reserves a speed-dependent response before each
//! curve target. No camera, bump or CAN policy here.
use std::f64::consts::PI;

/// Sample spacing (m).
pub const STEP_M: f64 = 10.;
/// No limit (km/h).
pub const NONE_KPH: f64 = 300.;
const RESPONSE_S: f64 = 2.;
const EXTRA_LEAD_S: f64 = 2.;
const LOOKUP_BP: [f64; 13] = [
    0.,
    1. / 800.,
    1. / 670.,
    1. / 560.,
    1. / 440.,
    1. / 360.,
    1. / 265.,
    1. / 190.,
    1. / 135.,
    1. / 85.,
    1. / 55.,
    1. / 30.,
    1. / 25.,
];
const LOOKUP_VALS: [f64; 13] = [
    300., 150., 120., 110., 100., 90., 80., 70., 60., 50., 40., 15., 5.,
];

type Xy = (f64, f64);

/// np.interp: `xp` non-decreasing, clamped at both ends.
fn interp(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    if x.is_nan() || xp.is_empty() {
        return f64::NAN;
    }
    if x < xp[0] {
        return fp[0];
    }
    let j = xp.partition_point(|v| *v <= x);
    if j >= xp.len() {
        return fp[xp.len() - 1];
    }
    let j = j - 1;
    fp[j] + (x - xp[j]) * (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j])
}

fn sub(a: Xy, b: Xy) -> Xy {
    (a.0 - b.0, a.1 - b.1)
}

fn norm(v: Xy) -> f64 {
    v.0.hypot(v.1)
}

/// np.r_[0, cumsum(|diff(unwrap(headings))|)] (one entry when empty).
fn variation(headings: &[f64]) -> Vec<f64> {
    let mut out = vec![0.];
    let mut sum = 0.;
    for w in headings.windows(2) {
        sum += ((w[1] - w[0] + PI).rem_euclid(2. * PI) - PI).abs();
        out.push(sum);
    }
    out
}

/// Forward 80 m curvature of 10 m samples, with bounded relaxation of
/// isolated small kinks (`route_curvatures`): full 160 m forward support,
/// the bend concentrated in 30 m and under 20 deg of total turn; never halved
/// more than once. A reversal of 60 deg or more is never made straight.
pub fn route_curvatures(points: &[Xy]) -> Vec<f64> {
    let n = points.len();
    if n < 3 {
        return Vec::new();
    }
    let m = n - 2;
    let headings: Vec<f64> = (0..m)
        .map(|i| {
            let chord = sub(points[i + 2], points[i]);
            chord.1.atan2(chord.0)
        })
        .collect();
    let variation = variation(&headings);
    let mut raw = vec![0.; m];
    let mut local_turn = vec![0.; m];
    let mut half = vec![0_usize; m];
    for i in 0..m {
        let h = 4.min((n - 1 - i) / 2);
        half[i] = h;
        let v1 = sub(points[i + h], points[i]);
        let v2 = sub(points[i + 2 * h], points[i + h]);
        let cross = v1.0 * v2.1 - v1.1 * v2.0;
        let (len1, len2) = (norm(v1), norm(v2));
        let denominator = len1 * len2 * norm((v1.0 + v2.0, v1.1 + v2.1));
        let mut k = if denominator > 1e-6 {
            2. * cross.abs() / denominator
        } else {
            0.
        };
        // Unequal chords at sharp corners: keep the older, conservative bound.
        let old = len1 * len1 * len2;
        if old > 1e-6 {
            k = k.max(cross.abs() / old);
        }
        raw[i] = k;
        let dot = v1.0 * v2.0 + v1.1 * v2.1;
        local_turn[i] = (variation[i + 2 * h - 2] - variation[i]).max(cross.atan2(dot).abs());
    }
    let mut result = raw.clone();
    for i in (0..m).filter(|i| i + 16 < n) {
        let turn = variation[i + 14] - variation[i];
        let mut weight = ((20_f64.to_radians() - turn) / 10_f64.to_radians()).clamp(0., 1.);
        // A sustained gentle arc is no sparse angular vertex.
        let local = variation[i + 6] - variation[i];
        let concentrated = (0..4)
            .map(|j| variation[i + j + 3] - variation[i + j])
            .fold(f64::NEG_INFINITY, f64::max);
        if !(concentrated >= 0.85 * local) {
            weight = 0.;
        }
        let relaxed = (raw[i] * 0.5).max(raw[i].min(turn / 140.));
        result[i] += weight * (relaxed - raw[i]);
    }
    (0..m)
        .map(|i| {
            if local_turn[i] >= 60_f64.to_radians() {
                raw[i].max(local_turn[i] / (2. * half[i] as f64 * STEP_M))
            } else {
                result[i]
            }
        })
        .collect()
}

/// The received lon/lat polyline in metres (`RouteGeometry`).
pub struct RouteGeometry {
    origin: Xy,
    scale: Xy,
    xs: Vec<f64>,
    ys: Vec<f64>,
    pub distance: Vec<f64>,
    turn_at: Vec<f64>,
    turn_sum: Vec<f64>,
}

impl RouteGeometry {
    /// None for fewer than two points or a non-finite one.
    pub fn new(coordinates: &[Xy]) -> Option<Self> {
        if coordinates.len() < 2
            || coordinates
                .iter()
                .any(|c| !c.0.is_finite() || !c.1.is_finite())
        {
            return None;
        }
        let origin = coordinates[0];
        let scale = (
            40_008_000. / 360. * origin.1.to_radians().cos(),
            40_008_000. / 360.,
        );
        let xy: Vec<Xy> = coordinates
            .iter()
            .map(|c| ((c.0 - origin.0) * scale.0, (c.1 - origin.1) * scale.1))
            .collect();
        let mut distance = vec![0.];
        for w in xy.windows(2) {
            distance.push(distance[distance.len() - 1] + norm(sub(w[1], w[0])));
        }
        let valid: Vec<usize> = (0..xy.len() - 1)
            .filter(|&i| norm(sub(xy[i + 1], xy[i])) > 1e-6)
            .collect();
        let headings: Vec<f64> = valid
            .iter()
            .map(|&i| {
                let s = sub(xy[i + 1], xy[i]);
                s.1.atan2(s.0)
            })
            .collect();
        Some(Self {
            origin,
            scale,
            xs: xy.iter().map(|p| p.0).collect(),
            ys: xy.iter().map(|p| p.1).collect(),
            turn_at: valid.iter().skip(1).map(|&i| distance[i]).collect(),
            turn_sum: variation(&headings),
            distance,
        })
    }

    fn at(&self, s: f64) -> Xy {
        (
            interp(s, &self.distance, &self.xs),
            interp(s, &self.distance, &self.ys),
        )
    }

    /// Distance along the route of `point` (lon, lat) on segment `index`.
    pub fn position(&self, index: usize, point: Xy) -> f64 {
        let i = index.min(self.xs.len() - 2);
        let p = (
            (point.0 - self.origin.0) * self.scale.0,
            (point.1 - self.origin.1) * self.scale.1,
        );
        let d = norm(sub(p, (self.xs[i], self.ys[i])));
        (self.distance[i] + d).clamp(self.distance[i], self.distance[i + 1])
    }

    /// Curve speed targets (km/h) every STEP_M from `at` over `horizon` m;
    /// empty when the route ends within two samples.
    pub fn speeds(&self, at: f64, horizon: f64, road_limit: f64) -> Vec<f64> {
        let total = self.distance[self.distance.len() - 1];
        let count = (horizon.min(total - at) / STEP_M).floor().max(0.) as usize + 1;
        let sample_at: Vec<f64> = (0..count).map(|k| at + k as f64 * STEP_M).collect();
        let points: Vec<Xy> = sample_at.iter().map(|&s| self.at(s)).collect();
        // The three-point estimate describes its middle support point: bounded
        // context 40 m behind and 160 m past the horizon, for geometry only.
        let start = at - 40.;
        let stop = (at + horizon + 160.).min(total) + 1e-6;
        let context_len = ((stop - start) / STEP_M).ceil().max(0.) as usize;
        let context_at: Vec<f64> = (0..context_len)
            .map(|k| start + k as f64 * STEP_M)
            .collect();
        let context: Vec<Xy> = context_at.iter().map(|&s| self.at(s)).collect();
        let forward = route_curvatures(&context);
        if forward.is_empty() {
            return Vec::new();
        }
        let centers: Vec<f64> = (0..forward.len())
            .map(|i| context_at[i + 4.min((context.len() - 1 - i) / 2)])
            .collect();
        let len = count.saturating_sub(2);
        let mut curvature: Vec<f64> = sample_at[..len]
            .iter()
            .map(|&s| interp(s, &centers, &forward))
            .collect();
        // No past support at the start of a trimmed route: one-sided estimate.
        if sample_at[..len].iter().any(|&s| s < 40.) {
            let fallback = route_curvatures(&points);
            for (k, c) in curvature.iter_mut().enumerate() {
                if sample_at[k] < 40. {
                    *c = fallback[k];
                }
            }
        }
        curvature
            .iter()
            .enumerate()
            .map(|(k, &c)| {
                let s = sample_at[k];
                let p = points[k];
                // An 80 m window can flatten a compact multi-vertex city turn:
                // a centred 40 m estimate for chord turns of 30-45 deg and more.
                let v1 = sub(p, self.at(s - 20.));
                let v2 = sub(self.at(s + 20.), p);
                let cross = v1.0 * v2.1 - v1.1 * v2.0;
                let angle = cross.atan2(v1.0 * v2.0 + v1.1 * v2.1).abs();
                let denominator = norm(v1) * norm(v2) * norm((v1.0 + v2.0, v1.1 + v2.1));
                let tight = if denominator > 1e-6 {
                    2. * cross.abs() / denominator
                } else {
                    0.
                };
                let supported = s >= 20. && s + 20. <= total;
                let weight = if supported {
                    ((angle - 30_f64.to_radians()) / 15_f64.to_radians()).clamp(0., 1.)
                } else {
                    0.
                };
                let mut c = c + weight * (tight - c).max(0.);
                // A bend already passed (no vertex turn in the next 80 m) is released.
                let begin = self.turn_at.partition_point(|t| *t < s - 1e-4);
                let end = self.turn_at.partition_point(|t| *t <= s + 80.);
                if !(self.turn_sum[end] - self.turn_sum[begin] > 1e-5) {
                    c = 0.;
                }
                let speed = interp(c, &LOOKUP_BP, &LOOKUP_VALS);
                if c < 0.02 {
                    speed.max(road_limit)
                } else {
                    speed
                }
            })
            .collect()
    }
}

/// `route_horizon`: braking distance, the lead and geometry support, 300-800 m.
pub fn horizon(v_ego: f64, deceleration: f64) -> f64 {
    let v = if v_ego.is_finite() { v_ego.max(0.) } else { 0. };
    let a = if deceleration.is_finite() {
        deceleration.max(0.1)
    } else {
        1.5
    };
    (v * (RESPONSE_S + EXTRA_LEAD_S) + v * v / (2. * a) + 160.).clamp(300., 800.)
}

/// `route_turn_speed_preview`: the current ceiling (km/h) from raw spatial
/// targets every `step` m. Each target reserves a response time bounded by
/// the remaining speed reduction (up to 4 s); the extra 2 s takes at most half
/// the distance left before the target, and no ceiling is below its target.
pub fn turn_speed_preview(speeds: &[f64], step: f64, v_ego: f64, deceleration: f64) -> f64 {
    if speeds.is_empty() {
        return NONE_KPH;
    }
    if !step.is_finite() || step <= 0. {
        return speeds[0];
    }
    let a = if deceleration.is_finite() {
        deceleration.max(0.1)
    } else {
        1.5
    };
    let v = if v_ego.is_finite() { v_ego.max(0.) } else { 0. };
    speeds
        .iter()
        .enumerate()
        .map(|(i, kph)| {
            let t = kph / 3.6;
            let response = ((v - t) / a).clamp(0., RESPONSE_S + EXTRA_LEAD_S);
            let d = i as f64 * step;
            let ceiling = (t * t + (a * response).powi(2) + 2. * a * d).sqrt() - a * response;
            let base = response.min(RESPONSE_S);
            let remaining = d - 0.5 * (d - t * base).max(0.);
            let near = (t * t + (a * base).powi(2) + 2. * a * remaining).sqrt() - a * base;
            t.max(ceiling.max(near))
        })
        .fold(f64::INFINITY, f64::min)
        * 3.6
}

/// carrot_man.carrot_navi_route: the route-curve speed (km/h) before
/// MapTurnSpeedFactor, from the car's projection `start` (lon, lat) on
/// segment `index`. The factor and floor (AutoCurveSpeedLowerLimit) apply to
/// the targets before braking, not to the braking slope.
pub fn route_speed(
    route: &[Xy],
    index: usize,
    start: Xy,
    (v_ego, deceleration, road_limit): (f64, f64, f64),
    (factor, lower_limit): (f64, f64),
) -> f64 {
    let Some(geometry) = RouteGeometry::new(route) else {
        return NONE_KPH;
    };
    let at = geometry.position(index, start);
    let speeds = geometry.speeds(at, horizon(v_ego, deceleration), road_limit);
    let factor = factor.max(0.01);
    let targets: Vec<f64> = speeds
        .iter()
        .map(|s| (s * factor).max(lower_limit))
        .collect();
    turn_speed_preview(&targets, STEP_M, v_ego, deceleration) / factor
}

#[cfg(test)]
mod tests {
    //! Scenarios from carrot tests/test_route_geometry.py and test_route_turn_preview.py.
    use super::{
        horizon, route_curvatures, route_speed, turn_speed_preview, RouteGeometry, STEP_M,
    };
    use std::f64::consts::PI;

    const SCALE: f64 = 40_008_000. / 360.;

    fn lonlat(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
        points
            .iter()
            .map(|&(x, y)| {
                (
                    127. + x / (SCALE * 37_f64.to_radians().cos()),
                    37. + y / SCALE,
                )
            })
            .collect()
    }

    fn resample(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
        let mut s = vec![0.];
        for w in points.windows(2) {
            s.push(s[s.len() - 1] + (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1));
        }
        let xs: Vec<f64> = points.iter().map(|p| p.0).collect();
        let ys: Vec<f64> = points.iter().map(|p| p.1).collect();
        let n = ((s[s.len() - 1] + 1e-6) / 10.).ceil() as usize;
        (0..n)
            .map(|k| {
                let at = k as f64 * 10.;
                (super::interp(at, &s, &xs), super::interp(at, &s, &ys))
            })
            .collect()
    }

    fn max(values: &[f64]) -> f64 {
        values.iter().copied().fold(f64::NEG_INFINITY, f64::max)
    }

    fn min(values: &[f64]) -> f64 {
        values.iter().copied().fold(f64::INFINITY, f64::min)
    }

    fn circle(radius: f64, arc: f64) -> Vec<(f64, f64)> {
        let steps = (arc.min(PI) * radius).ceil() as usize;
        (0..steps)
            .map(|i| i as f64 / radius)
            .map(|t| (radius * t.sin(), radius * (1. - t.cos())))
            .collect()
    }

    #[test]
    fn a_straight_route_or_its_point_spacing_is_no_curve() {
        for angle in [0., 0.5, 1., 2_f64] {
            let p: Vec<_> = [0., 10., 21., 100., 500., 900.]
                .iter()
                .map(|d| (d * angle.cos(), d * angle.sin()))
                .collect();
            let g = RouteGeometry::new(&lonlat(&p)).unwrap();
            for at in [0., 100., 420., 700.] {
                assert!(min(&g.speeds(at, 300., 0.)) > 299.9, "{angle} {at}");
            }
        }
    }

    #[test]
    fn a_sustained_circle_keeps_its_curvature() {
        for radius in [30., 60., 200., 400., 800.] {
            let k = route_curvatures(&resample(&circle(radius, 600. / radius)));
            assert!(!k.is_empty());
            for value in &k {
                assert!(
                    (value - 1. / radius).abs() <= 1e-5 + 0.035 / radius,
                    "{radius}: {value}"
                );
            }
        }
    }

    #[test]
    fn only_an_isolated_gentle_kink_is_relaxed_and_turns_stay_curves() {
        let kink = route_curvatures(&resample(&[
            (0., 0.),
            (240., 0.),
            (500., 260. * 6_f64.to_radians().tan()),
        ]));
        assert!(max(&kink) < 0.0015 && max(&kink) > 0.001, "{}", max(&kink));
        for amplitude in [10., 20., 40.] {
            let s = route_curvatures(&resample(&[
                (0., 0.),
                (150., 0.),
                (190., amplitude),
                (230., 0.),
                (380., 0.),
            ]));
            assert!(max(&s) > 0.006, "S bend {amplitude}");
        }
        let reversal = route_curvatures(&resample(&[(0., 0.), (100., 0.), (0., 0.)]));
        assert!(max(&reversal) >= PI / 80.);
    }

    #[test]
    fn a_hairpin_limits_speed_and_the_route_end_has_no_targets() {
        for radius in [10., 20., 40.] {
            let mut p: Vec<(f64, f64)> = (0..=20).map(|d| (0., f64::from(d) * 5.)).collect();
            p.extend(
                (1..100)
                    .map(|i| PI * f64::from(i) / 99.)
                    .map(|t| (radius * (1. - t.cos()), 100. + radius * t.sin())),
            );
            let g = RouteGeometry::new(&lonlat(&p)).unwrap();
            assert!(min(&g.speeds(90., 300., 0.)) < 45., "{radius}");
            assert!(g
                .speeds(g.distance[g.distance.len() - 1], 300., 0.)
                .is_empty());
        }
    }

    #[test]
    fn a_right_angle_is_slow_at_the_corner_and_released_past_it() {
        let g = RouteGeometry::new(&lonlat(&[(0., 0.), (300., 0.), (300., 300.)])).unwrap();
        let speeds = g.speeds(100., 400., 0.);
        let low: Vec<f64> = (0..speeds.len())
            .filter(|&k| speeds[k] < 22.)
            .map(|k| k as f64 * STEP_M)
            .collect();
        assert!(
            !low.is_empty() && min(&low) >= 190. && min(&low) <= 200.,
            "{low:?}"
        );
        assert!(min(&g.speeds(311., 200., 0.)) > 299.);
    }

    #[test]
    fn the_speed_table_holds_on_a_sustained_arc() {
        for radius in [30., 60., 200., 400.] {
            let g = RouteGeometry::new(&lonlat(&circle(radius, 1000. / radius))).unwrap();
            let expected = super::interp(1. / radius, &super::LOOKUP_BP, &super::LOOKUP_VALS);
            for speed in g.speeds(50., 100., 0.) {
                assert!(
                    (speed - expected).abs() <= 0.06 * expected,
                    "{radius}: {speed} vs {expected}"
                );
            }
        }
    }

    #[test]
    fn duplicate_points_and_short_routes_stay_finite() {
        for p in [
            vec![(0., 0.), (0., 0.), (500., 0.)],
            vec![(0., 0.), (0., 0.)],
            vec![(0., 0.), (5., 0.)],
        ] {
            let g = RouteGeometry::new(&lonlat(&p)).unwrap();
            assert!(g.speeds(0., 300., 50.).iter().all(|s| s.is_finite()));
        }
        assert!(RouteGeometry::new(&[(127., 37.)]).is_none());
        assert!(RouteGeometry::new(&[(127., 37.), (f64::NAN, 37.)]).is_none());
    }

    #[test]
    fn the_horizon_covers_braking_and_bounds_work() {
        assert_eq!(horizon(0., 1.5), 300.);
        assert!(horizon(100. / 3.6, 1.5) > 470.);
        assert_eq!(horizon(100., 0.1), 800.);
    }

    #[test]
    fn the_preview_reserves_a_response_before_each_target() {
        assert_eq!(turn_speed_preview(&[], 10., 20., 1.5), 300.);
        assert!((turn_speed_preview(&[70.], 10., 20., 1.5) - 70.).abs() < 1e-9);
        assert!((turn_speed_preview(&[70., 50.], 10., 100., 1.5) - 50.).abs() < 1e-9);
        assert!(turn_speed_preview(&[300., 20., 300., 300., 80.], 10., 30., 1.5) < 30.);
        assert!((turn_speed_preview(&[20., 300., 300.], 10., 30., 1.5) - 20.).abs() < 1e-9);
        // a large gap moves braking up to two seconds earlier
        for kph in [60., 80., 100.] {
            let (v, t, a) = (kph / 3.6, 20. / 3.6, 1.5);
            let previous = (v * v - t * t) / (2. * a) + v * 2.;
            assert!(turn_speed_preview(&[300., 20.], previous + v * 1.5, v, a) < kph);
            assert!(turn_speed_preview(&[300., 20.], previous + v * 2.01, v, a) > kph);
        }
        // stationary or invalid speed: distance braking without extra margin
        let mut targets = vec![300.; 10];
        targets.push(30.);
        let braking = ((30_f64 / 3.6).powi(2) + 2. * 1.5 * 100.).sqrt() * 3.6;
        for v in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(
                (turn_speed_preview(&targets, 10., v, 1.5) - braking).abs() < 1e-9,
                "{v}"
            );
        }
    }

    #[test]
    fn a_compact_city_turn_is_not_smoothed_into_a_fast_curve() {
        for side in [-1., 1.] {
            let mut points = vec![(0., 0.), (300., 0.)];
            let mut heading = 0_f64;
            for (turn, length) in [(-38.6, 8.5), (-11.1, 6.), (-10.2, 26.), (-24.7, 200.)] {
                heading += side * f64::to_radians(turn);
                let (x, y) = points[points.len() - 1];
                points.push((x + length * heading.cos(), y + length * heading.sin()));
            }
            let g = RouteGeometry::new(&lonlat(&points)).unwrap();
            let speeds = g.speeds(200., 300., 70.);
            let targets: Vec<f64> = speeds.iter().map(|s| (s * 1.17).max(18.)).collect();
            let lowest = (0..targets.len())
                .min_by(|a, b| targets[*a].total_cmp(&targets[*b]))
                .unwrap();
            assert!(
                targets[lowest] <= 25. && lowest as f64 * STEP_M <= 120.,
                "{side}"
            );
            assert!(min(&g.speeds(342., 100., 70.)) > 299.);
        }
    }

    /// test_production_uses_physical_targets_once_and_reuses_geometry_cache
    #[test]
    fn the_factor_and_floor_apply_to_the_targets_before_braking() {
        let path = lonlat(&[(0., 0.), (200., 0.), (200., 200.)]);
        let g = RouteGeometry::new(&path).unwrap();
        for (factor, floor) in [(1., 18.), (1.17, 18.), (0.8, 30.)] {
            let speed = route_speed(&path, 0, path[0], (20., 1.5, 0.), (factor, floor));
            let targets: Vec<f64> = g
                .speeds(0., horizon(20., 1.5), 0.)
                .iter()
                .map(|s| (s * factor).max(floor))
                .collect();
            assert!((speed * factor - turn_speed_preview(&targets, 10., 20., 1.5)).abs() < 1e-9);
        }
        assert_eq!(
            route_speed(&path[..1], 0, path[0], (20., 1.5, 0.), (1., 18.)),
            300.
        );
    }
}
