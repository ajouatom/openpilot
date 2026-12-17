//! Low-speed turn curvature gain (`TurnCurvGain`, %, 100 = off, 120 = 1.2x).
//!
//! In engaged intersection turns N16 asks for about half the curvature people
//! use. Across the users' drives (2026-12-11, 60-120 degree turns under
//! 30 km/h) people reach 0.10 1/m at +1.5 s after the turn starts, while the
//! model's request (`modelV2.action.desiredCurvature`) levels off at 0.055 on
//! the IONIQ 5 PE, below the 175 degree steering limit (0.066). Half of the
//! engaged turns end with the driver adding steering right after the turn
//! starts, at 40-66 degrees, so the limit is not what stops them. Where
//! drivers added steering, they turned 1.18x (IONIQ 5 PE), 1.28x (EV6),
//! 1.17x (IONIQ PHEV) and 1.01x (Niro) the model's request, as medians.
//!
//! The gain applies only while turning slowly: fully at or below `V_FULL`,
//! fading out by `V_OFF`, and only once the request is past `K_ON` (radius
//! 100 m), reaching full strength at `K_FULL` (radius 50 m). Lane keeping,
//! highway curves and lane changes stay as they are. The car's own steering
//! limits and `clip_curvature` still apply afterwards.

const V_FULL: f64 = 22. / 3.6;
const V_OFF: f64 = 32. / 3.6;
const K_ON: f64 = 0.01;
const K_FULL: f64 = 0.02;

/// Curvature after the gain: `gain` is `TurnCurvGain` / 100.
#[must_use]
pub fn apply(curvature: f64, speed: f64, gain: f64) -> f64 {
    if !gain.is_finite() || gain <= 1.0 || !curvature.is_finite() {
        return curvature;
    }
    if !speed.is_finite() || speed < 0. {
        return curvature;
    }
    let gain = gain.min(2.0);
    let by_speed = ((V_OFF - speed) / (V_OFF - V_FULL)).clamp(0., 1.);
    let by_curvature = ((curvature.abs() - K_ON) / (K_FULL - K_ON)).clamp(0., 1.);
    curvature * (1. + (gain - 1.) * by_speed * by_curvature)
}

#[cfg(test)]
mod tests {
    use super::apply;
    use openpilot_control_policy::drive::clip_curvature;

    #[test]
    fn strength_follows_the_documented_speed_and_radius_limits() {
        for gain in [1.2, 2.0] {
            for sign in [-1., 1.] {
                for (kph, share) in [(0., 1.), (22., 1.), (27., 0.5), (32., 0.), (40., 0.)] {
                    let k = sign / 50.;
                    let want = k * (1. + (gain - 1.) * share);
                    assert!(
                        (apply(k, kph / 3.6, gain) - want).abs() < 1e-9,
                        "{kph} km/h"
                    );
                }
                for (radius, share) in [(20., 1.), (50., 1.), (100., 0.), (200., 0.)] {
                    let k = sign / radius;
                    let want = k * (1. + (gain - 1.) * share);
                    assert!((apply(k, 5., gain) - want).abs() < 1e-9, "{radius} m");
                }
            }
        }
    }

    #[test]
    fn the_largest_setting_still_obeys_the_curvature_limits() {
        let speed: f64 = 22. / 3.6;
        let step = 5. * 0.01 / speed.powi(2);
        let limit = 4.5 / speed.powi(2);
        let request = apply(0.1, speed, 2.0);
        assert!(request > limit);
        let mut desired = 0.;
        for _ in 0..200 {
            let (next, _) = clip_curvature(speed, desired, request, 0.).unwrap();
            assert!(next - desired <= step + 1e-12);
            desired = next;
        }
        assert!((desired - limit).abs() < 1e-9);
    }

    #[test]
    fn off_at_one_hundred_percent() {
        assert_eq!(apply(0.05, 5., 1.0), 0.05);
        assert_eq!(apply(-0.05, 5., 0.0), -0.05);
    }

    #[test]
    fn full_gain_in_a_slow_turn_both_directions() {
        assert!((apply(0.055, 5., 1.2) - 0.066).abs() < 1e-12);
        assert!((apply(-0.055, 5., 1.2) + 0.066).abs() < 1e-12);
    }

    #[test]
    fn untouched_on_the_highway_and_on_gentle_curves() {
        assert_eq!(apply(0.05, 20., 1.2), 0.05);
        assert_eq!(apply(0.005, 5., 1.2), 0.005);
    }

    #[test]
    fn fades_with_speed_and_curvature() {
        let mid_speed = apply(0.05, (22. + 32.) / 2. / 3.6, 1.2);
        assert!((mid_speed - 0.055).abs() < 1e-9);
        let mid_curvature = apply(0.015, 5., 1.2);
        assert!((mid_curvature - 0.015 * 1.1).abs() < 1e-12);
    }

    #[test]
    fn capped_at_two_and_safe_with_nan() {
        assert!((apply(0.03, 5., 5.0) - 0.06).abs() < 1e-12);
        assert!(apply(f64::NAN, 5., 1.2).is_nan());
        for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.] {
            assert_eq!(apply(0.03, invalid, 1.2), 0.03);
            assert_eq!(apply(-0.03, 5., invalid), -0.03);
        }
    }
}
