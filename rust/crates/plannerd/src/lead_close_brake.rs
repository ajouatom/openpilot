//! Earlier braking when already inside the follow distance and closing on a lead
//! (`StopGoLongAssist >= 1`).
//!
//! Ported from `joongyu01/carrot-wip-dev` (`openpilot/selfdrive/controls/lib/lead_close_brake.py`),
//! extended with a 0..=10 `StopGoStopStrength` scale (`5` = 100% baseline).

use crate::lead::Lead;

pub const FADE_KPH: [f64; 2] = [45., 65.];
pub const TIME_GAP: f64 = 0.9;
pub const HIGHWAY_CLOSING_SPEED: f64 = 1.0;
pub const TF_EXTRA: f64 = 0.3;
pub const OBSTACLE_COST_MAX: f64 = 4.0;
pub const BRAKING_A_CHANGE_COST: f64 = 50.0;
pub const CLOSING_SPEED: f64 = 0.3;
pub const LEAD_ACCEL_MAX: f64 = 0.3;
pub const LEAD_BRAKING_ACCEL: f64 = -0.5;
pub const RISE_RATE: f64 = 0.6;
pub const FALL_RATE: f64 = 0.1;
pub const DEFAULT_STRENGTH: i32 = 5;

pub fn strength_scale(level: i32) -> f64 {
    f64::from(level.clamp(0, 10)) / 5.0
}

pub fn braking_a_change_cost(level: i32) -> f64 {
    match level.clamp(0, 10) {
        0 => 200.0,
        l @ 1..=5 => 200.0 - 30.0 * f64::from(l),
        l => 50.0 - 6.0 * f64::from(l - 5),
    }
}

pub fn speed_fade(v_ego: f64) -> f64 {
    let kph = v_ego * 3.6;
    if kph <= FADE_KPH[0] {
        1.0
    } else if kph >= FADE_KPH[1] {
        0.0
    } else {
        (FADE_KPH[1] - kph) / (FADE_KPH[1] - FADE_KPH[0])
    }
}

pub fn tf_extra_request(v_ego: f64, lead: &Lead, desired_distance: f64) -> f64 {
    tf_extra_request_scaled(v_ego, lead, desired_distance, DEFAULT_STRENGTH)
}

pub fn tf_extra_request_scaled(v_ego: f64, lead: &Lead, desired_distance: f64, level: i32) -> f64 {
    let scale = strength_scale(level);
    if scale <= 0.0 {
        return 0.0;
    }
    let closing = lead.status
        && lead.d_rel < desired_distance
        && lead.v_lead - v_ego < -CLOSING_SPEED
        && lead.a_lead_k <= LEAD_ACCEL_MAX;
    if !closing {
        return 0.0;
    }
    let short_gap =
        lead.radar && lead.d_rel < TIME_GAP * v_ego && lead.v_lead - v_ego < -HIGHWAY_CLOSING_SPEED;
    let extra = TF_EXTRA * scale;
    if short_gap {
        extra
    } else {
        extra * speed_fade(v_ego)
    }
}

pub fn ramp_extra(extra: f64, request: f64, dt: f64) -> f64 {
    if request > extra {
        request.min(extra + RISE_RATE * dt)
    } else {
        request.max(extra - FALL_RATE * dt)
    }
}

pub fn obstacle_cost_factor(extra: f64) -> f64 {
    1.0 + (OBSTACLE_COST_MAX - 1.0) * extra / TF_EXTRA
}

pub fn a_change_cost_factor(v_ego: f64, lead: &Lead, base_cost: f64) -> f64 {
    a_change_cost_factor_scaled(v_ego, lead, base_cost, DEFAULT_STRENGTH)
}

pub fn a_change_cost_factor_scaled(v_ego: f64, lead: &Lead, base_cost: f64, level: i32) -> f64 {
    if level.clamp(0, 10) == 0 || !(lead.status && lead.a_lead_k < LEAD_BRAKING_ACCEL) {
        return 1.0;
    }
    let cost = braking_a_change_cost(level);
    1.0 - speed_fade(v_ego) * (1.0 - cost / base_cost)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lead(d_rel: f64, v_lead: f64, a_lead_k: f64, radar: bool) -> Lead {
        Lead {
            status: true,
            radar,
            d_rel,
            v_lead,
            a_lead_k,
            ..Lead::default()
        }
    }

    #[test]
    fn speed_fade_bounds() {
        assert_eq!(speed_fade(0.0), 1.0);
        assert_eq!(speed_fade(45.0 / 3.6), 1.0);
        assert!((speed_fade(55.0 / 3.6) - 0.5).abs() < 1e-9);
        assert_eq!(speed_fade(65.0 / 3.6), 0.0);
        assert_eq!(speed_fade(100.0 / 3.6), 0.0);
    }

    #[test]
    fn highway_short_gap_bypasses_speed_fade_only_for_radar() {
        let v = 85.0 / 3.6;
        let d = 0.5 * v;
        let radar_lead = lead(d, v - 1.5, -0.5, true);
        let vision_lead = lead(d, v - 1.5, -0.5, false);
        assert_eq!(tf_extra_request(v, &radar_lead, d + 10.0), TF_EXTRA);
        assert_eq!(tf_extra_request(v, &vision_lead, d + 10.0), 0.0);
    }

    #[test]
    fn ramp_and_cost_factors() {
        let up = ramp_extra(0.0, TF_EXTRA, 0.05);
        assert!((up - 0.03).abs() < 1e-9);
        let down = ramp_extra(0.1, 0.0, 0.05);
        assert!((down - 0.095).abs() < 1e-9);
        assert!((obstacle_cost_factor(0.0) - 1.0).abs() < 1e-9);
        assert!((obstacle_cost_factor(TF_EXTRA) - OBSTACLE_COST_MAX).abs() < 1e-9);
        let braking = lead(10.0, 5.0, -1.0, true);
        assert!((a_change_cost_factor(10.0, &braking, 200.0) - 0.25).abs() < 1e-9);
    }

    #[test]
    fn strength_scale_matches_baseline_at_5_and_bounds_at_0_and_10() {
        let closing = lead(8.0, 5.0, -1.0, true);
        assert_eq!(tf_extra_request_scaled(10.0, &closing, 15.0, 0), 0.0);
        assert!((tf_extra_request_scaled(10.0, &closing, 15.0, 1) - 0.06).abs() < 1e-9);
        assert!((tf_extra_request_scaled(10.0, &closing, 15.0, 5) - TF_EXTRA).abs() < 1e-9);
        assert!((tf_extra_request_scaled(10.0, &closing, 15.0, 10) - 0.6).abs() < 1e-9);
        assert!((obstacle_cost_factor(0.6) - 7.0).abs() < 1e-9);
        assert_eq!(a_change_cost_factor_scaled(10.0, &closing, 200.0, 0), 1.0);
        assert!((a_change_cost_factor_scaled(10.0, &closing, 200.0, 5) - 0.25).abs() < 1e-9);
        assert!((a_change_cost_factor_scaled(10.0, &closing, 200.0, 10) - 0.10).abs() < 1e-9);
    }

    // Scenarios of joongyu01 `controls/tests/test_lead_close_brake.py`.
    const KPH: f64 = 1.0 / 3.6;

    fn near(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
    }

    #[test]
    fn request_when_closing_inside_follow_distance() {
        let v = 40.0 * KPH;
        let closing = lead(8.0, v - 0.5, 0.0, true);
        assert_eq!(tf_extra_request(v, &closing, 10.0), TF_EXTRA);
    }

    #[test]
    fn no_request() {
        let v = 40.0 * KPH;
        for ahead in [
            // outside the follow distance
            lead(10.5, v - 0.5, 0.0, true),
            // not closing fast enough
            lead(8.0, v - 0.2, 0.0, true),
            // lead pulling away: acceleration is left alone
            lead(8.0, v - 0.5, 0.5, true),
            Lead {
                status: false,
                ..lead(8.0, v - 0.5, 0.0, true)
            },
        ] {
            assert_eq!(tf_extra_request(v, &ahead, 10.0), 0.0);
        }
    }

    #[test]
    fn linear_speed_fade() {
        // gentle closing (0.5 m/s, wide gap): full up to 45 km/h, linear to
        // none at 65 km/h
        for (kph, scale) in [
            (30.0, 1.0),
            (45.0, 1.0),
            (55.0, 0.5),
            (65.0, 0.0),
            (100.0, 0.0),
        ] {
            let v = kph * KPH;
            let closing = lead(8.0, v - 0.5, 0.0, true);
            near(tf_extra_request(v, &closing, 30.0), TF_EXTRA * scale);
            let braking = lead(8.0, 10.0, -1.0, true);
            near(a_change_cost_factor(v, &braking, 200.), 1.0 - scale * 0.75);
        }
    }

    #[test]
    fn ramps_and_obstacle_weight_follow_extra() {
        let dt = 0.05;
        near(ramp_extra(0.0, 0.3, dt), 0.03); // rises 0.6 s/s
        near(ramp_extra(0.3, 0.0, dt), 0.295); // falls 0.1 s/s
        near(ramp_extra(0.29, 0.3, dt), 0.3);
        assert_eq!(obstacle_cost_factor(0.0), 1.0);
        assert_eq!(obstacle_cost_factor(TF_EXTRA), OBSTACLE_COST_MAX);
        near(
            obstacle_cost_factor(TF_EXTRA / 2.0),
            1.0 + (OBSTACLE_COST_MAX - 1.0) / 2.0,
        );
    }

    #[test]
    fn a_change_cost_only_while_lead_brakes() {
        let v = 30.0 * KPH;
        let easing = lead(8.0, 10.0, -0.4, true);
        assert_eq!(a_change_cost_factor(v, &easing, 200.), 1.0);
        let braking = lead(8.0, 10.0, -1.0, true);
        let gone = Lead {
            status: false,
            ..braking
        };
        assert_eq!(a_change_cost_factor(v, &gone, 200.), 1.0);
        near(
            a_change_cost_factor(v, &braking, 200.) * 200.,
            BRAKING_A_CHANGE_COST,
        );
    }

    #[test]
    fn strength_scales_extra_time_and_change_cost() {
        let v = 40.0 * KPH;
        let braking = lead(8.0, v - 0.5, -1.0, true);
        let short_gap = lead(10.0, 85.0 * KPH - 1.5, -1.0, true);
        for (strength, tf_extra, change_factor) in [
            (0, 0.0, 1.0),
            (1, 0.06, 0.85),
            (5, 0.3, 0.25),
            (10, 0.6, 0.1),
        ] {
            near(
                tf_extra_request_scaled(v, &braking, 10.0, strength),
                tf_extra,
            );
            near(
                tf_extra_request_scaled(85.0 * KPH, &short_gap, 30.0, strength),
                tf_extra,
            );
            near(
                a_change_cost_factor_scaled(v, &braking, 200., strength),
                change_factor,
            );
        }
    }

    #[test]
    fn highway_short_gap_recorded() {
        // 11-08 21:25:28.5 (route 00000089 seg14): 0.5 s gap setting, lead
        // braking, no extra before the short-gap branch
        let v = 79.7 * KPH;
        let braking = lead(14.3, v - 1.53, -0.5, true);
        assert_eq!(tf_extra_request(v, &braking, 28.4), TF_EXTRA);
    }

    #[test]
    fn highway_short_gap_boundaries() {
        let v = 85.0 * KPH;
        for (d_rel, v_rel, expected) in [
            (0.9 * v - 0.1, -1.5, TF_EXTRA),
            // TIME_GAP
            (0.9 * v + 0.1, -1.5, 0.0),
            (18.0, -1.1, TF_EXTRA),
            // HIGHWAY_CLOSING_SPEED
            (18.0, -0.9, 0.0),
        ] {
            let ahead = lead(d_rel, v + v_rel, -0.4, true);
            assert_eq!(tf_extra_request(v, &ahead, 40.0), expected);
        }
    }

    #[test]
    fn short_gap_ignores_fade_band() {
        let v = 55.0 * KPH;
        near(speed_fade(v), 0.5);
        let closing = lead(10.0, v - 1.5, 0.0, true);
        assert_eq!(tf_extra_request(v, &closing, 30.0), TF_EXTRA);
    }

    #[test]
    fn highway_cut_in_recorded_unchanged() {
        // 11-08 22:21:59 (route 0000008b seg7): faster car cut in at 8.2 m,
        // then one vision-only lead frame
        let v = 97.4 * KPH;
        let cut_in = lead(8.2, v + 0.29, -0.02, true);
        assert_eq!(tf_extra_request(v, &cut_in, 40.2), 0.0);
        let vision = lead(23.6, v - 1.38, 0.01, false);
        assert_eq!(tf_extra_request(v, &vision, 57.7), 0.0);
    }

    #[test]
    fn strongest_setting_ramps_to_double_extra_and_weight() {
        // The pure part of joongyu01
        // test_zero_stop_strength_clears_existing_mpc_extra: 21 MPC updates
        // at strength 10 behind a braking lead 4 m ahead.
        let closing = lead(4.0, 7.0, -1.0, true);
        let mut extra = 0.0;
        for _ in 0..21 {
            let request = tf_extra_request_scaled(10.0, &closing, 15.0, 10);
            extra = ramp_extra(extra, request, 0.05);
        }
        near(extra, 0.6);
        near(obstacle_cost_factor(extra), 7.0);
    }
}
