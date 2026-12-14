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
}
