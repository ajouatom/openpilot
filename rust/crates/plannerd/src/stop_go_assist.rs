//! Low-speed stop & go corrections on the planner's output acceleration
//! (`StopGoLongAssist`: 1 stop guard, 2 also departure go, 3 also soft stop).
//!
//! Ported from `joongyu01/carrot-wip-dev` (`openpilot/selfdrive/controls/lib/stop_go_assist.py`),
//! extended with 0..=10 `StopGoStopStrength` and `StopGoStartStrength` (`5` = 100% baseline).

use crate::lead::Lead;

pub const LOW_SPEED: f64 = 3.0;
pub const STOP_GUARD_LEAD_SPEED: f64 = 0.3;
pub const STOP_GUARD_MIN_ACCEL: f64 = -1.5;
pub const STOP_GUARD_MIN_GAP: f64 = 0.2;

pub const SOFT_SPEED: f64 = 2.0;
pub const SOFT_END_SPEED: f64 = 0.5;
pub const SOFT_END_ACCEL: f64 = -0.5;
pub const SOFT_MIN_GAP: f64 = 2.5;

pub const DEPART_WINDOW: f64 = 3.0;
pub const DEPART_ACCEL: f64 = 1.2;
pub const DEPART_LEAD_DV: f64 = 0.3;
pub const DEPART_LEAD_ACCEL: f64 = 0.1;
pub const DEPART_MIN_GAP: f64 = 2.5;
pub const DEFAULT_STRENGTH: i32 = 5;

pub fn stop_guard_min_accel(level: i32) -> f64 {
    let clamped = level.clamp(0, 10);
    if clamped == 0 {
        0.0
    } else {
        -0.5 - 0.2 * f64::from(clamped)
    }
}

pub fn depart_accel(level: i32) -> f64 {
    let clamped = level.clamp(0, 10);
    if clamped == 0 {
        0.0
    } else {
        0.2 + 0.2 * f64::from(clamped)
    }
}

fn stopped_lead(a_target: f64, v_ego: f64, lead: &Lead, top_speed: f64) -> bool {
    0.1 < v_ego
        && v_ego < top_speed
        && a_target <= 0.0
        && lead.status
        && lead.v_lead.abs() < STOP_GUARD_LEAD_SPEED
}

fn stop_accel(v_ego: f64, lead: &Lead, stop_distance: f64) -> f64 {
    -(v_ego * v_ego) / (2.0 * (lead.d_rel - stop_distance).max(STOP_GUARD_MIN_GAP))
}

pub fn stop_guard(a_target: f64, v_ego: f64, lead: &Lead, stop_distance: f64) -> f64 {
    stop_guard_scaled(a_target, v_ego, lead, stop_distance, DEFAULT_STRENGTH)
}

pub fn stop_guard_scaled(
    a_target: f64,
    v_ego: f64,
    lead: &Lead,
    stop_distance: f64,
    level: i32,
) -> f64 {
    if level.clamp(0, 10) == 0 || !stopped_lead(a_target, v_ego, lead, LOW_SPEED) {
        return a_target;
    }
    let min_accel = stop_guard_min_accel(level);
    a_target.min(min_accel.max(stop_accel(v_ego, lead, stop_distance)))
}

pub fn soft_stop(a_target: f64, v_ego: f64, lead: &Lead) -> f64 {
    if !stopped_lead(a_target, v_ego, lead, SOFT_SPEED)
        || lead.d_rel - SOFT_MIN_GAP <= STOP_GUARD_MIN_GAP
    {
        return a_target;
    }
    let frac = ((v_ego - SOFT_END_SPEED) / (SOFT_SPEED - SOFT_END_SPEED)).clamp(0.0, 1.0);
    let floor = SOFT_END_ACCEL + (STOP_GUARD_MIN_ACCEL - SOFT_END_ACCEL) * frac;
    a_target.max(floor.min(stop_accel(v_ego, lead, SOFT_MIN_GAP)))
}

pub fn departure_go(v_ego: f64, lead: &Lead, since_standstill: f64, track_stable: bool) -> bool {
    since_standstill <= DEPART_WINDOW
        && v_ego < LOW_SPEED
        && track_stable
        && lead.status
        && lead.radar
        && lead.v_lead - v_ego > DEPART_LEAD_DV
        && lead.a_lead_k > DEPART_LEAD_ACCEL
        && lead.d_rel > DEPART_MIN_GAP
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
    fn stop_guard_strengthens_weak_low_speed_braking() {
        let stopped = lead(7.0, 0.0, 0.0, true);
        let out = stop_guard(-0.2, 2.0, &stopped, 5.0);
        assert!((out - -1.0).abs() < 1e-9);
        assert_eq!(stop_guard(-1.4, 2.0, &stopped, 5.0), -1.4);
    }

    #[test]
    fn stop_guard_and_depart_accel_scale_0_to_10() {
        assert_eq!(stop_guard_min_accel(0), 0.0);
        assert!((stop_guard_min_accel(1) - -0.7).abs() < 1e-9);
        assert!((stop_guard_min_accel(5) - STOP_GUARD_MIN_ACCEL).abs() < 1e-9);
        assert!((stop_guard_min_accel(10) - -2.5).abs() < 1e-9);

        let tight = lead(5.5, 0.0, 0.0, true);
        assert_eq!(stop_guard_scaled(-0.2, 2.0, &tight, 5.0, 0), -0.2);
        assert!((stop_guard_scaled(-0.2, 2.0, &tight, 5.0, 5) - -1.5).abs() < 1e-9);
        assert!((stop_guard_scaled(-0.2, 2.0, &tight, 5.0, 10) - -2.5).abs() < 1e-9);

        assert_eq!(depart_accel(0), 0.0);
        assert!((depart_accel(1) - 0.4).abs() < 1e-9);
        assert!((depart_accel(5) - DEPART_ACCEL).abs() < 1e-9);
        assert!((depart_accel(10) - 2.2).abs() < 1e-9);
    }

    #[test]
    fn soft_stop_eases_but_respects_min_gap() {
        let stopped = lead(5.0, 0.0, 0.0, true);
        let out = soft_stop(-1.2, 0.5, &stopped);
        assert!((out - SOFT_END_ACCEL).abs() < 1e-9);
        let close = lead(2.6, 0.0, 0.0, true);
        assert_eq!(soft_stop(-1.2, 0.5, &close), -1.2);
    }

    #[test]
    fn departure_go_requires_stable_radar_lead_pulling_away() {
        let moving = lead(3.5, 1.0, 0.2, true);
        assert!(departure_go(0.0, &moving, 0.5, true));
        assert!(!departure_go(0.0, &moving, 0.5, false));
        assert!(!departure_go(0.0, &moving, 3.5, true));
        let vision = lead(3.5, 1.0, 0.2, false);
        assert!(!departure_go(0.0, &vision, 0.5, true));
    }
}
