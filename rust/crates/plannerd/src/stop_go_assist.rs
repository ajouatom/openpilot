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
/// How far the guard's stop point may slide past the stop distance.
pub const STOP_SLIDE: f64 = 0.5;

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

fn stop_accel(v_ego: f64, room: f64) -> f64 {
    -(v_ego * v_ego) / (2.0 * room.max(STOP_GUARD_MIN_GAP))
}

/// Room to the guard's stop point: the stop distance. Where that is no longer
/// reachable, the point slides on toward the soft stop's minimum gap, by a
/// third of what is left and at most `STOP_SLIDE`. The guard used to keep
/// aiming at a point behind the car there and asked for its full braking,
/// against the soft stop, which plans to end between the two (IONIQ 5 PE
/// route 00000068 25:49: the lead settles 3.7 m ahead at 0.6 m/s and the
/// target steps -0.30 -> -0.57).
fn guard_room(lead: &Lead, stop_distance: f64) -> f64 {
    let slide = ((lead.d_rel - SOFT_MIN_GAP) / 3.0).min(STOP_SLIDE);
    (lead.d_rel - stop_distance).max(slide)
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
    a_target.min(min_accel.max(stop_accel(v_ego, guard_room(lead, stop_distance))))
}

pub fn soft_stop(a_target: f64, v_ego: f64, lead: &Lead) -> f64 {
    if !stopped_lead(a_target, v_ego, lead, SOFT_SPEED)
        || lead.d_rel - SOFT_MIN_GAP <= STOP_GUARD_MIN_GAP
    {
        return a_target;
    }
    let frac = ((v_ego - SOFT_END_SPEED) / (SOFT_SPEED - SOFT_END_SPEED)).clamp(0.0, 1.0);
    let floor = SOFT_END_ACCEL + (STOP_GUARD_MIN_ACCEL - SOFT_END_ACCEL) * frac;
    a_target.max(floor.min(stop_accel(v_ego, lead.d_rel - SOFT_MIN_GAP)))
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

/// What `LongitudinalPlanner.apply_stop_go_assist` reads
/// (joongyu01 `longitudinal_planner.py`).
#[derive(Clone, Copy, Debug)]
pub struct Hook<'a> {
    /// `StopGoLongAssist`.
    pub mode: i32,
    pub stop_strength: i32,
    pub start_strength: i32,
    /// Reset, not ACC, a pedal, soft hold or a lane change.
    pub blocked: bool,
    /// The plan is constrained by leadOne only: no forced deceleration, MPC
    /// source lead0 and no leadTwo. Other obstacles keep their braking.
    pub allow_relax: bool,
    /// e2eStop/e2eStopped, a red light (`CarrotPlanner::departure_red`) or a
    /// stop line: no go toward it.
    pub signal_stop: bool,
    pub lead: &'a Lead,
    pub v_ego: f64,
    pub stop_distance: f64,
    pub v_cruise: f64,
    pub accel_max: f64,
    pub since_standstill: f64,
    pub track_stable: bool,
    pub dt: f64,
}

/// The planner outputs the hook corrects.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Output {
    pub a_target: f64,
    pub v_target_now: f64,
    pub a_desired: f64,
    pub should_stop: bool,
}

pub fn apply(hook: &Hook<'_>, mut out: Output) -> Output {
    // Stop strength 0 turns the whole assist off: the departure boost is only
    // allowed together with the stop guard.
    if hook.mode <= 0 || hook.stop_strength == 0 || hook.blocked {
        return out;
    }
    let mut a_target = stop_guard_scaled(
        out.a_target,
        hook.v_ego,
        hook.lead,
        hook.stop_distance,
        hook.stop_strength,
    );
    if hook.mode >= 3 && hook.allow_relax {
        a_target = soft_stop(a_target, hook.v_ego, hook.lead);
    }
    // A lead pulling away overrides the MPC's own shouldStop, which holds the
    // car while the gap is under the stop distance.
    if hook.mode >= 2
        && hook.start_strength > 0
        && hook.allow_relax
        && hook.v_cruise > hook.v_ego
        && hook.accel_max > 0.0
        && !hook.signal_stop
        && departure_go(
            hook.v_ego,
            hook.lead,
            hook.since_standstill,
            hook.track_stable,
        )
    {
        out.should_stop = false;
        let cap = depart_accel(hook.start_strength)
            .min(hook.accel_max)
            .min((hook.v_cruise - hook.v_ego) / hook.dt);
        a_target = a_target.max(cap);
    }
    if a_target != out.a_target {
        // Keep the PID speed term and the next MPC start from undoing the correction.
        let v_next = (hook.v_ego + a_target * hook.dt).max(0.0);
        if a_target < out.a_target {
            out.v_target_now = out.v_target_now.min(v_next);
            out.a_desired = out.a_desired.min(a_target);
        } else {
            out.v_target_now = out.v_target_now.max(v_next);
            out.a_desired = out.a_desired.max(a_target);
        }
        out.a_target = a_target;
    }
    out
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

    // Scenarios of joongyu01 `controls/tests/test_stop_go_assist.py`.
    const STOP: f64 = 4.3;
    const MIN: f64 = SOFT_MIN_GAP;

    fn stopped(d_rel: f64) -> Lead {
        lead(d_rel, 0.0, 0.0, true)
    }

    fn no_lead(d_rel: f64) -> Lead {
        Lead {
            status: false,
            ..stopped(d_rel)
        }
    }

    fn near(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
    }

    #[test]
    fn stop_guard_brakes_to_stop_distance() {
        // 0.9 m/s with 0.58 m left needs -0.7; the MPC only asked for -0.3.
        near(
            stop_guard(-0.3, 0.9, &stopped(STOP + 0.58), STOP),
            -0.9 * 0.9 / (2.0 * 0.58),
        );
    }

    /// One stop point for the guard: the stop distance, sliding on by at most
    /// `STOP_SLIDE`, and never past the soft stop's minimum gap.
    #[test]
    fn guard_stop_point_slides_without_a_step() {
        for stop in [4.0, STOP, 5.5] {
            let mut previous = guard_room(&stopped(12.0), stop);
            for cm in (270..1200).rev() {
                let gap = f64::from(cm) / 100.0;
                let room = guard_room(&stopped(gap), stop);
                assert!((0.0..=0.0101).contains(&(previous - room)), "{gap}");
                assert!(room <= gap - MIN + 1e-9, "{gap}: past the minimum gap");
                assert!(room <= (gap - stop).max(0.0) + STOP_SLIDE + 1e-9, "{gap}");
                if gap >= stop + STOP_SLIDE {
                    near(room, gap - stop);
                }
                previous = room;
            }
        }
    }

    /// IONIQ 5 PE route 00000068 25:49: the lead settles 3.7 m ahead of a
    /// 0.6 m/s crawl. The correction stops short of the soft stop's floor
    /// (-0.57, where the two used to meet) and still ends over 2.5 m.
    #[test]
    fn guard_and_soft_stop_agree_inside_the_stop_distance() {
        let ahead = stopped(3.7);
        let guarded = stop_guard(-0.3, 0.6, &ahead, 4.0);
        near(guarded, -0.45);
        near(soft_stop(guarded, 0.6, &ahead), guarded);
        // Too fast for the slid stop point: the soft floor still decides.
        let fast = stop_guard(-0.3, 1.0, &ahead, 4.0);
        near(fast, -1.25);
        near(soft_stop(fast, 1.0, &ahead), -0.5 - 0.5 / 1.5);
    }

    #[test]
    fn stop_guard_conditions() {
        for (a_target, v_ego, ahead, expected) in [
            // already inside the stop distance: capped
            (-0.3, 0.9, stopped(STOP - 1.0), -1.5),
            // never weakens stronger braking
            (-2.0, 0.9, stopped(STOP + 0.58), -2.0),
            // does not create braking the planner did not ask for
            (0.2, 0.9, stopped(STOP + 0.58), 0.2),
            // above the low-speed range
            (-0.3, 3.5, stopped(STOP + 0.58), -0.3),
            // standstill
            (-0.3, 0.05, stopped(STOP + 0.58), -0.3),
            // lead still moving
            (-0.3, 0.9, lead(STOP + 0.58, 0.5, 0.0, true), -0.3),
            (-0.3, 0.9, no_lead(STOP + 0.58), -0.3),
        ] {
            near(stop_guard(a_target, v_ego, &ahead, STOP), expected);
        }
    }

    #[test]
    fn soft_stop_eases_the_last_metre_when_there_is_room() {
        // -1.2 at StopReq was a jolt. With room the decel eases to -0.5 at
        // 0.5 m/s and -1.0 at 1.25 m/s.
        near(soft_stop(-1.2, 0.5, &stopped(STOP + 1.0)), -0.5);
        near(soft_stop(-1.4, 1.25, &stopped(STOP + 2.0)), -1.0);
        // 0.74 m/s, 2.93 m from the stopped lead (inside the stop distance):
        // -1.43 is eased and the car stops ~2.5 m behind it.
        near(soft_stop(-1.43, 0.74, &stopped(2.93)), -0.5 - 0.24 / 1.5);
    }

    #[test]
    fn soft_stop_conditions() {
        for (a_target, v_ego, ahead, expected) in [
            // no room left before the minimum gap: full braking
            (-1.5, 1.0, stopped(MIN + 0.1), -1.5),
            // little room: eases only to what still stops at the minimum gap
            (-1.5, 1.0, stopped(MIN + 0.4), -1.0 / (2.0 * 0.4)),
            // never strengthens (the guard does)
            (-0.3, 1.0, stopped(MIN + 0.4), -0.3),
            // already gentle
            (-0.4, 0.5, stopped(STOP + 1.0), -0.4),
            // above the soft range: the guard's job
            (-1.2, 2.5, stopped(STOP + 3.0), -1.2),
            // lead still moving
            (-1.2, 0.5, lead(STOP + 1.0, 0.5, 0.0, true), -1.2),
            // no lead (red light): untouched
            (-1.2, 0.5, no_lead(STOP + 1.0), -1.2),
        ] {
            near(soft_stop(a_target, v_ego, &ahead), expected);
        }
    }

    #[test]
    fn soft_stop_closed_loop_keeps_the_minimum_gap() {
        // Stopped lead from 3 m/s with guard + soft stop: a planner that
        // brakes -1.5 only in the last 2 m ("late"), or -0.8 throughout.
        for late in [true, false] {
            for gap in [2.0, 3.0, 4.5, 6.0] {
                let (mut v, mut d, dt) = (3.0_f64, STOP + gap, 0.01);
                let mut at_stop_req = None;
                while v > 0.05 {
                    let a_plan = if !late {
                        -0.8
                    } else if d - STOP < 2.0 {
                        -1.5
                    } else {
                        -0.5
                    };
                    let ahead = stopped(d);
                    let a = soft_stop(stop_guard(a_plan, v, &ahead, STOP), v, &ahead);
                    if v < 0.7 && at_stop_req.is_none() {
                        // decel when StopReq starts: the car carries it into the stop
                        at_stop_req = Some(a);
                    }
                    (v, d) = ((v + a * dt).max(0.0), d - v * dt);
                }
                assert!(d > MIN - 0.1, "{late} {gap}: {d}");
                assert!(at_stop_req.unwrap() >= -0.7, "{late} {gap}");
            }
        }
    }

    #[test]
    fn departure_go_toward_a_lead_pulling_away() {
        // Lead creeping away at aLeadK 0.2 with the gap 3.3 m under the 4.0 m
        // stop distance.
        assert!(departure_go(0.0, &lead(3.3, 0.4, 0.2, true), 0.0, true));
    }

    #[test]
    fn departure_go_conditions() {
        let pulling_away = lead(3.3, 0.5, 0.6, true);
        assert!(departure_go(0.0, &pulling_away, 0.5, true));
        assert!(!departure_go(0.0, &pulling_away, 3.5, true));
        assert!(!departure_go(3.0, &pulling_away, 0.5, true));
        assert!(!departure_go(0.0, &pulling_away, 0.5, false));
        for ahead in [
            // lead not faster enough
            lead(3.3, 0.2, 0.6, true),
            // lead not accelerating
            lead(3.3, 0.5, 0.05, true),
            // too close even for a lead pulling away
            lead(2.4, 0.5, 0.6, true),
            // vision lead
            lead(3.3, 0.5, 0.6, false),
        ] {
            assert!(!departure_go(0.0, &ahead, 0.5, true));
        }
    }

    /// `run_hook` of the Python test: 0.55 s after standstill, stopped ego
    /// behind a tracked radar lead pulling away at 3.9 m.
    struct Run {
        mode: i32,
        stop_strength: i32,
        start_strength: i32,
        blocked: bool,
        allow_relax: bool,
        signal_stop: bool,
        should_stop: bool,
        v: f64,
        a: f64,
        lead: Lead,
        v_cruise: f64,
        accel_max: f64,
    }

    impl Run {
        fn new(mode: i32) -> Self {
            Self {
                mode,
                stop_strength: 5,
                start_strength: 5,
                blocked: false,
                allow_relax: true,
                signal_stop: false,
                should_stop: false,
                v: 0.0,
                a: 0.2,
                lead: lead(3.9, 0.5, 0.6, true),
                v_cruise: 10.0,
                accel_max: 1.65,
            }
        }

        fn go(&self) -> Output {
            apply(
                &Hook {
                    mode: self.mode,
                    stop_strength: self.stop_strength,
                    start_strength: self.start_strength,
                    blocked: self.blocked,
                    allow_relax: self.allow_relax,
                    signal_stop: self.signal_stop,
                    lead: &self.lead,
                    v_ego: self.v,
                    stop_distance: STOP,
                    v_cruise: self.v_cruise,
                    accel_max: self.accel_max,
                    since_standstill: 0.55,
                    track_stable: true,
                    dt: 0.05,
                },
                Output {
                    a_target: self.a,
                    v_target_now: self.v,
                    a_desired: self.a,
                    should_stop: self.should_stop,
                },
            )
        }
    }

    #[test]
    fn hook_departure_go_and_pid_target() {
        let out = Run::new(2).go();
        near(out.a_target, 1.2);
        near(out.a_desired, 1.2);
        near(out.v_target_now, 1.2 * 0.05);
    }

    #[test]
    fn hook_departure_overrides_the_mpc_stop_inside_the_stop_distance() {
        let out = Run {
            should_stop: true,
            a: 0.0,
            lead: lead(3.3, 0.4, 0.2, true),
            ..Run::new(2)
        }
        .go();
        assert!(!out.should_stop);
        near(out.a_target, 1.2);
    }

    #[test]
    fn hook_departure_gates() {
        for run in [
            Run::new(0),
            Run::new(1),
            // red light, e2eStop or e2eStopped
            Run {
                signal_stop: true,
                ..Run::new(2)
            },
            Run {
                stop_strength: 0,
                start_strength: 10,
                ..Run::new(3)
            },
            Run {
                start_strength: 0,
                ..Run::new(2)
            },
            // gas or brake
            Run {
                blocked: true,
                ..Run::new(2)
            },
        ] {
            let out = Run {
                should_stop: true,
                ..run
            }
            .go();
            assert_eq!(out.a_target, 0.2);
            assert!(out.should_stop);
        }
    }

    #[test]
    fn hook_stop_guard_lowers_pid_target() {
        let out = Run {
            v: 0.9,
            a: -0.3,
            lead: stopped(STOP + 0.58),
            ..Run::new(1)
        }
        .go();
        near(out.a_target, -0.81 / 1.16);
        assert_eq!(out.a_desired, out.a_target);
        assert!(out.v_target_now <= 0.9);
    }

    #[test]
    fn hook_soft_stop_only_at_level_3() {
        for (mode, expected) in [(1, -1.2), (2, -1.2), (3, -0.5)] {
            let out = Run {
                v: 0.5,
                a: -1.2,
                lead: stopped(STOP + 1.0),
                ..Run::new(mode)
            }
            .go();
            near(out.a_target, expected);
            near(out.a_desired, expected);
        }
    }

    #[test]
    fn hook_boost_mode_also_guards() {
        let out = Run {
            v: 0.9,
            a: -0.3,
            lead: stopped(STOP + 0.58),
            ..Run::new(2)
        }
        .go();
        near(out.a_target, -0.81 / 1.16);
    }

    #[test]
    fn departure_preserves_other_stop_constraints() {
        for run in [
            // forced deceleration, an MPC source other than lead0, a second lead
            Run {
                allow_relax: false,
                ..Run::new(2)
            },
            Run {
                v_cruise: 0.0,
                ..Run::new(2)
            },
            Run {
                accel_max: 0.0,
                ..Run::new(2)
            },
        ] {
            let out = Run {
                a: -0.4,
                should_stop: true,
                ..run
            }
            .go();
            assert_eq!(out.a_target, -0.4);
            assert!(out.should_stop);
        }
    }

    #[test]
    fn soft_stop_preserves_other_braking_constraints() {
        let out = Run {
            allow_relax: false,
            v: 0.5,
            a: -1.2,
            lead: stopped(STOP + 1.0),
            ..Run::new(3)
        }
        .go();
        assert_eq!(out.a_target, -1.2);
    }

    #[test]
    fn departure_respects_cruise_speed() {
        let out = Run {
            a: 0.0,
            v_cruise: 0.025,
            start_strength: 10,
            ..Run::new(2)
        }
        .go();
        near(out.a_target, 0.5);
    }

    #[test]
    fn departure_strength() {
        for (strength, expected) in [(1, 0.4), (5, 1.2), (10, 2.2)] {
            let depart = |accel_max| {
                Run {
                    a: 0.0,
                    start_strength: strength,
                    accel_max,
                    ..Run::new(2)
                }
                .go()
                .a_target
            };
            near(depart(2.5), expected);
            near(depart(0.3), 0.3);
        }
    }

    #[test]
    fn guard_when_lead_stops_after_departure() {
        for (strength, expected) in [(0, -0.2), (1, -0.7), (5, -1.5), (10, -2.5)] {
            let out = Run {
                v: 1.2,
                a: -0.2,
                lead: stopped(3.3),
                stop_strength: strength,
                start_strength: 10,
                ..Run::new(2)
            }
            .go();
            near(out.a_target, expected);
        }
    }

    #[test]
    fn zero_stop_strength_disables_soft_stop() {
        let out = Run {
            v: 0.5,
            a: -1.2,
            lead: stopped(STOP + 1.0),
            stop_strength: 0,
            ..Run::new(3)
        }
        .go();
        assert_eq!(out.a_target, -1.2);
    }
}
