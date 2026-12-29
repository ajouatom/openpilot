//! Low-speed stop & go limits on the acceleration in the MPC's plan
//! (`StopGoLongAssist`: 1 stop guard, 2 also departure go, 3 also soft stop).
//! The MPC gets them before it solves, so what it plans is what is published.
//!
//! Ported from `joongyu01/carrot-wip-dev` (`openpilot/selfdrive/controls/lib/stop_go_assist.py`),
//! extended with 0..=10 `StopGoStopStrength` and `StopGoStartStrength` (`5` = 100% baseline).

use crate::{
    lead::{Lead, TIMES},
    types::MpcSource,
};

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
pub const DEPART_LEAD_DV: f64 = 0.3;
pub const DEPART_LEAD_ACCEL: f64 = 0.1;
pub const DEPART_MIN_GAP: f64 = 2.5;

/// How far into the plan the limits reach: past the actuator delay. After that
/// the plan is the MPC's own.
const HORIZON: f64 = 0.7;
/// The limits leave the acceleration that the plan starts with at this jerk.
/// The target, which looks ahead by the actuator delay, still moves by a third
/// of a m/s2 in the first cycle.
const JERK: f64 = 1.0;
/// Seconds in which the guard's limit is reached where `JERK` takes longer. It
/// comes too late otherwise: behind a lead that stops again while the car still
/// speeds up, or when the car engages while it rolls at a stopped lead.
const GUARD_RISE: f64 = 0.3;
/// The guard holds the plan only where the stop needs more braking than this.
/// It never lets the target above zero, which is also its own condition: behind
/// a stopped lead that is still far it would not end, and the car would creep.
const GUARD_NEED: f64 = 0.2;
/// Seconds in which a departure stronger than the baseline builds up, so that
/// its strength is felt from the start.
const DEPART_RISE: f64 = 1.2;
/// Seconds in which a departure takes up the lead's speed: it fades out as the
/// two speeds meet, or as the lead brakes again.
const MATCH_TIME: f64 = 1.0;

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

fn stopped_lead(hook: &Hook<'_>, top_speed: f64) -> bool {
    0.1 < hook.v_ego
        && hook.v_ego < top_speed
        && hook.a_target <= 0.0
        && hook.lead.status
        && hook.lead.v_lead.abs() < STOP_GUARD_LEAD_SPEED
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

/// The most acceleration behind a stopped lead: what still stops at the guard's
/// stop point.
fn stop_guard(hook: &Hook<'_>) -> Option<f64> {
    let need = stop_accel(hook.v_ego, guard_room(hook.lead, hook.stop_distance));
    (stopped_lead(hook, LOW_SPEED) && need < -GUARD_NEED)
        .then(|| stop_guard_min_accel(hook.stop_strength).max(need))
}

/// The hardest braking of the last metre, where the minimum gap leaves room.
fn soft_stop(hook: &Hook<'_>) -> Option<f64> {
    let room = hook.lead.d_rel - SOFT_MIN_GAP;
    (stopped_lead(hook, SOFT_SPEED) && room > STOP_GUARD_MIN_GAP).then(|| {
        let frac = ((hook.v_ego - SOFT_END_SPEED) / (SOFT_SPEED - SOFT_END_SPEED)).clamp(0.0, 1.0);
        let floor = SOFT_END_ACCEL + (STOP_GUARD_MIN_ACCEL - SOFT_END_ACCEL) * frac;
        floor.min(stop_accel(hook.v_ego, room))
    })
}

/// Whether the car departs behind a lead that pulls away. `departing` keeps a
/// departure going while the lead is no longer ahead by the margins that start
/// one, and while the set speed is the nearer limit.
fn departs(hook: &Hook<'_>, source: MpcSource, departing: bool) -> bool {
    let lead = hook.lead;
    let dv = lead.v_lead - hook.v_ego;
    let ahead = if departing {
        matches!(source, MpcSource::Lead0 | MpcSource::Cruise) && dv > 0.0
    } else {
        source == MpcSource::Lead0 && dv > DEPART_LEAD_DV && lead.a_lead_k > DEPART_LEAD_ACCEL
    };
    hook.mode >= 2
        && hook.start_strength > 0
        && hook.lead_one_only
        && !hook.signal_stop
        && hook.since_standstill <= DEPART_WINDOW
        && hook.v_ego < LOW_SPEED.min(hook.v_cruise)
        && hook.track_stable
        && lead.status
        && lead.radar
        && lead.d_rel > DEPART_MIN_GAP
        && ahead
}

/// The least acceleration of a departure: it takes up the lead's speed, and
/// waits while the lead does not speed up.
fn departure_go(hook: &Hook<'_>) -> Option<f64> {
    let lead = hook.lead;
    let accel = depart_accel(hook.start_strength)
        .min((hook.v_cruise - hook.v_ego) / HORIZON)
        .min((lead.v_lead - hook.v_ego) / MATCH_TIME + lead.a_lead_k);
    (lead.a_lead_k > 0.0 && accel > 0.0).then_some(accel)
}

/// What the assist reads before the MPC solves.
#[derive(Clone, Copy, Debug)]
pub struct Hook<'a> {
    /// `StopGoLongAssist`.
    pub mode: i32,
    pub stop_strength: i32,
    pub start_strength: i32,
    /// Reset, not ACC, a pedal, soft hold or a lane change.
    pub blocked: bool,
    /// No forced deceleration and no leadTwo: only then may the car brake less
    /// or go.
    pub lead_one_only: bool,
    /// e2eStop/e2eStopped, a red light (`CarrotPlanner::departure_red`) or a
    /// stop line: no go toward it.
    pub signal_stop: bool,
    pub lead: &'a Lead,
    pub v_ego: f64,
    /// The published target of the cycle before.
    pub a_target: f64,
    pub stop_distance: f64,
    pub v_cruise: f64,
    pub since_standstill: f64,
    pub track_stable: bool,
}

/// Narrows the acceleration limits of the MPC stages (`[least, most, ..]`) to
/// what the assist asks for. `start` is the acceleration the plan starts with.
/// Returns whether a departure is under way, for the next cycle.
pub fn limit_stages(
    hook: &Hook<'_>,
    source: MpcSource,
    start: f64,
    departing: bool,
    stages: &mut [[f64; 8]; 13],
) -> bool {
    // Stop strength 0 turns the whole assist off: the departure boost is only
    // allowed together with the stop guard.
    if hook.mode <= 0 || hook.stop_strength == 0 || hook.blocked {
        return false;
    }
    let guard = stop_guard(hook);
    let soft = (hook.mode >= 3 && hook.lead_one_only && source == MpcSource::Lead0)
        .then(|| soft_stop(hook))
        .flatten();
    let departing = departs(hook, source, departing);
    let go = departing.then(|| departure_go(hook)).flatten();
    let go_jerk = JERK.max(depart_accel(hook.start_strength) / DEPART_RISE);
    for (stage, time) in stages.iter_mut().zip(TIMES).skip(1) {
        if time > HORIZON {
            break;
        }
        let [least, most, ..] = stage;
        // Not past the end of the stop: the speed may not go below zero there.
        if let Some(accel) = guard.filter(|a| hook.v_ego + a * time > 0.0) {
            let jerk = JERK.max((start - accel) / GUARD_RISE);
            *most = most.min(accel.max(start - jerk * time));
        }
        if let Some(accel) = soft {
            *least = least.max(accel.min(start + JERK * time));
            *most = most.max(*least);
        }
        if let Some(accel) = go.filter(|_| *most > 0.0) {
            *least = least.max(accel.min(*most).min(start.max(0.0) + go_jerk * time));
        }
    }
    departing
}

#[cfg(test)]
mod tests {
    use super::*;

    const STOP: f64 = 4.3;
    const LEAST: f64 = -4.0;
    const MOST: f64 = 1.65;

    fn lead(d_rel: f64, v_lead: f64, a_lead_k: f64) -> Lead {
        Lead {
            status: true,
            radar: true,
            d_rel,
            v_lead,
            a_lead_k,
            ..Lead::default()
        }
    }

    /// Braking at 0.3 m/s2 behind `lead`, which never left standstill.
    fn braking(lead: &Lead, v_ego: f64) -> Hook<'_> {
        Hook {
            mode: 3,
            stop_strength: 5,
            start_strength: 5,
            blocked: false,
            lead_one_only: true,
            signal_stop: false,
            lead,
            v_ego,
            a_target: -0.3,
            stop_distance: STOP,
            v_cruise: 10.0,
            since_standstill: f64::INFINITY,
            track_stable: true,
        }
    }

    /// Standing behind `lead`, 0.55 s after standstill was last seen.
    fn standing(lead: &Lead) -> Hook<'_> {
        Hook {
            a_target: 0.0,
            since_standstill: 0.55,
            ..braking(lead, 0.0)
        }
    }

    /// The limits of all stages and whether the car departs.
    fn limits(
        hook: &Hook<'_>,
        source: MpcSource,
        start: f64,
        departing: bool,
    ) -> ([[f64; 2]; 13], bool) {
        let mut stages = [[LEAST, MOST, 7., 7., 7., 7., 7., 7.]; 13];
        let departing = limit_stages(hook, source, start, departing, &mut stages);
        assert!(stages.iter().all(|row| row[2..] == [7.; 6]));
        (stages.map(|row| [row[0], row[1]]), departing)
    }

    /// The limits at the last stage of the horizon, far enough from `start`.
    fn settled(hook: &Hook<'_>, start: f64) -> [f64; 2] {
        limits(hook, MpcSource::Lead0, start, false).0[3]
    }

    fn near(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
    }

    const FREE: [f64; 2] = [LEAST, MOST];

    #[test]
    fn strengths_scale_0_to_10() {
        for (level, brake, go) in [
            (0, 0.0, 0.0),
            (1, -0.7, 0.4),
            (5, -1.5, 1.2),
            (10, -2.5, 2.2),
        ] {
            near(stop_guard_min_accel(level), brake);
            near(depart_accel(level), go);
        }
    }

    #[test]
    fn guard_limits_the_plan_to_a_stop_at_the_stop_distance() {
        let ahead = lead(STOP + 0.58, 0.0, 0.0);
        let hook = Hook {
            mode: 1,
            ..braking(&ahead, 0.9)
        };
        // It may only brake more, and leaves the plan after the horizon alone.
        let (rows, _) = limits(&hook, MpcSource::Lead0, -0.7, false);
        for (i, row) in rows.into_iter().enumerate() {
            let expected = if (1..=3).contains(&i) {
                -0.81 / 1.16
            } else {
                MOST
            };
            near(row[0], LEAST);
            near(row[1], expected);
        }
        // Any source: another obstacle does not take the guard away.
        assert_eq!(limits(&hook, MpcSource::Cruise, -0.7, false).0, rows);
    }

    #[test]
    fn limits_leave_the_present_acceleration_without_a_jump() {
        let ahead = lead(3.3, 0.0, 0.0);
        let hook = Hook {
            mode: 1,
            ..braking(&ahead, 1.2)
        };
        for (start, jerk) in [(-1.3, 1.0), (-0.3, 1.2 / 0.3)] {
            let (rows, _) = limits(&hook, MpcSource::Lead0, start, false);
            for i in 1..=3 {
                near(rows[i][1], (start - jerk * TIMES[i]).max(-1.5));
            }
        }
        let ahead = lead(STOP + 1.0, 0.0, 0.0);
        let (rows, _) = limits(&braking(&ahead, 0.6), MpcSource::Lead0, -1.5, false);
        for i in 1..=3 {
            near(rows[i][0], -1.5 + TIMES[i]);
        }
        let ahead = lead(3.9, 0.7, 0.9);
        for start in [-0.3, 0.0, 0.4] {
            let (rows, _) = limits(&standing(&ahead), MpcSource::Lead0, start, false);
            for i in 1..=3 {
                near(rows[i][0], start.max(0.0) + TIMES[i]);
            }
        }
    }

    #[test]
    fn guard_conditions() {
        let near_stop = lead(STOP + 0.58, 0.0, 0.0);
        for hook in [
            // above the low speed range, and standstill
            braking(&near_stop, 3.5),
            braking(&near_stop, 0.05),
            // the plan accelerates
            Hook {
                a_target: 0.1,
                ..braking(&near_stop, 0.9)
            },
            // off, by mode or by strength
            Hook {
                mode: 0,
                ..braking(&near_stop, 0.9)
            },
            Hook {
                stop_strength: 0,
                ..braking(&near_stop, 0.9)
            },
            Hook {
                blocked: true,
                ..braking(&near_stop, 0.9)
            },
            // lead still moving, or none
            braking(&lead(STOP + 0.58, 0.5, 0.0), 0.9),
            braking(
                &Lead {
                    status: false,
                    ..near_stop
                },
                0.9,
            ),
        ] {
            assert_eq!(settled(&hook, -1.0), FREE);
        }
    }

    #[test]
    fn guard_lets_the_car_close_up_behind_a_lead_that_stopped_far_ahead() {
        // route o0074 5/370.6: 0.9 m/s, 17 m. Held at zero, the car creeps up.
        for (gap, expected) in [(17.0, MOST), (STOP + 2.1, MOST), (STOP + 1.9, -0.81 / 3.8)] {
            let ahead = lead(gap, 0.0, 0.0);
            let hook = Hook {
                a_target: 0.0,
                ..braking(&ahead, 0.9)
            };
            near(settled(&hook, -0.3)[1], expected);
        }
    }

    #[test]
    fn guard_ends_where_the_speed_would_pass_zero() {
        let ahead = lead(2.0, 0.0, 0.0);
        let hook = Hook {
            mode: 1,
            ..braking(&ahead, 0.7)
        };
        // -1.225 m/s2 ends 0.7 m/s within the horizon.
        let (rows, _) = limits(&hook, MpcSource::Lead0, -1.0, false);
        let held = [1, 2, 3].map(|i| rows[i][1] < 0.0);
        assert_eq!(held, [1, 2, 3].map(|i| TIMES[i] < 0.7 / 1.225));
        assert!(held.contains(&true) && held.contains(&false));
    }

    #[test]
    fn guard_braking_is_capped_by_its_strength() {
        let ahead = lead(3.3, 0.0, 0.0);
        for (stop_strength, expected) in [(1, -0.7), (5, -1.5), (10, -2.5)] {
            let hook = Hook {
                mode: 1,
                stop_strength,
                ..braking(&ahead, 1.6)
            };
            near(settled(&hook, -3.0)[1], expected);
        }
    }

    #[test]
    fn guard_slides_its_stop_point_when_the_stop_distance_is_out_of_reach() {
        // IONIQ 5 PE route 00000068 25:49, stop distance 4.0 m.
        let ahead = lead(3.7, 0.0, 0.0);
        let hook = Hook {
            mode: 1,
            stop_distance: 4.0,
            ..braking(&ahead, 0.6)
        };
        near(settled(&hook, -0.5)[1], -0.36 / (2.0 * 0.4));
    }

    #[test]
    fn soft_stop_limits_the_braking_of_the_last_metre_when_there_is_room() {
        for (gap, v_ego, expected) in [
            (STOP + 1.0, 0.5, -0.5),
            (STOP + 2.0, 1.25, -1.0),
            // eases only to what still stops at the minimum gap
            (SOFT_MIN_GAP + 0.4, 1.0, -1.0 / 0.8),
            // inside the stop distance: soft stop over the guard
            (2.93, 0.74, -0.5 - 0.24 / 1.5),
        ] {
            let ahead = lead(gap, 0.0, 0.0);
            let [least, most] = settled(&braking(&ahead, v_ego), -1.0);
            near(least, expected);
            assert!(most >= least);
        }
    }

    #[test]
    fn soft_stop_conditions() {
        let roomy = lead(STOP + 1.0, 0.0, 0.0);
        let hook = braking(&roomy, 0.5);
        for (hook, source) in [
            (Hook { mode: 2, ..hook }, MpcSource::Lead0),
            // other obstacles keep their braking
            (
                Hook {
                    lead_one_only: false,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            (hook, MpcSource::E2e),
            // no room before the minimum gap
            (
                Hook {
                    lead: &lead(SOFT_MIN_GAP + 0.1, 0.0, 0.0),
                    ..hook
                },
                MpcSource::Lead0,
            ),
        ] {
            assert_eq!(limits(&hook, source, -1.2, false).0[3][0], LEAST);
        }
    }

    #[test]
    fn guard_and_soft_stop_end_between_the_minimum_gap_and_the_stop_distance() {
        // Stopped lead from 3 m/s, with a planner that brakes -1.5 only in the
        // last 2 m ("late"), or -0.8 throughout.
        for late in [true, false] {
            for gap in [2.0, 3.0, 4.5, 6.0] {
                let (mut v, mut d, mut a, dt) = (3.0_f64, STOP + gap, -0.5_f64, 0.05);
                while v > 0.05 {
                    let plan: f64 = if !late {
                        -0.8
                    } else if d - STOP < 2.0 {
                        -1.5
                    } else {
                        -0.5
                    };
                    let ahead = lead(d, 0.0, 0.0);
                    let [least, most] = settled(
                        &Hook {
                            a_target: a,
                            ..braking(&ahead, v)
                        },
                        a,
                    );
                    a = plan.min(most).max(least);
                    (v, d) = ((v + a * dt).max(0.0), d - v * dt);
                }
                assert!(d > SOFT_MIN_GAP - 0.1, "{late} {gap}: {d}");
            }
        }
    }

    #[test]
    fn departure_takes_up_the_speed_of_a_lead_that_pulls_away() {
        // Inside the 4.3 m stop distance, where the MPC itself waits.
        for (v_lead, a_lead, start, expected) in [
            (0.4, 0.2, 0.0, 0.6),
            (0.5, 0.9, 0.8, 1.2),
            (1.0, 2.0, 0.8, 1.2),
        ] {
            let ahead = lead(3.3, v_lead, a_lead);
            let (rows, departing) = limits(&standing(&ahead), MpcSource::Lead0, start, false);
            assert!(departing);
            near(rows[3][0], expected);
            assert_eq!(rows[4], FREE);
        }
    }

    #[test]
    fn departure_strength_and_caps() {
        let ahead = lead(3.9, 3.0, 2.0);
        for (start_strength, v_cruise, most, expected) in [
            (1, 10.0, MOST, 0.4),
            (5, 10.0, MOST, 1.2),
            (10, 10.0, 2.5, 2.2),
            (10, 10.0, MOST, MOST),
            (10, 0.35, MOST, 0.5),
        ] {
            let hook = Hook {
                start_strength,
                v_cruise,
                ..standing(&ahead)
            };
            let mut stages = [[LEAST, most, 0., 0., 0., 0., 0., 0.]; 13];
            assert!(limit_stages(
                &hook,
                MpcSource::Lead0,
                2.0,
                false,
                &mut stages
            ));
            near(stages[3][0], expected);
            assert_eq!(stages[3][1], most);
        }
    }

    #[test]
    fn departure_above_the_baseline_builds_up_faster() {
        let ahead = lead(3.9, 3.0, 2.0);
        for (start_strength, jerk) in [(1, 0.4 / TIMES[3]), (5, 1.0), (10, 2.2 / 1.2)] {
            let hook = Hook {
                start_strength,
                ..standing(&ahead)
            };
            near(settled(&hook, 0.0)[0], jerk * TIMES[3]);
        }
    }

    #[test]
    fn departure_conditions() {
        let ahead = lead(3.3, 0.5, 0.6);
        let hook = standing(&ahead);
        assert!(limits(&hook, MpcSource::Lead0, 0.0, false).1);
        for (hook, source) in [
            (Hook { mode: 1, ..hook }, MpcSource::Lead0),
            (
                Hook {
                    start_strength: 0,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            (
                Hook {
                    stop_strength: 0,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            // gas, brake, soft hold or a lane change
            (
                Hook {
                    blocked: true,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            // red light, e2eStop or e2eStopped
            (
                Hook {
                    signal_stop: true,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            // forced deceleration or a second lead
            (
                Hook {
                    lead_one_only: false,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            (hook, MpcSource::E2e),
            (hook, MpcSource::Lead1),
            (
                Hook {
                    v_cruise: 0.0,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            (
                Hook {
                    since_standstill: 3.5,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            (Hook { v_ego: 3.0, ..hook }, MpcSource::Lead0),
            (
                Hook {
                    track_stable: false,
                    ..hook
                },
                MpcSource::Lead0,
            ),
            // not faster enough, too close, or a vision lead
            (
                Hook {
                    lead: &lead(3.3, 0.0, 0.6),
                    ..hook
                },
                MpcSource::Lead0,
            ),
            (
                Hook {
                    lead: &lead(2.4, 0.5, 0.6),
                    ..hook
                },
                MpcSource::Lead0,
            ),
            (
                Hook {
                    lead: &Lead {
                        radar: false,
                        ..ahead
                    },
                    ..hook
                },
                MpcSource::Lead0,
            ),
        ] {
            // Not even one that is under way goes on.
            for departing in [false, true] {
                let (rows, departing) = limits(&hook, source, 0.0, departing);
                assert!(!departing);
                assert_eq!(rows, [FREE; 13], "{hook:?} {source:?}");
            }
        }
    }

    #[test]
    fn departure_goes_on_past_the_set_speed_source_and_fades_with_the_lead() {
        // The margins and the source that start a departure do not end it.
        let ahead = lead(4.5, 1.2, 0.05);
        let hook = Hook {
            v_ego: 1.0,
            ..standing(&ahead)
        };
        assert!(!limits(&hook, MpcSource::Lead0, 1.0, false).1);
        for source in [MpcSource::Lead0, MpcSource::Cruise] {
            let (rows, departing) = limits(&hook, source, 1.0, true);
            assert!(departing);
            near(rows[3][0], 0.25);
        }
        let faster = lead(4.5, 2.0, 0.6);
        assert!(!limits(&standing(&faster), MpcSource::Cruise, 0.0, false).1);
        // A lead that brakes again gets no more acceleration. The departure ends
        // when it is no faster than the car.
        for (ahead, goes_on) in [(lead(4.5, 1.2, -0.1), true), (lead(4.5, 0.9, 0.3), false)] {
            let hook = Hook {
                lead: &ahead,
                ..hook
            };
            let (rows, departing) = limits(&hook, MpcSource::Lead0, 1.0, true);
            assert_eq!(departing, goes_on);
            assert_eq!(rows, [FREE; 13]);
        }
    }

    #[test]
    fn departure_never_forces_a_car_that_may_not_accelerate() {
        // A curve or the pre-deceleration for a cut-in holds the car back.
        let ahead = lead(3.9, 1.0, 1.0);
        let mut stages = [[LEAST, 0., 0., 0., 0., 0., 0., 0.]; 13];
        limit_stages(&standing(&ahead), MpcSource::Lead0, 0.0, false, &mut stages);
        assert_eq!(stages[3][0], LEAST);
    }
}
