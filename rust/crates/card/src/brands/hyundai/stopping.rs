//! Pinned Hyundai CAN-FD zero-aReq stopping sequence, without release/retry.
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
pub const DT: f64 = 0.02;
pub const ENTRY_SPEED: f64 = 0.7;
pub const MOVING_SPEED: f64 = 0.10;
pub const APPROACH_ACCEL: f64 = -0.5;
pub const STOP_LOWER_BAND: f64 = 0.20;
/// StopGoLongAssist departure: no-lead departures already send 2.8-3.3.
pub const DEPART_JERK_UPPER: f64 = 3.0;

/// joongyu01 `CarController.update_stop_go_assist`: the JerkUpperLimit floor
/// right after standstill, 0.0 when off. As in the planner, the departure
/// boost needs the stop guard (stop strength above 0).
pub fn depart_jerk_upper(mode: i32, stop_strength: i32, start_strength: i32) -> f64 {
    if mode >= 2 && stop_strength > 0 && start_strength > 0 {
        DEPART_JERK_UPPER + 0.4 * f64::from(start_strength - 5)
    } else {
        0.0
    }
}
#[derive(Clone, Copy, Debug, Default, Deserialize, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum StopPhase {
    #[default]
    Idle,
    Approach,
    Request,
    Held,
}
impl StopPhase {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Approach => "approach",
            Self::Request => "request",
            Self::Held => "held",
        }
    }
}
#[derive(Clone, Copy, Deserialize, Serialize)]
pub struct StopInput {
    pub active: bool,
    pub requested: bool,
    pub speed: f64,
    pub held: bool,
    pub accel: f64,
    pub previous_value: f64,
    pub jerk_u: f64,
    pub jerk_l: f64,
}
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct StopCommand {
    pub stop_req: u8,
    pub raw: f64,
    pub value: f64,
    pub lower: f64,
}
#[derive(Debug, Deserialize, Serialize)]
#[serde(default)]
pub struct CanfdStopping {
    pub last_scc_stop_req: u8,
    pub last_scc_jerk_upper: f64,
    pub phase: StopPhase,
    pub reason: Cow<'static, str>,
    pub stopped_time: f64,
    #[serde(skip)]
    pub warnings: Vec<String>,
    #[serde(skip)]
    pub stop_object_active: bool,
    #[serde(skip)]
    pub unheld_brake: bool,
    #[serde(skip)]
    pub unheld_motion: bool,
    #[serde(skip)]
    pub scc_held_seen: bool,
}
impl Default for CanfdStopping {
    fn default() -> Self {
        Self {
            last_scc_stop_req: 0,
            last_scc_jerk_upper: 1.,
            phase: StopPhase::Idle,
            reason: Cow::Borrowed("inactive"),
            stopped_time: 0.,
            warnings: Vec::new(),
            stop_object_active: false,
            unheld_brake: false,
            unheld_motion: false,
            scc_held_seen: false,
        }
    }
}
impl CanfdStopping {
    pub fn limit_scc_jerk_upper(&mut self, stop_req: u8, mut jerk_upper: f64) -> f64 {
        if stop_req == 1 && self.last_scc_stop_req != 1 {
            jerk_upper = if self.last_scc_jerk_upper < jerk_upper {
                self.last_scc_jerk_upper
            } else {
                jerk_upper
            };
        }
        self.last_scc_stop_req = stop_req;
        self.last_scc_jerk_upper = jerk_upper;
        jerk_upper
    }
    pub fn reset(&mut self) {
        self.phase = StopPhase::Idle;
        self.reason = Cow::Borrowed("inactive");
        self.stopped_time = 0.;
        self.unheld_motion = false;
        self.scc_held_seen = false;
    }
    pub fn enter(&mut self, phase: StopPhase, reason: impl Into<Cow<'static, str>>) {
        self.phase = phase;
        self.reason = reason.into();
    }
    pub fn update(&mut self, i: StopInput) -> Option<StopCommand> {
        if !i.active || !i.requested {
            self.reset();
            return None;
        }
        if self.phase == StopPhase::Idle {
            self.enter(
                if i.speed > 0.7 {
                    StopPhase::Approach
                } else {
                    StopPhase::Request
                },
                "stop_requested",
            );
        }
        if self.phase == StopPhase::Approach && i.speed <= 0.7 {
            self.enter(StopPhase::Request, "entry_speed");
        }
        self.stopped_time = if i.speed <= 0.05 {
            self.stopped_time + DT
        } else {
            0.
        };
        let stopped = (i.held && i.speed <= MOVING_SPEED) || self.stopped_time >= 0.2;
        if i.held {
            self.unheld_motion = false;
            self.scc_held_seen = true;
        }
        if stopped {
            if self.phase != StopPhase::Held {
                self.enter(StopPhase::Held, "stop_observed");
            }
        } else if self.phase == StopPhase::Held {
            self.enter(StopPhase::Request, "motion_after_hold");
            self.unheld_motion = self.unheld_motion || !self.scc_held_seen;
        }
        if self.unheld_brake
            && matches!(self.phase, StopPhase::Request | StopPhase::Held)
            && self.unheld_motion
        {
            let value = (i.previous_value - i.jerk_l * DT)
                .max(APPROACH_ACCEL)
                .min(0.);
            return Some(StopCommand {
                stop_req: 1,
                raw: APPROACH_ACCEL,
                value,
                lower: STOP_LOWER_BAND,
            });
        }
        if matches!(self.phase, StopPhase::Request | StopPhase::Held) {
            return Some(StopCommand {
                stop_req: 1,
                raw: 0.,
                value: 0.,
                lower: STOP_LOWER_BAND,
            });
        }
        // Preserve Python min/max operand order as well as approach braking.
        let raw = if -0.5 < i.accel { -0.5 } else { i.accel };
        let upper = i.previous_value + i.jerk_u * DT;
        let limited = if upper < raw { upper } else { raw };
        let lower = i.previous_value - i.jerk_l * DT;
        let limited = if limited > lower { limited } else { lower };
        let value = if limited < 0. { limited } else { 0. };
        Some(StopCommand {
            stop_req: 0,
            raw,
            value,
            lower: STOP_LOWER_BAND,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(c: &mut CanfdStopping, speed: f64, held: bool, prev: f64) -> StopCommand {
        c.update(StopInput {
            active: true,
            requested: true,
            speed,
            held,
            accel: -0.5,
            previous_value: prev,
            jerk_u: 1.0,
            jerk_l: 3.0,
        })
        .unwrap()
    }

    #[test]
    fn unheld_brake_brakes_roll_after_unconfirmed_stop() {
        let mut c = CanfdStopping {
            unheld_brake: true,
            ..CanfdStopping::default()
        };
        for _ in 0..11 {
            let cmd = step(&mut c, 0.0, false, 0.0);
            assert_eq!(cmd.stop_req, 1);
            assert_eq!(cmd.raw, 0.0);
        }
        assert_eq!(c.phase, StopPhase::Held);
        let cmd = step(&mut c, 0.2, false, 0.0);
        assert_eq!(cmd.stop_req, 1);
        assert_eq!(cmd.raw, APPROACH_ACCEL);
        assert!(cmd.value < 0.0);
        // Once SCC confirms hold, zero aReq resumes.
        let cmd = step(&mut c, 0.0, true, cmd.value);
        assert_eq!(cmd.stop_req, 1);
        assert_eq!(cmd.raw, 0.0);
    }

    #[test]
    fn without_unheld_brake_keeps_zero_areq() {
        let mut c = CanfdStopping::default();
        for _ in 0..11 {
            step(&mut c, 0.0, false, 0.0);
        }
        let cmd = step(&mut c, 0.2, false, 0.0);
        assert_eq!(cmd.stop_req, 1);
        assert_eq!(cmd.raw, 0.0);
        assert_eq!(cmd.value, 0.0);
    }

    // Scenarios of joongyu01 `hyundai/tests/test_stopping.py`.
    #[test]
    fn roll_after_unconfirmed_hold_brakes_until_scc_holds() {
        // route 0000007c: stopped by time (no SCC hold), then rolled back
        // 1.55 m on zero aReq
        let mut c = CanfdStopping {
            unheld_brake: true,
            ..CanfdStopping::default()
        };
        for _ in 0..20 {
            step(&mut c, 0.02, false, 0.0);
        }
        assert_eq!(c.phase, StopPhase::Held);
        let mut value = 0.0;
        for _ in 0..40 {
            let cmd = step(&mut c, 0.08, false, value);
            value = cmd.value;
            assert_eq!((cmd.stop_req, cmd.raw), (1, APPROACH_ACCEL));
        }
        assert_eq!(value, APPROACH_ACCEL);
        // stopped again, still no SCC hold: keep braking
        for _ in 0..50 {
            let cmd = step(&mut c, 0.0, false, value);
            assert_eq!(
                (cmd.stop_req, cmd.raw, cmd.value),
                (1, APPROACH_ACCEL, APPROACH_ACCEL)
            );
        }
        let cmd = step(&mut c, 0.0, true, value);
        assert_eq!((cmd.stop_req, cmd.raw, cmd.value), (1, 0.0, 0.0));
    }

    #[test]
    fn unheld_roll_brake_ends_with_the_stop_request() {
        let mut c = CanfdStopping {
            unheld_brake: true,
            ..CanfdStopping::default()
        };
        for _ in 0..20 {
            step(&mut c, 0.02, false, 0.0);
        }
        assert_eq!(step(&mut c, 0.08, false, 0.0).raw, APPROACH_ACCEL);
        let released = c.update(StopInput {
            active: true,
            requested: false,
            speed: 0.3,
            held: false,
            accel: -0.5,
            previous_value: -0.5,
            jerk_u: 1.0,
            jerk_l: 3.0,
        });
        assert!(released.is_none());
        let mut cmd = step(&mut c, 0.02, false, 0.0);
        for _ in 0..19 {
            cmd = step(&mut c, 0.02, false, 0.0);
        }
        assert_eq!((cmd.raw, cmd.value), (0.0, 0.0));
    }

    #[test]
    fn stop_go_strength_sets_departure_jerk() {
        for (mode, stop, start, expected) in [
            (0, 5, 5, 0.0),
            (1, 5, 5, 0.0),
            (2, 5, 1, 1.4),
            (2, 5, 5, 3.0),
            (2, 5, 10, 5.0),
            (3, 5, 10, 5.0),
            (2, 0, 10, 0.0),
            (3, 0, 10, 0.0),
            (2, 5, 0, 0.0),
        ] {
            let jerk = depart_jerk_upper(mode, stop, start);
            assert!((jerk - expected).abs() < 1e-9, "{mode} {stop} {start}");
        }
    }
}
