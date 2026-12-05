//! The driver's cancel of a fork (highway exit) lane change.
//!
//! carrot latched a cancel on the first frame the wheel was pressed against
//! the fork and kept it to the fork: on the Hanam drive (00000d0c 60:01,
//! 동서울; 00000d0e 75:08, 문막) the hand that steadied the wheel while the
//! car began the change read as a cancel, the change never came back and the
//! exit was missed. A cancel now needs the press held against the fork for
//! `HOLD_S`, and once the wheel is let go for `REARM_S` the fork lane change
//! is armed again while the fork is still ahead, once per fork: a second
//! cancel holds to the fork.
//!
//! Plain std only: the desire replay tool includes this file by path.

/// Press against the fork held this long cancels it (s).
pub const HOLD_S: f64 = 0.5;
/// Wheel let go this long after a cancel arms the fork again (s).
pub const REARM_S: f64 = 3.0;

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize)]
pub struct ForkCancel {
    pub paused: bool,
    rearmed: bool,
    against_since: Option<f64>,
    released_since: Option<f64>,
}

impl ForkCancel {
    /// `armed`: a fork lane change is due (inside its start distance, not
    /// past the fork). `left`: the fork is to the left. `pressed`/`torque`
    /// from carState, torque > 0 to the left. Returns whether it is cancelled.
    pub fn update(
        &mut self,
        now: f64,
        armed: bool,
        left: bool,
        pressed: bool,
        torque: f64,
    ) -> bool {
        if !armed {
            *self = Self::default();
            return false;
        }
        if self.paused {
            if pressed {
                self.released_since = None;
            } else if !self.rearmed && now - *self.released_since.get_or_insert(now) >= REARM_S {
                *self = Self {
                    rearmed: true,
                    ..Self::default()
                };
            }
        } else if pressed && if left { torque < 0. } else { torque > 0. } {
            if now - *self.against_since.get_or_insert(now) >= HOLD_S {
                self.paused = true;
                self.against_since = None;
            }
        } else {
            self.against_since = None;
        }
        self.paused
    }
}

#[cfg(test)]
mod tests {
    use super::ForkCancel;

    fn run(
        cancel: &mut ForkCancel,
        from: f64,
        to: f64,
        armed: bool,
        pressed: bool,
        torque: f64,
    ) -> bool {
        let mut t = from;
        let mut paused = false;
        while t < to {
            paused = cancel.update(t, armed, false, pressed, torque);
            t += 0.05;
        }
        paused
    }

    #[test]
    fn a_short_steadying_press_does_not_cancel() {
        let mut c = ForkCancel::default();
        assert!(!run(&mut c, 0., 0.4, true, true, 0.5));
        assert!(!run(&mut c, 0.4, 2., true, false, 0.));
    }

    #[test]
    fn a_held_press_against_the_fork_cancels_until_let_go() {
        let mut c = ForkCancel::default();
        assert!(run(&mut c, 0., 0.8, true, true, 0.5));
        assert!(run(&mut c, 0.8, 3.0, true, true, 0.5), "still held");
        assert!(run(&mut c, 3.0, 5.9, true, false, 0.), "let go under 3 s");
        assert!(!run(&mut c, 5.9, 6.2, true, false, 0.), "armed again");
    }

    #[test]
    fn a_second_cancel_holds_to_the_fork() {
        let mut c = ForkCancel::default();
        assert!(run(&mut c, 0., 0.8, true, true, 0.5));
        assert!(!run(&mut c, 0.8, 4.0, true, false, 0.), "armed again once");
        assert!(run(&mut c, 4.0, 4.8, true, true, 0.5));
        assert!(run(&mut c, 4.8, 20., true, false, 0.), "not again");
    }

    #[test]
    fn a_press_toward_the_fork_never_cancels() {
        let mut c = ForkCancel::default();
        assert!(!run(&mut c, 0., 3., true, true, -0.5));
    }

    #[test]
    fn leaving_the_fork_window_clears_it() {
        let mut c = ForkCancel::default();
        assert!(run(&mut c, 0., 1., true, true, 0.5));
        assert!(!run(&mut c, 1., 1.1, false, true, 0.5));
        assert_eq!(c, ForkCancel::default());
    }
}
