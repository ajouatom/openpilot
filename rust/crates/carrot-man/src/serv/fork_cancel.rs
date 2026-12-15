//! The driver's cancel of a fork (highway exit) lane change, as carrot_serv
//! `update_auto_turn`: while the fork's lane change is due, a press of the
//! wheel against the fork cancels it at once, and the cancel (with its ATC
//! slowdown released) holds until the fork is no longer ahead.
//!
//! Plain std only: the desire replay tool includes this file by path.

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize)]
pub struct ForkCancel {
    pub paused: bool,
}

impl ForkCancel {
    /// `armed`: a fork lane change is due (inside its start distance, not
    /// past the fork). `left`: the fork is to the left. `pressed`/`torque`
    /// from carState, torque > 0 to the left. Returns whether it is cancelled.
    pub fn update(
        &mut self,
        _now: f64,
        armed: bool,
        left: bool,
        pressed: bool,
        torque: f64,
    ) -> bool {
        if !armed {
            self.paused = false;
        } else if pressed && if left { torque < 0. } else { torque > 0. } {
            self.paused = true;
        }
        self.paused
    }
}

#[cfg(test)]
mod tests {
    use super::ForkCancel;

    #[test]
    fn a_press_against_the_fork_cancels_at_once_and_holds_to_the_fork() {
        let mut c = ForkCancel::default();
        assert!(!c.update(0., true, false, false, 0.));
        assert!(
            c.update(0.05, true, false, true, 0.5),
            "one frame is enough"
        );
        assert!(
            c.update(5., true, false, false, 0.),
            "let go: still cancelled"
        );
        assert!(!c.update(5.05, false, false, false, 0.), "past the fork");
        assert_eq!(c, ForkCancel::default());
    }

    #[test]
    fn a_press_toward_the_fork_never_cancels() {
        let mut c = ForkCancel::default();
        assert!(!c.update(0., true, false, true, -0.5));
        assert!(!c.update(0., true, true, true, 0.5));
        assert!(
            c.update(0., true, true, true, -0.5),
            "fork left, pushed right"
        );
    }
}
