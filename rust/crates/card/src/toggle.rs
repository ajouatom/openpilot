use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct Button {
    pub kind: u16,
    pub pressed: bool,
}

/// joongyu01 (owner 12-13, was 2 s): MAIN held this long while disengaged
/// switches dashcam mode. carrot-server's sound uses this file; soundd has
/// its own copy of the value (`MAIN_LONG_PRESS_S`).
pub const LONG_PRESS_SECONDS: f64 = 1.;

#[derive(Debug, Serialize)]
pub struct MainToggle {
    pub main_button: u16,
    pub pressed_at: Option<f64>,
    pub triggered: bool,
}

impl MainToggle {
    pub fn new(main_button: u16) -> Self {
        Self {
            main_button,
            pressed_at: None,
            triggered: false,
        }
    }

    pub fn update(&mut self, buttons: &[Button], engagement: (bool, f64)) -> bool {
        let (engaged, now) = engagement;
        for button in buttons {
            if button.kind != self.main_button {
                continue;
            }
            if button.pressed {
                if self.pressed_at.is_none() {
                    self.pressed_at = Some(now);
                    self.triggered = false;
                }
            } else {
                self.pressed_at = None;
                self.triggered = false;
            }
        }
        if self
            .pressed_at
            .is_some_and(|pressed| now - pressed >= LONG_PRESS_SECONDS)
            && !self.triggered
            && !engaged
        {
            self.triggered = true;
            true
        } else {
            false
        }
    }
}

/// The scenarios of `selfdrive/car/tests/test_openpilot_toggle.py`.
#[cfg(test)]
mod tests {
    use super::*;

    const MAIN: u16 = 8;
    const CANCEL: u16 = 4;

    fn main(pressed: bool) -> [Button; 1] {
        [Button {
            kind: MAIN,
            pressed,
        }]
    }

    #[test]
    fn long_press_triggers_at_threshold() {
        let mut toggle = MainToggle::new(MAIN);
        assert!(!toggle.update(&main(true), (false, 1.0)));
        assert!(toggle.update(&[], (false, 1.0 + LONG_PRESS_SECONDS)));
        assert!(!toggle.update(&[], (false, 10.0)));
        assert!(!toggle.update(&main(false), (false, 10.1)));
    }

    #[test]
    fn threshold_is_one_second() {
        // owner 12-13: holding MAIN for 1 s (was 2 s) switches dashcam mode
        assert_eq!(LONG_PRESS_SECONDS, 1.0);
        let mut toggle = MainToggle::new(MAIN);
        assert!(!toggle.update(&main(true), (false, 1.0)));
        assert!(!toggle.update(&[], (false, 1.9)));
        assert!(toggle.update(&[], (false, 2.0)));
    }

    #[test]
    fn short_press_does_not_trigger() {
        let mut toggle = MainToggle::new(MAIN);
        assert!(!toggle.update(&main(true), (false, 1.0)));
        assert!(!toggle.update(&main(false), (false, 1.5)));
    }

    #[test]
    fn long_press_is_blocked_while_engaged() {
        let mut toggle = MainToggle::new(MAIN);
        assert!(!toggle.update(&main(true), (true, 1.0)));
        assert!(!toggle.update(&[], (true, 1.1 + LONG_PRESS_SECONDS)));
        assert!(!toggle.update(&main(false), (true, 10.0)));
    }

    #[test]
    fn other_buttons_are_ignored() {
        let mut toggle = MainToggle::new(MAIN);
        let cancel = |pressed| {
            [Button {
                kind: CANCEL,
                pressed,
            }]
        };
        assert!(!toggle.update(&cancel(true), (false, 1.0)));
        assert!(!toggle.update(&cancel(false), (false, 10.0)));
    }
}
