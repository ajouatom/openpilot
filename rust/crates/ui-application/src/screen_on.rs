//! ScreenOn = 0 turns the C4 screen (and backlight) off, from
//! joongyu01/carrot-wip-dev `selfdrive/ui/ui_state.py`. A touch wakes it for
//! 5 s and it stays on while an onroad alert shows; alert sounds and driving
//! are untouched. Applied in device.rs.
use crate::{context::Context, state::messages, Error};
use openpilot_cereal::log_capnp::selfdrive_state::AlertSize;

/// A touch keeps the screen on for this long.
pub const TOUCH_WAKE_S: f64 = 5.0;

/// The ScreenOn value asks for the screen off. An unset key keeps it on.
pub fn param_off(value: Option<&[u8]>) -> bool {
    value.is_some_and(|value| !value.is_empty() && value != b"1")
}

/// An onroad alert is on the screen. A stale selfdriveState is drawn as a
/// critical alert too. The dashcam-mode notice is up the whole drive (11-01
/// route 57: 6000/6000 frames), so it does not count.
pub fn alert_visible(started: bool, selfdrive_age: f64, alert: bool, alert_type: &str) -> bool {
    started && (selfdrive_age > 1.0 || (alert && !alert_type.starts_with("dashcamMode/")))
}

/// ScreenOn = 0 holds the screen off now: not within the touch wake, and no
/// alert on it.
pub fn off(screen_off: bool, now: f64, wake_until: f64, alert_visible: bool) -> bool {
    screen_off && now > wake_until && !alert_visible
}

/// `alert_visible` from the UI's own state; read only while ScreenOn = 0.
pub fn alert_on_screen(context: &Context) -> Result<bool, Error> {
    let ui = context.ui.borrow();
    if !ui.slow.screen_off || !ui.started {
        return Ok(false);
    }
    let sm = context.messages.borrow();
    let age = (context.now_monotonic)() - sm.state.topic("selfdriveState")?.receive_time;
    let state = messages::selfdrive_state(&sm.state)?;
    Ok(alert_visible(
        true,
        age,
        state.get_alert_size()? != AlertSize::None,
        state.get_alert_type()?.to_str()?,
    ))
}

#[cfg(test)]
mod tests {
    use super::{alert_visible, off, param_off};

    #[test]
    fn only_a_stored_value_other_than_1_turns_the_screen_off() {
        assert!(param_off(Some(b"0")));
        // unset key keeps the screen on
        assert!(!param_off(None));
        assert!(!param_off(Some(b"")));
        assert!(!param_off(Some(b"1")));
    }

    #[test]
    fn a_touch_wakes_for_5_s_and_an_alert_keeps_it_on() {
        // touched at 10: on until 15
        let wake_until = 10.0 + super::TOUCH_WAKE_S;
        assert!(!off(true, 12.0, wake_until, false));
        assert!(!off(true, 15.0, wake_until, false));
        assert!(off(true, 15.1, wake_until, false));
        assert!(!off(true, 15.1, wake_until, true));
        // ScreenOn = 1
        assert!(!off(false, 15.1, wake_until, false));
    }

    #[test]
    fn the_dashcam_notice_does_not_count_but_a_stale_selfdrive_state_does() {
        assert!(alert_visible(true, 0.1, true, "steerSaturated/warning"));
        assert!(!alert_visible(true, 0.1, false, ""));
        assert!(!alert_visible(true, 0.1, true, "dashcamMode/permanent"));
        // drawn as the critical "unresponsive" alert
        assert!(alert_visible(true, 1.5, false, ""));
        assert!(alert_visible(true, 1.5, true, "dashcamMode/permanent"));
        // offroad
        assert!(!alert_visible(false, 1.5, true, "steerSaturated/warning"));
    }
}
