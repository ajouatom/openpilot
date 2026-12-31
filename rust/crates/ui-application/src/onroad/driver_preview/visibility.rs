//! When the onroad driver preview shows, from joongyu01/carrot-wip-dev
//! `selfdrive/ui/onroad/driver_preview.py`.

#[derive(Clone, Copy, Debug, Default)]
pub struct Input {
    pub started: bool,
    /// selfdriveState.enabled.
    pub engaged: bool,
    pub alert_visible: bool,
    /// The C4 preview.
    pub compact: bool,
    pub always_on_dm: bool,
    pub dm_off: bool,
}

pub fn visible(input: Input) -> bool {
    // The C4 preview shows the eyes without cruise too (owner 27-01-01: the
    // same screen for everybody, DmPreviewAlways is not read). Only the
    // picture: monitoring alerts still follow AlwaysOnDM and engagement in
    // dmonitoringd, and the C3 preview is unchanged.
    let always = input.always_on_dm || input.compact;
    // It draws nothing while DM is off (the setting, or 3x CANCEL for this
    // drive).
    input.started
        && (!input.dm_off || !input.compact)
        && (input.engaged || always)
        && !input.alert_visible
}

#[cfg(test)]
mod tests {
    //! selfdrive/ui/tests/test_dm_preview.py.
    use super::{visible, Input};

    #[test]
    fn no_c4_eyes_while_dm_is_off() {
        for compact in [false, true] {
            let mut input = Input {
                started: true,
                engaged: true,
                compact,
                always_on_dm: true,
                dm_off: true,
                ..Input::default()
            };
            // the C3 preview is unchanged
            assert_eq!(visible(input), !compact);
            input.dm_off = false;
            assert!(visible(input));
        }
    }

    #[test]
    fn alert_offroad_and_disengagement_hide_it() {
        for compact in [false, true] {
            let mut input = Input {
                started: true,
                engaged: true,
                compact,
                ..Input::default()
            };
            assert!(visible(input));
            input.alert_visible = true;
            assert!(!visible(input));
            input.alert_visible = false;
            input.engaged = false;
            // the C4 picture stays without cruise
            assert_eq!(visible(input), compact);
            input.always_on_dm = true;
            assert!(visible(input));
            input.started = false;
            assert!(!visible(input));
        }
    }
}
