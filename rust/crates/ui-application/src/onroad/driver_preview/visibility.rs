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
    pub dm_preview_always: bool,
    pub dm_off: bool,
}

pub fn visible(input: Input) -> bool {
    // DmPreviewAlways: the C4 preview shows the eyes without cruise too.
    // Only the picture: monitoring alerts still follow AlwaysOnDM and
    // engagement in dmonitoringd, and the C3 preview is unchanged.
    let always = input.always_on_dm || (input.compact && input.dm_preview_always);
    // The C4 preview draws nothing while DM is off (the setting, or 3x
    // CANCEL for this drive), even with DmPreviewAlways.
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
    fn no_eyes_while_dm_is_off_even_with_preview_always() {
        for compact in [false, true] {
            let mut input = Input {
                started: true,
                engaged: true,
                compact,
                always_on_dm: true,
                dm_preview_always: true,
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
            assert!(!visible(input));
            // the C4 picture-only switch; the C3 preview ignores it
            input.dm_preview_always = true;
            assert_eq!(visible(input), compact);
            input.dm_preview_always = false;
            input.always_on_dm = true;
            assert!(visible(input));
            input.started = false;
            assert!(!visible(input));
        }
    }
}
