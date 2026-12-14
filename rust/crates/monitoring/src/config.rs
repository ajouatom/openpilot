//! Live DM mode: port of joongyu01/carrot-wip-dev `monitoring/config.py` (10d2dd2be).
//! The boot migration half of that file is `manager/src/parameters.rs`.

/// `DriverMonitoringMode` 1 and above run the experimental policy.
pub fn experimental_mode(mode: i64) -> bool {
    mode >= 1
}

/// `DriverMonitoringMode` 2/3 (joongyu01 12-12): experimental mode plus the
/// work-PDA trial reliefs for police/government vehicles whose drivers use no
/// phone. The model cannot tell a phone-shaped PDA from a phone (phoneProb is
/// a pose/object score).
///
/// 1: phoneProb ignored (no phone distraction, no phone term in the forward
/// score). 2: also no head-pose distraction (glancing down at a mounted/held
/// PDA). Eye closure and sleep stay monitored, and a face the model loses
/// still counts as "maybe distracted". 0 for modes 0/1.
pub fn pda_test_level(mode: i64) -> u8 {
    mode.saturating_sub(1).clamp(0, 2) as u8
}

#[cfg(test)]
mod tests {
    //! The DriverMonitoringMode 2/3 scenarios of `monitoring/test_dm2.py` and
    //! `test_dm2_context.py`.
    use super::*;
    use crate::{DriverMonitoring2, Input};

    #[test]
    fn driver_monitoring_mode_2_and_3_are_experimental_plus_pda_reliefs() {
        for (saved, experimental, level) in [
            (-1, false, 0),
            (0, false, 0),
            (1, true, 0),
            (2, true, 1),
            (3, true, 2),
            (9, true, 2),
        ] {
            assert_eq!(
                (experimental_mode(saved), pda_test_level(saved)),
                (experimental, level),
                "{saved}"
            );
        }
    }

    #[test]
    fn pda_test_mode_levels() {
        // 1 drops the phone check, 2 also head pose; eyes and sleep stay.
        for experimental in [false, true] {
            let mut dm = DriverMonitoring2::new(false, false, experimental);
            dm.configure_context(1., true, false, false);
            dm.monitor.pose.yaw = 0.075 + 0.6;
            dm.monitor.pose.pitch = 0.011;
            dm.monitor.phone_prob = 0.99;
            dm.monitor.sleep_prob = 0.99;
            for (mode, phone, pose) in [(0, true, true), (1, false, true), (2, false, false)] {
                dm.monitor.pda_test_mode = mode;
                dm.monitor.get_distracted_types();
                let types = &dm.monitor.distracted_types;
                assert_eq!(
                    (types.phone, types.pose),
                    (phone, pose),
                    "{experimental} {mode}"
                );
                assert!(types.sleep, "never relaxed");
            }
        }
    }

    #[test]
    fn pda_test_mode_drops_phone_from_the_forward_score() {
        let mut input = Input::default();
        input.driver.left.phone_prob = 0.99;
        let mut dm = DriverMonitoring2::new(false, false, true);
        dm.configure_context(1., true, false, false);
        dm.run_step(&input).unwrap();
        assert!((dm.forward_score - 0.01).abs() < 1e-3);
        dm.monitor.pda_test_mode = 1;
        dm.run_step(&input).unwrap();
        assert!(dm.forward_score > 0.5);
    }
}
