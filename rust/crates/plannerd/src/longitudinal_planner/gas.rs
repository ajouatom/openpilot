//! The gas pedal overrides the cruise while a lead closes in.
//!
//! Route 6b 1110.80 s (12-22): the pedal came up at +1.0 m/s2, 5.8 m behind a
//! lead closing at 2.0 m/s. While the pedal is down the planner is in reset and
//! its plan is "go on at aEgo", so +0.996 m/s2 was sent first and -1.0 came only
//! 0.4 s later. The collision warning was held back until the release as well.
//!
//! Two rules that belong together. `start_low` alone turns the first plan after
//! the release into braking, which clears the crash count and with it the
//! warning the driver got; `warn` gives that warning earlier, pedal still down.
//! Neither one commands anything while the driver is on the pedal.
use crate::{car_state::CarState, lead::Lead};

/// Time to contact (s). In 203 recorded overrides 6.5 s starts six of them low;
/// no limit starts 36, mostly behind leads that are far away.
const START_LOW_TTC: f64 = 6.5;
/// With the other limits of `warn`, only the route 6b scene of those 203.
const WARN_TTC: f64 = 4.;
const WARN_RADAR_FRAMES: u32 = 3;

#[derive(Default)]
pub(super) struct GasOverride {
    /// From the pedal until longActive ends the reset: the last reset plan is
    /// what gets sent first, and it can come a cycle after the pedal is up.
    active: bool,
    radar_ns: u64,
    warn_frames: u32,
}

#[derive(Debug, PartialEq, Eq)]
pub(super) struct Decision {
    /// The reset plan must not start above 0 m/s2.
    pub start_low: bool,
    pub warn: bool,
}

impl GasOverride {
    /// `engaged_reset`: engaged, but the planner is in reset. Not engaged stays
    /// untouched: card reads aTarget there to decide about engaging.
    pub(super) fn update(
        &mut self,
        engaged_reset: bool,
        car: &CarState,
        lead: &Lead,
        lane_change: bool,
        radar_ns: u64,
    ) -> Decision {
        self.active = engaged_reset && (car.gas_pressed || self.active);
        let closing = -lead.v_rel;
        let within = |seconds: f64| {
            self.active
                && !lane_change
                && lead.status
                && lead.model_prob > 0.9
                && closing >= 1.
                && lead.d_rel <= seconds * closing
        };
        let start_low = within(START_LOW_TTC);
        if !(within(WARN_TTC)
            && car.gas_pressed
            && lead.d_path.abs() <= 1.
            && car.v_ego >= 15. / 3.6)
        {
            self.warn_frames = 0;
        } else if self.warn_frames == 0 || radar_ns != self.radar_ns {
            // The planner also runs between radarState frames.
            self.warn_frames = self.warn_frames.saturating_add(1);
        }
        self.radar_ns = radar_ns;
        Decision {
            start_low,
            warn: self.warn_frames >= WARN_RADAR_FRAMES,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Route 6b 1110.7 s.
    fn scene() -> (CarState, Lead) {
        (
            CarState {
                gas_pressed: true,
                v_ego: 7.,
                ..CarState::default()
            },
            Lead {
                status: true,
                model_prob: 0.99,
                d_rel: 6.,
                v_rel: -2.,
                d_path: 0.2,
                ..Lead::default()
            },
        )
    }
    /// The decision after three radar frames.
    fn held(change: impl Fn(&mut CarState, &mut Lead)) -> (bool, bool) {
        let (mut car, mut lead) = scene();
        change(&mut car, &mut lead);
        let mut gas = GasOverride::default();
        gas.update(true, &car, &lead, false, 1);
        gas.update(true, &car, &lead, false, 2);
        let out = gas.update(true, &car, &lead, false, 3);
        (out.start_low, out.warn)
    }

    #[test]
    fn every_limit_holds() {
        assert_eq!(held(|_, _| ()), (true, true));
        assert_eq!(held(|c, _| c.gas_pressed = false), (false, false));
        assert_eq!(held(|_, l| l.status = false), (false, false));
        assert_eq!(held(|_, l| l.model_prob = 0.9), (false, false));
        assert_eq!(held(|_, l| (l.v_rel, l.d_rel) = (-0.9, 1.)), (false, false));
        assert_eq!(held(|_, l| l.v_rel = 2.), (false, false));
        assert_eq!(held(|_, l| l.v_rel = f64::NAN), (false, false));
        assert_eq!(held(|_, l| l.d_rel = 13.1), (false, false));
        assert_eq!(held(|_, l| l.d_rel = 13.), (true, false));
        assert_eq!(held(|_, l| l.d_rel = 8.), (true, true));
        assert_eq!(held(|_, l| l.d_path = -1.1), (true, false));
        assert_eq!(held(|c, _| c.v_ego = 4.1), (true, false));
    }

    #[test]
    fn a_lane_change_or_no_engagement_rules_both_out() {
        let (car, lead) = scene();
        let mut gas = GasOverride::default();
        for stamp in 1..6 {
            let out = gas.update(true, &car, &lead, true, stamp);
            assert!(!out.start_low && !out.warn);
            let out = gas.update(false, &car, &lead, false, stamp);
            assert!(!out.start_low && !out.warn);
        }
    }

    #[test]
    fn the_warning_counts_radar_frames_in_a_row() {
        let (car, lead) = scene();
        let far = Lead { d_rel: 9., ..lead };
        let mut gas = GasOverride::default();
        let mut warn = |lead: &Lead, stamp| gas.update(true, &car, lead, false, stamp).warn;
        assert!(!warn(&lead, 1));
        assert!(!warn(&lead, 1));
        assert!(!warn(&lead, 2));
        assert!(!warn(&lead, 2));
        assert!(warn(&lead, 3));
        assert!(!warn(&far, 4));
        assert!(!warn(&lead, 5));
        assert!(!warn(&lead, 6));
        assert!(warn(&lead, 7));
    }

    #[test]
    fn the_plan_stays_low_after_the_pedal_until_the_reset_ends() {
        let (mut car, lead) = scene();
        let mut gas = GasOverride::default();
        for stamp in 1..4 {
            gas.update(true, &car, &lead, false, stamp);
        }
        car.gas_pressed = false;
        let out = gas.update(true, &car, &lead, false, 4);
        assert!(out.start_low && !out.warn);
        assert!(!gas.update(false, &car, &lead, false, 5).start_low);
        // A later reset without the pedal (paddle) is not an override.
        assert!(!gas.update(true, &car, &lead, false, 6).start_low);
    }
}
