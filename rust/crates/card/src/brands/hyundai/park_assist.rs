//! Stock parking assist steering: latActive stands aside. Port of
//! joongyu01/carrot-wip-dev carcontroller `park_assist_active` (431b6b432).
//!
//! The camera's LFA turns VALUE63 to 15 when the stock auto park starts
//! (Ioniq 5 PE 10-29, two auto parks). openpilot's steering-only mode came on
//! during both and pulled against it. Nothing is blocked in panda.
use super::wire::Values;

const PARK_ASSIST_VALUE63: f64 = 15.;
const PARK_ASSIST_MAX_KPH: f64 = 10.;

/// Only where VALUE63 15 was seen to mean the stock auto park.
pub fn yields(candidate: &str) -> bool {
    candidate == "HYUNDAI_IONIQ_5_PE"
}

/// `lfa`: the camera's LFA frame (None until it is seen); `v_ego_raw` in m/s.
/// Parking speeds only: never on the road, even if the flag stays latched.
pub fn active(lfa: Option<&Values>, v_ego_raw: f64) -> bool {
    lfa.is_some_and(|lfa| lfa.get("VALUE63") == Some(&PARK_ASSIST_VALUE63))
        && v_ego_raw * 3.6 < PARK_ASSIST_MAX_KPH
}

/// The scenarios of `hyundai/tests/test_park_assist_and_steer_test.py`.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::hyundai::wire::values;

    #[test]
    fn stands_aside_only_at_parking_speeds() {
        let lfa = |value63| values(&[("VALUE63", value63)]);
        assert!(active(Some(&lfa(15.)), 2. / 3.6));
        assert!(!active(Some(&lfa(15.)), 20. / 3.6));
        assert!(!active(Some(&lfa(0.)), 2. / 3.6));
        assert!(!active(None, 0.));
    }

    #[test]
    fn only_the_ioniq_5_pe_yields() {
        assert!(yields("HYUNDAI_IONIQ_5_PE"));
        assert!(!yields("HYUNDAI_IONIQ_5"));
        assert!(!yields("KIA_EV9"));
    }
}
