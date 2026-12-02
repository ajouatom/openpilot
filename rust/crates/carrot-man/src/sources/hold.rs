//! Turn guidance and the route line that the navigation app stops resending
//! while the car stands still.
//!
//! CarrotNaviV2 (TMAP) resends the current and next turn and the route only
//! when they change. At a red light nothing changes, so after its 10 s lease
//! they were dropped: on the Wonju drive 00000cfd a stop cleared
//! `navInstructionCarrot` to no maneuver and published an empty `navRoute`
//! 10 s in, and both came back only 2 s after the car left (9 m past the
//! junction). N16 crossed the junction with neither its route map nor its
//! instruction; it steered 65° the wrong way there (the route went straight,
//! the next turn 1180 m on) and the driver caught it.
//!
//! An instruction or route stays valid while the car has moved less than
//! `HOLD_M` since it was received, up to `HOLD_MAX_S`. The car's odometer is
//! selfdriveState's distance travelled; without it the lease decides alone.
//! carrot already counts the turn distance down by the distance travelled.
use std::collections::VecDeque;

pub const HOLD_M: f64 = 50.;
pub const HOLD_MAX_S: f64 = 300.;
const SEEN: usize = 16;

#[derive(Default, Debug)]
pub struct GuidanceHold {
    odometer: Option<f64>,
    /// Receipt time (bits) and the odometer when it was first seen.
    seen: VecDeque<(u64, f64)>,
}

impl GuidanceHold {
    pub fn set_odometer(&mut self, odometer: Option<f64>) {
        self.odometer = odometer.filter(|o| o.is_finite());
    }

    /// Whether what was received at `receipt` is still valid by distance.
    /// Call it for every receipt on every selection, fresh or not, so the
    /// odometer is taken when it arrives.
    pub fn holds(&mut self, now: f64, receipt: Option<f64>) -> bool {
        let (Some(receipt), Some(odometer)) = (receipt, self.odometer) else {
            return false;
        };
        if !receipt.is_finite() || super::age(now, receipt) >= HOLD_MAX_S {
            return false;
        }
        let key = receipt.to_bits();
        let at = match self.seen.iter().find(|(k, _)| *k == key) {
            Some(&(_, at)) => at,
            None => {
                if self.seen.len() == SEEN {
                    self.seen.pop_front();
                }
                self.seen.push_back((key, odometer));
                odometer
            }
        };
        (odometer - at).abs() < HOLD_M
    }
}

#[cfg(test)]
mod tests {
    use super::{GuidanceHold, HOLD_MAX_S};

    #[test]
    fn holds_by_distance_not_time() {
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(1000.));
        assert!(hold.holds(0., Some(0.)), "received now");
        // A two-minute red light: not moved.
        assert!(hold.holds(120., Some(0.)));
        // Leaving: 40 m on it is still the junction's guidance.
        hold.set_odometer(Some(1040.));
        assert!(hold.holds(125., Some(0.)));
        hold.set_odometer(Some(1051.));
        assert!(!hold.holds(126., Some(0.)), "50 m on");
    }

    #[test]
    fn bounded_in_time_and_off_without_an_odometer() {
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(5.));
        assert!(hold.holds(1., Some(0.)));
        assert!(!hold.holds(HOLD_MAX_S, Some(0.)));
        let mut hold = GuidanceHold::default();
        assert!(!hold.holds(20., Some(0.)), "no odometer");
        hold.set_odometer(Some(5.));
        assert!(!hold.holds(20., None), "never received");
    }

    #[test]
    fn the_odometer_is_taken_when_first_seen() {
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(0.));
        assert!(hold.holds(0., Some(0.)));
        // A newer receipt after driving 300 m starts from there.
        hold.set_odometer(Some(300.));
        assert!(hold.holds(20., Some(19.)));
        assert!(!hold.holds(20., Some(0.)));
        hold.set_odometer(Some(320.));
        assert!(hold.holds(40., Some(19.)));
    }
}
