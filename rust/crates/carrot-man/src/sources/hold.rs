//! Turn guidance, the route line and the road limit that the navigation app
//! stops resending while the car stands still.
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
//!
//! A near turn is also kept when the navigation app drops it before the car
//! has got there (`keep_near_turn`). On the Wonju drive 00000cff the car
//! waited 83 s at a red light 29 m before a left turn; 72 s in, the phone's
//! position jumped about 30 m and its heading flipped (208° → 31°), so TMAP
//! took the turn as passed: the instruction became none, the route and
//! position changed. The car pulled away with no turn desire and no
//! guidance, and the left turn came back 21 m later as "26 m ahead" while
//! the car was already turning; N16 unwound the wheel from +160° to −1°
//! mid-junction and the driver took over.
use super::{Lifecycle, Snapshot};
use std::collections::VecDeque;

pub const HOLD_M: f64 = 50.;
pub const HOLD_MAX_S: f64 = 300.;
const SEEN: usize = 16;
/// Only a turn this close is kept when the app drops it.
pub const LATCH_M: f64 = 80.;
/// How long the app must say that no route is guided before a turn is let go.
/// It resends its items every second, one after the other, so a single odd
/// message at a red light cannot cost the turn.
const ROUTE_OVER_S: f64 = 1.;
/// The app may move on this close to the turn (or once past it).
pub const PASS_M: f64 = 10.;

#[derive(Default, Debug)]
pub struct GuidanceHold {
    odometer: Option<f64>,
    /// Receipt time (bits) and the odometer when it was first seen.
    seen: VecDeque<(u64, f64)>,
    /// The near turn being kept: the snapshot that last had it, the odometer
    /// when that turn was received, and its distance then.
    latch: Option<Latch>,
    /// Since when the app says that no route is guided.
    route_over: Option<f64>,
}

#[derive(Debug)]
struct Latch {
    kept: Snapshot,
    odometer: f64,
    distance_m: f64,
}

fn recent_turn(snapshot: &Snapshot, now: f64) -> bool {
    let received = snapshot
        .control
        .current
        .received_mono_s
        .unwrap_or(snapshot.received_mono_s);
    (0. ..HOLD_MAX_S).contains(&(now - received))
}

impl GuidanceHold {
    pub fn set_odometer(&mut self, odometer: Option<f64>) {
        self.odometer = odometer.filter(|o| o.is_finite() && *o >= 0.);
    }

    /// Whether guidance received at `receipt` is still valid by distance.
    /// Call it for every receipt on every selection, fresh or not, so the
    /// odometer is taken when it arrives.
    pub fn holds(&mut self, now: f64, receipt: Option<f64>) -> bool {
        receipt.is_some_and(|t| (0. ..HOLD_MAX_S).contains(&(now - t))) && self.near(receipt)
    }

    /// The same without a time limit, for the road limit: it stays the road's
    /// however long the car stands on it.
    pub fn near(&mut self, receipt: Option<f64>) -> bool {
        let (Some(receipt), Some(odometer)) = (receipt, self.odometer) else {
            return false;
        };
        let key = receipt.to_bits();
        let known = self.seen.iter().position(|(k, _)| *k == key);
        let at = match known.and_then(|index| self.seen.remove(index)) {
            Some(entry) => {
                // Keep a receipt still in use, preserving its original odometer.
                self.seen.push_back(entry);
                entry.1
            }
            None => {
                if self.seen.len() == SEEN {
                    self.seen.pop_front();
                }
                self.seen.push_back((key, odometer));
                odometer
            }
        };
        (0. ..HOLD_M).contains(&(odometer - at))
    }

    fn odometer_at(&self, receipt: Option<f64>) -> Option<f64> {
        let key = receipt?.to_bits();
        self.seen.iter().find(|(k, _)| *k == key).map(|&(_, at)| at)
    }

    /// Keeps a near turn (with its route and position) that the app drops
    /// or pushes further away while the car has not reached it. `previous` is
    /// the source's last accepted snapshot, `candidate` the new one.
    pub fn keep_near_turn(
        &mut self,
        now: f64,
        previous: Option<&Snapshot>,
        candidate: &mut Snapshot,
    ) {
        let Some(odometer) = self.odometer else {
            self.latch = None;
            return;
        };
        // An explicit reroute is different from a missing periodic update.
        // Never restore the previous instruction over an off-route indication.
        if candidate.control.off_route {
            self.latch = None;
            return;
        }
        // The driver ended the route, or arrived: the app goes on with limits
        // and position only, and the turn is not one it lost by a phone jump.
        if candidate.control.route_advertised == Some(false) && !candidate.control.route_present {
            if now - *self.route_over.get_or_insert(now) >= ROUTE_OVER_S {
                self.latch = None;
                return;
            }
        } else {
            self.route_over = None;
        }
        if self.latch.as_ref().is_some_and(|l| {
            l.kept.source != candidate.source
                || l.kept.session_id != candidate.session_id
                || candidate.lifecycle != Lifecycle::Guiding
                || odometer < l.odometer
                || odometer - l.odometer > l.distance_m + PASS_M
                || !recent_turn(&l.kept, now)
        }) {
            // The previous snapshot may be our own held copy, stamped again
            // for display. Never latch that copy as a new turn on expiry.
            self.latch = None;
            return;
        }
        if self.latch.is_none() {
            let Some(prev) = previous.filter(|p| {
                p.source == candidate.source
                    && p.session_id == candidate.session_id
                    && p.lifecycle == Lifecycle::Guiding
                    && candidate.lifecycle == Lifecycle::Guiding
                    && !p.control.off_route
                    && p.control.current.present
                    && recent_turn(p, now)
            }) else {
                return;
            };
            let at = self
                .odometer_at(prev.control.current.received_mono_s)
                .unwrap_or(odometer);
            if odometer < at {
                return;
            }
            let remaining = prev.control.current.distance_m - (odometer - at);
            let same = candidate.control.current.present
                && candidate.control.current.turn_type == prev.control.current.turn_type;
            if !(PASS_M..=LATCH_M).contains(&remaining)
                || (same && candidate.control.current.distance_m <= remaining + PASS_M)
            {
                return;
            }
            self.latch = Some(Latch {
                kept: prev.clone(),
                odometer: at,
                distance_m: prev.control.current.distance_m,
            });
        }
        let Some(latch) = &self.latch else { return };
        let moved = odometer - latch.odometer;
        let remaining = (latch.distance_m - moved).max(0.);
        let c = &mut candidate.control;
        let k = &latch.kept.control;
        if c.current.present && c.current.turn_type == k.current.turn_type {
            // The app has the turn again: trust the distance travelled.
            c.current.distance_m = c.current.distance_m.min(remaining);
            return;
        }
        let receipt = Some(now);
        c.current = k.current.clone();
        c.current.distance_m = remaining;
        c.current.received_mono_s = receipt;
        if k.next.present {
            c.next = k.next.clone();
            c.next.distance_m = (k.next.distance_m - moved).max(remaining);
            c.next.received_mono_s = receipt;
        }
        if k.route_present {
            c.route_present = true;
            c.route_revision = k.route_revision;
            c.route_received_mono_s = receipt;
            c.route_points = k.route_points.clone();
            c.remaining_distance_m = k.remaining_distance_m;
            c.remaining_time_s = k.remaining_time_s;
        }
        if k.position_present {
            c.position_present = true;
            // Holding a turn does not turn the old position into a new GPS fix.
            c.position_received_mono_s = k.position_received_mono_s;
            c.position_latitude = k.position_latitude;
            c.position_longitude = k.position_longitude;
            c.position_heading_deg = k.position_heading_deg;
            c.position_speed_kph = k.position_speed_kph;
            c.position_road_name = k.position_road_name.clone();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Control, Instruction, Lifecycle, Snapshot, Source};
    use super::{GuidanceHold, HOLD_MAX_S};

    fn snap(seq: u64, now: f64, turn: Option<(i64, f64)>, lat: f64) -> Snapshot {
        let mut control = Control::default();
        if let Some((turn_type, distance_m)) = turn {
            control.current = Instruction {
                present: true,
                turn_type,
                distance_m,
                received_mono_s: Some(now),
                ..Instruction::default()
            };
        }
        control.route_present = true;
        control.route_revision = Some(seq);
        control.route_received_mono_s = Some(now);
        control.position_present = true;
        control.position_received_mono_s = Some(now);
        control.position_latitude = lat;
        Snapshot {
            source: Source::CarrotNaviV2,
            session_id: "s".into(),
            sequence: seq,
            lifecycle: Lifecycle::Guiding,
            received_mono_s: now,
            activation_epoch: 0,
            control,
            owner_received_mono_s: None,
            original_json: None,
        }
    }

    #[test]
    fn off_route_cancels_a_held_turn_and_prevents_relatching() {
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(1000.));
        let before = snap(1, 0., Some((12, 29.)), 37.3038);
        assert!(hold.holds(0., Some(0.)));
        let mut waiting = snap(2, 1., None, 37.3037);
        hold.keep_near_turn(1., Some(&before), &mut waiting);
        assert!(waiting.control.current.present);

        let mut away = snap(3, 2., None, 37.3040);
        away.control.off_route = true;
        hold.keep_near_turn(2., Some(&waiting), &mut away);
        assert!(away.control.off_route);
        assert!(!away.control.current.present);
        assert_eq!(away.control.route_revision, Some(3));
        assert_eq!(away.control.position_latitude, 37.3040);
        assert!(hold.latch.is_none());

        let mut next = snap(4, 3., None, 37.3041);
        hold.keep_near_turn(3., Some(&away), &mut next);
        assert!(!next.control.current.present);
        let mut away = snap(5, 4., None, 37.3042);
        away.control.off_route = true;
        hold.keep_near_turn(4., Some(&before), &mut away);
        assert!(!away.control.current.present);
    }

    /// 00000cff: left turn (12) 29 m ahead, the phone's position jumps at
    /// the red light and TMAP drops the turn; after 21 m it says "26 m".
    #[test]
    fn a_near_turn_survives_a_position_jump_at_a_standstill() {
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(1000.));
        let before = snap(1, 0., Some((12, 29.)), 37.3038);
        assert!(hold.holds(0., before.control.current.received_mono_s));
        let mut jumped = snap(2, 72., None, 37.3037);
        hold.keep_near_turn(72., Some(&before), &mut jumped);
        assert!(jumped.control.current.present);
        assert_eq!(
            (
                jumped.control.current.turn_type,
                jumped.control.current.distance_m
            ),
            (12, 29.)
        );
        assert_eq!(
            jumped.control.route_revision,
            Some(1),
            "route from before the jump"
        );
        assert_eq!(jumped.control.position_latitude, 37.3038);
        // Pulling away: still dropped, counted down by the odometer.
        hold.set_odometer(Some(1015.));
        let mut moving = snap(3, 86., None, 37.3037);
        hold.keep_near_turn(86., Some(&jumped), &mut moving);
        assert_eq!(moving.control.current.distance_m, 14.);
        // Back as "26 m" while the car is 8 m from it.
        hold.set_odometer(Some(1021.));
        let mut back = snap(4, 87., Some((12, 26.)), 37.3039);
        hold.keep_near_turn(87., Some(&moving), &mut back);
        assert_eq!(back.control.current.distance_m, 8.);
        assert_eq!(
            back.control.route_revision,
            Some(4),
            "the app's own route once it has the turn"
        );
        // Through the junction: the app moves on and is believed.
        hold.set_odometer(Some(1040.));
        let mut after = snap(5, 90., Some((7, 6300.)), 37.3040);
        hold.keep_near_turn(90., Some(&back), &mut after);
        assert_eq!(
            (
                after.control.current.turn_type,
                after.control.current.distance_m
            ),
            (7, 6300.)
        );
    }

    #[test]
    fn a_republished_turn_expires_at_the_original_receipt() {
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(10.));
        let mut before = snap(1, 20., Some((12, 29.)), 37.);
        before.control.current.received_mono_s = Some(0.);
        let mut first = snap(2, 72., None, 37.);
        hold.keep_near_turn(72., Some(&before), &mut first);
        assert!(first.control.current.present);
        let mut again = snap(3, HOLD_MAX_S - 1., None, 37.);
        hold.keep_near_turn(HOLD_MAX_S - 1., Some(&first), &mut again);
        assert!(again.control.current.present);
        let mut expired = snap(4, HOLD_MAX_S, None, 37.);
        hold.keep_near_turn(HOLD_MAX_S, Some(&again), &mut expired);
        assert!(!expired.control.current.present);
        assert_eq!(expired.control.route_revision, Some(4));
        let mut stale = snap(5, HOLD_MAX_S + 1., None, 37.);
        hold.keep_near_turn(HOLD_MAX_S + 1., Some(&before), &mut stale);
        assert!(!stale.control.current.present);
    }

    #[test]
    fn a_clock_or_odometer_reset_must_not_extend_a_turn() {
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(20.));
        assert!(!hold.holds(1., Some(2.)));
        assert!(hold.holds(2., Some(2.)));
        let before = snap(1, 2., Some((12, 29.)), 37.);
        let mut jumped = snap(2, 3., None, 37.);
        hold.keep_near_turn(3., Some(&before), &mut jumped);
        assert!(jumped.control.current.present);
        hold.set_odometer(Some(0.));
        assert!(!hold.holds(4., Some(2.)));
        let mut reset = snap(3, 4., None, 37.);
        hold.keep_near_turn(4., Some(&jumped), &mut reset);
        assert!(!reset.control.current.present);
    }

    #[test]
    fn the_app_moves_on_at_the_turn_or_far_from_it() {
        // Reached the turn (8 m left of 29 m): normal advance.
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(0.));
        let before = snap(1, 0., Some((12, 29.)), 0.);
        assert!(hold.holds(0., before.control.current.received_mono_s));
        hold.set_odometer(Some(21.));
        let mut next = snap(2, 5., Some((13, 400.)), 0.);
        hold.keep_near_turn(5., Some(&before), &mut next);
        assert_eq!(next.control.current.turn_type, 13);
        // A turn 300 m away is not kept (reroutes far from it are the app's call).
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(0.));
        let far = snap(1, 0., Some((12, 300.)), 0.);
        let mut rerouted = snap(2, 5., Some((13, 250.)), 0.);
        hold.keep_near_turn(5., Some(&far), &mut rerouted);
        assert_eq!(rerouted.control.current.turn_type, 13);
        // Without the car's odometer nothing is kept.
        let mut hold = GuidanceHold::default();
        let mut dropped = snap(2, 5., None, 0.);
        hold.keep_near_turn(5., Some(&before), &mut dropped);
        assert!(!dropped.control.current.present);
    }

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
    fn other_updates_do_not_rearm_a_limit_that_was_passed() {
        let mut hold = GuidanceHold::default();
        for step in 0..50 {
            hold.set_odometer(Some(f64::from(step) * 10.));
            let now = 1. + f64::from(step);
            // A moving guidance item, unchanged speed item, selection order.
            assert!(hold.holds(now, Some(now)));
            assert_eq!(hold.near(Some(1.)), step < 5, "step {step}");
        }
        assert!(hold.near(Some(51.)));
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
    fn holding_a_turn_does_not_renew_the_position() {
        let mut hold = GuidanceHold::default();
        hold.set_odometer(Some(100.));
        let mut before = snap(1, 10., Some((12, 29.)), f64::default());
        before.control.position_received_mono_s = Some(9.);
        assert!(hold.holds(10., Some(10.)));
        let mut missing = snap(2, 11., None, f64::default());
        missing.control.position_present = false;
        missing.control.position_received_mono_s = None;
        hold.keep_near_turn(11., Some(&before), &mut missing);
        assert!(missing.control.current.present);
        assert_eq!(missing.control.position_received_mono_s, Some(9.));
        let mut again = snap(3, 15., None, f64::default());
        hold.keep_near_turn(15., Some(&missing), &mut again);
        assert!(again.control.current.present);
        assert_eq!(again.control.position_received_mono_s, Some(9.));
        let mut back = snap(4, 16., Some((12, 29.)), f64::default());
        hold.keep_near_turn(16., Some(&again), &mut back);
        assert_eq!(back.control.position_received_mono_s, Some(16.));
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
