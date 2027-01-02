//! TBT turn lifetime anchored to wheel-speed distance, with driver abort
//! evidence. Port of carrot's `tools/jetlink/blink_turn_journey.py`.
use super::{turn_location::Target, Side};

/// A live carrotMan message can still describe a cleared route. Never use
/// its default distance (zero) as proof of a turn at the current location.
pub(crate) fn navigation_distance(navigation: Option<(Side, f64)>, atc_type: &str) -> Option<f64> {
    let (side, distance) = navigation?;
    let phase = atc_type.strip_suffix(" prepare").unwrap_or(atc_type);
    let matches = phase == side.turn()
        || matches!(
            (side, phase),
            (Side::Left, "atc left") | (Side::Right, "atc right")
        );
    (matches && distance.is_finite() && distance >= 0.).then_some(distance)
}

#[derive(Debug, Default)]
pub struct Travel {
    previous: Option<(f64, f64)>,
    distance: f64,
    epoch: u64,
}
impl Travel {
    /// `(epoch, distance)`; a new epoch starts after any gap or invalid speed.
    pub fn update(&mut self, now: f64, speed: f64, valid: bool) -> Option<(u64, f64)> {
        self.update_stopped(now, speed, valid, false)
    }

    /// carrot `Travel.update(standstill=..., gear=...)`: the filtered
    /// estimate can cross zero while the wheels confirm a D stop; keep the
    /// distance anchor through that noise, including a long red light.
    pub fn update_stopped(
        &mut self,
        now: f64,
        speed: f64,
        valid: bool,
        stopped_in_drive: bool,
    ) -> Option<(u64, f64)> {
        let speed = if stopped_in_drive && -0.1 < speed && speed < 0. {
            0.
        } else {
            speed
        };
        let old = self.previous;
        self.previous = (valid && speed.is_finite() && speed >= 0.).then_some((now, speed));
        let Some(current) = self.previous else {
            self.epoch += 1;
            return None;
        };
        if old.is_some_and(|(at, _)| !(now - at > 0. && now - at <= 0.35)) {
            self.epoch += 1;
            return None;
        }
        if let Some((at, old_speed)) = old {
            self.distance += (current.1 + old_speed) * 0.5 * (now - at);
        }
        Some((self.epoch, self.distance))
    }
}

#[derive(Clone, Debug)]
pub struct Active {
    pub direction: Side,
    start: f64,
    end: f64,
    turn: f64,
    epoch: u64,
    heading: f64,
    rotation: f64,
    pub entered: bool,
    target: Option<Target>,
    centred: Option<f64>,
    peak_angle: f64,
}

#[derive(Debug, Default)]
pub struct TurnJourney {
    cue: Option<f64>,
    mode: Option<i32>,
    pub active: Option<Active>,
    pub pending: Option<(Side, f64, Option<Target>)>,
    // Wheel-distance epoch, point and original start of a cancelled turn.
    // A queued next turn must still match live navigation before it can start.
    cancelled_anchor: Option<(u64, f64, f64)>,
    pub reason: &'static str,
    pub cancelled_until: f64,
}

pub struct JourneyInput<'a> {
    pub now: f64,
    pub mode: i32,
    pub valid: bool,
    pub cue: f64,
    pub direction: Option<Side>,
    pub atc_type: &'a str,
    pub travel: Option<(u64, f64)>,
    pub distance: Option<f64>,
    pub speed: f64,
    pub angle: f64,
    pub heading: Option<f64>,
    pub pressed: bool,
    pub torque: f64,
    pub target: Option<Target>,
    pub cancelled: bool,
}

impl TurnJourney {
    pub(crate) fn cancel_current(&mut self) {
        if let Some(active) = self.active.take() {
            self.pending = self.pending.take().filter(|(side, point, _)| {
                *point > active.turn + 10.
                    && (*side != active.direction || *point >= active.turn + 15.)
            });
            self.cancelled_anchor = self
                .pending
                .as_ref()
                .map(|_| (active.epoch, active.turn, active.start));
        }
        self.reason = "driver_opposite";
    }

    pub(crate) fn remaining(&self, travelled: Option<(u64, f64)>) -> Option<(Side, f64)> {
        let active = self.active.as_ref()?;
        let (epoch, metres) = travelled?;
        (epoch == active.epoch).then_some((active.direction, active.turn - metres))
    }

    pub fn new() -> Self {
        Self {
            reason: "idle",
            ..Self::default()
        }
    }

    fn start(
        &mut self,
        now: f64,
        direction: Side,
        distance: f64,
        travel: (u64, f64),
        heading: f64,
        target: Option<Target>,
    ) {
        self.cancelled_anchor = None;
        self.active = Some(Active {
            direction,
            start: now,
            end: travel.1 + distance + 30.,
            turn: travel.1 + distance,
            epoch: travel.0,
            heading,
            rotation: 0.,
            entered: false,
            target,
            centred: None,
            peak_angle: 0.,
        });
        self.reason = "approach";
    }

    pub fn update(&mut self, i: JourneyInput<'_>) -> Option<Side> {
        let previous = self.cue.replace(i.cue);
        let changed = self.mode != Some(i.mode);
        self.mode = Some(i.mode);
        let (Some(travel), Some(heading)) = (i.travel, i.heading) else {
            self.reset("inputs");
            return None;
        };
        if !i.valid
            || i.mode == 0
            || changed
            || i.cancelled
            || ![i.now, i.cue, i.speed, i.angle, heading, i.torque, travel.1]
                .iter()
                .all(|v| v.is_finite())
        {
            self.reset("inputs");
            return None;
        }
        // A wheel-distance epoch can outlive a route. Forget its queued cue
        // both before and after cancellation, without releasing the driver's
        // separate suppression of the original turn or ending a lit turn.
        if i.distance.is_none() {
            self.pending = None;
            self.cancelled_anchor = None;
        }
        let fresh = previous.is_some_and(|p| p != i.cue)
            && (0. ..0.35).contains(&(i.now - i.cue))
            && i.direction.is_some_and(|d| i.atc_type == d.turn())
            && i.distance
                .is_some_and(|d| d.is_finite() && (0. ..=250.).contains(&d))
            && i.now >= self.cancelled_until;
        if let (Some((epoch, old, start)), Some((side, point, target))) =
            (self.cancelled_anchor, self.pending.as_ref())
        {
            let remaining = *point - travel.1;
            if epoch != travel.0
                || i.now < start
                || i.now - start >= 300.
                || remaining < 0.
                || (target.is_some()
                    && i.target.is_some()
                    && target.as_ref().map(|t| &t.2) != i.target.as_ref().map(|t| &t.2))
            {
                self.pending = None;
                self.cancelled_anchor = None;
            } else if i.now >= self.cancelled_until
                && travel.1 >= old + 5.
                && remaining <= 250.
                && i.atc_type == side.turn()
                && i.distance.is_some_and(|d| {
                    (0. ..=250.).contains(&d)
                        && (remaining - d).abs() < 15.
                        && travel.1 + d > old + 10.
                })
            {
                let (direction, _, target) = self.pending.take().expect("queued turn");
                self.start(i.now, direction, remaining, travel, heading, target);
                self.reason = "approach";
                return Some(direction);
            } else if !fresh || i.distance.is_some_and(|d| travel.1 + d <= old + 10.) {
                // Repeated prompts for the cancelled junction do not consume
                // the one-shot cue already received for the next junction.
                return None;
            } else {
                self.pending = None;
                self.cancelled_anchor = None;
            }
        }
        if fresh {
            let direction = i.direction.expect("checked");
            let distance = i.distance.expect("checked");
            if let Some(a) = &self.active {
                let next_turn = travel.1 + distance;
                let same_target = a.target.is_some() && i.target.is_some() && a.target == i.target;
                // Repeated audio for the same approach must not push the end away.
                if !same_target && next_turn > a.turn + 10. {
                    self.pending = Some((direction, next_turn, i.target.clone()));
                }
            } else {
                self.start(
                    i.now,
                    direction,
                    distance,
                    travel,
                    heading,
                    i.target.clone(),
                );
            }
        }
        let Some(a) = &mut self.active else {
            return None;
        };
        if a.epoch != travel.0
            || i.now - a.start >= 300.
            || (a.target.is_some()
                && i.target.is_some()
                && a.target.as_ref().map(|t| &t.2) != i.target.as_ref().map(|t| &t.2))
        {
            self.reset("route_or_distance");
            return None;
        }
        let sign = a.direction.sign();
        let turn = heading - a.heading;
        let delta = turn.sin().atan2(turn.cos()) * -sign;
        a.heading = heading;
        if i.speed >= 1. / 3.6 {
            a.rotation += delta;
        }
        a.peak_angle = a.peak_angle.max(i.angle * sign);
        a.entered |= i.angle * sign >= 30. && a.rotation >= 20f64.to_radians();
        // Steering through centre into the opposite direction abandons a turn.
        let opposite = a.peak_angle >= 30.
            && i.pressed
            && i.torque * sign < 0.
            && i.angle * sign < 0.
            && i.speed >= 1. / 3.6;
        if opposite {
            self.cancel_current();
            self.cancelled_until = i.now + 3.;
            return None;
        }
        let centred = i.angle.abs() <= 10. && i.speed >= 1. / 3.6;
        a.centred = if centred {
            Some(a.centred.unwrap_or(i.now))
        } else {
            None
        };
        let complete = a.centred.is_some_and(|since| i.now - since >= 0.4);
        // Only a turn with measured rotation and selected-side steering ends
        // on wheel return; approach waits must not end at a straight wheel.
        let returned =
            a.entered && a.peak_angle > 30. && i.angle.abs() <= 20. && i.speed >= 1. / 3.6;
        let expired = travel.1 >= a.end && (complete || travel.1 >= a.end + 30.);
        if returned || expired {
            self.active = None;
            self.reason = "completed";
            if let Some((next_direction, next_turn, next_target)) = self.pending.take() {
                if next_turn - travel.1 > -30. && next_turn - travel.1 <= 250. {
                    self.start(
                        i.now,
                        next_direction,
                        next_turn - travel.1,
                        travel,
                        heading,
                        next_target,
                    );
                }
            }
        }
        if let Some(a) = &self.active {
            self.reason = if a.entered { "turning" } else { "approach" };
            return Some(a.direction);
        }
        None
    }

    fn reset(&mut self, reason: &'static str) {
        self.active = None;
        self.pending = None;
        self.cancelled_anchor = None;
        self.reason = reason;
    }
}

#[cfg(test)]
mod cancellation_tests {
    use super::*;

    fn observation(
        now: f64,
        travel: f64,
        side: Side,
        distance: f64,
        cue: f64,
    ) -> JourneyInput<'static> {
        JourneyInput {
            now,
            mode: 2,
            valid: true,
            cue,
            direction: Some(side),
            atc_type: side.turn(),
            travel: Some((4, travel)),
            distance: Some(distance),
            speed: 10.,
            angle: 0.,
            heading: Some(0.),
            pressed: false,
            torque: 0.,
            target: None,
            cancelled: false,
        }
    }

    fn queued(side: Side) -> TurnJourney {
        let mut j = TurnJourney::new();
        assert_eq!(j.update(observation(1., 0., Side::Left, 30., 0.)), None);
        assert_eq!(
            j.update(observation(1.1, 1., Side::Left, 29., 1.1)),
            Some(Side::Left)
        );
        assert_eq!(
            j.update(observation(1.2, 2., side, 58., 1.2)),
            Some(Side::Left)
        );
        assert_eq!(j.pending.as_ref().unwrap().0, side);
        j
    }

    #[test]
    fn cancel_only_the_active_turn_and_keep_the_distinct_one_shot_cue() {
        for next in [Side::Left, Side::Right] {
            let mut j = queued(next);
            j.cancel_current();
            assert_eq!(j.update(observation(1.3, 3., Side::Left, 27., 1.3)), None);
            assert_eq!(j.update(observation(3., 20., next, 40., 1.3)), None);
            assert_eq!(j.update(observation(4.6, 36., next, 24., 1.3)), Some(next));
            assert_eq!(j.remaining(Some((4, 36.))), Some((next, 24.)));
            assert!(j.pending.is_none());
        }
    }

    #[test]
    fn a_lost_route_cannot_restore_a_queued_turn_in_the_same_travel_epoch() {
        for (nav, phase) in [
            (None, "turn right"),
            (Some((Side::Right, 0.)), "none"),
            (Some((Side::Right, -1.)), "turn right"),
            (Some((Side::Left, 50.)), "turn right"),
            (Some((Side::Right, f64::NAN)), "turn right"),
        ] {
            for cancel_first in [false, true] {
                let mut j = queued(Side::Right);
                if cancel_first {
                    j.cancel_current();
                }
                let mut lost = observation(2., 10., Side::Right, 50., 1.2);
                lost.atc_type = phase;
                lost.distance = navigation_distance(nav, phase);
                assert_eq!(j.update(lost), (!cancel_first).then_some(Side::Left));
                assert!(j.pending.is_none() && j.cancelled_anchor.is_none());
                if !cancel_first {
                    j.cancel_current();
                }
                assert_eq!(j.update(observation(4.6, 36., Side::Right, 24., 1.2)), None);
                assert_eq!(
                    j.update(observation(4.7, 37., Side::Right, 23., 4.7)),
                    Some(Side::Right)
                );
            }
        }
    }

    #[test]
    fn continuous_prepare_and_turn_phases_preserve_the_next_cue() {
        let mut j = queued(Side::Right);
        j.cancel_current();
        for phase in ["turn right prepare", "atc right", "turn right"] {
            let mut next = observation(2., 10., Side::Right, 50., 1.2);
            next.atc_type = phase;
            next.distance = navigation_distance(Some((Side::Right, 50.)), phase);
            assert_eq!(j.update(next), None);
            assert!(j.pending.is_some());
        }
        assert_eq!(
            j.update(observation(4.6, 36., Side::Right, 24., 1.2)),
            Some(Side::Right)
        );
    }

    #[test]
    fn an_immediate_abort_also_preserves_only_revalidated_future_turns() {
        for changed in [false, true] {
            let mut j = queued(Side::Right);
            let mut peak = observation(1.3, 3., Side::Right, 57., 1.2);
            peak.angle = 32.;
            assert_eq!(j.update(peak), Some(Side::Left));
            let mut reverse = observation(1.4, 4., Side::Right, 56., 1.2);
            reverse.pressed = true;
            reverse.angle = -1.;
            reverse.torque = -100.;
            assert_eq!(j.update(reverse), None);
            assert!(j.active.is_none());
            assert_eq!(j.update(observation(4.5, 35., Side::Left, 25., 1.2)), None);
            let mut next = observation(4.6, 36., Side::Right, 24., 1.2);
            if changed {
                next.travel = Some((5, 36.));
            }
            assert_eq!(j.update(next), (!changed).then_some(Side::Right));
            assert!(j.pending.is_none());
        }
    }
}
