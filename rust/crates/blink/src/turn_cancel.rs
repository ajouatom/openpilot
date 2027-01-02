//! Driver cancellation of the lamp for one navigation turn.
use super::{turn_journey::Travel, Side};

const OPPOSITE_ANGLE_DEG: f64 = 5.;
const OPPOSITE_TIME: f64 = 0.15;
const MAX_STEERING_GAP: f64 = 0.1;
const NEXT_TURN_TIME: f64 = 0.6;
const TURN_POINT_MARGIN: f64 = 15.;

/// CarrotMan keeps this maneuver code across the prepare and turn phases.
pub fn turn_side(turn_info: i32) -> Option<Side> {
    match turn_info {
        1 => Some(Side::Left),
        2 => Some(Side::Right),
        _ => None,
    }
}

pub struct Input {
    pub now: f64,
    pub navigation: Option<(Side, f64)>,
    pub requested: Option<Side>,
    pub active: Option<(Side, f64)>,
    pub aborted: Option<Side>,
    pub speed: f64,
    pub valid: bool,
    pub standstill: bool,
    pub pressed: bool,
    pub torque: f64,
    pub angle: f64,
}

#[derive(Default)]
pub struct TurnCancel {
    travel: Travel,
    opposite: Option<(Side, f64, f64)>,
    cancelled: Option<(Side, f64)>,
    held_point: Option<(Side, f64)>,
    odometer: Option<f64>,
    next_turn: Option<(Side, f64, f64)>,
}

impl TurnCancel {
    // Consume repeated cues for the cancelled point. A distinct same-side
    // cue may wait for confirmation but must match the *new* route point.
    pub fn distinct_cue(&self, active: Option<(Side, f64)>, nav: Option<(Side, f64)>) -> bool {
        let (Some((side, old)), Some((a, distance)), Some((n, remaining)), Some(travelled)) =
            (self.cancelled, active, nav, self.odometer)
        else {
            return false;
        };
        side == a
            && a == n
            && remaining >= 0.
            && travelled + distance >= old + TURN_POINT_MARGIN
            && travelled + remaining >= old + TURN_POINT_MARGIN
            && (distance - remaining).abs() < TURN_POINT_MARGIN
    }

    pub fn update(&mut self, i: Input) -> Option<Side> {
        let travel = self
            .travel
            .update_stopped(i.now, i.speed, i.valid, i.standstill);
        let turn = i
            .navigation
            .zip(travel)
            .and_then(|((side, distance), (_, travelled))| {
                distance.is_finite().then_some((side, distance, travelled))
            });
        self.odometer = travel.map(|(_, distance)| distance);
        // The lamp can outlive the navigation instruction by 30–60 m.
        // Anchor the driver's gesture to that lamp, not the next instruction.
        let held = i.requested.zip(self.odometer).map(|(side, travelled)| {
            let point = i
                .active
                .filter(|&(a, d)| a == side && d.is_finite())
                .map(|(_, remaining)| travelled + remaining)
                .or_else(|| {
                    self.held_point
                        .filter(|&(a, _)| a == side)
                        .map(|(_, at)| at)
                })
                .or_else(|| {
                    turn.filter(|&(a, _, _)| a == side)
                        .map(|(_, remaining, _)| travelled + remaining)
                })
                .unwrap_or(travelled);
            (side, point)
        });
        if held.is_some() || i.requested.is_none() {
            self.held_point = held;
        }

        if let Some((cancelled_side, cancelled_point)) = self.cancelled {
            // Neither lost navigation nor a phase change identifies another turn.
            // For a same-side turn, require that we've reached the old point and
            // that a distinct point ahead remains stable in wheel-distance terms.
            let next = turn.filter(|&(side, distance, travelled)| {
                distance >= 0.
                    && (side != cancelled_side
                        || (travelled >= cancelled_point + 5.
                            && travelled + distance >= cancelled_point + TURN_POINT_MARGIN))
            });
            self.next_turn = next.map(|(side, distance, travelled)| {
                let point = travelled + distance;
                self.next_turn
                    .filter(|&(old_side, old_point, _)| {
                        old_side == side && (point - old_point).abs() < TURN_POINT_MARGIN
                    })
                    .unwrap_or((side, point, i.now))
            });
            if self
                .next_turn
                .is_some_and(|(_, _, since)| i.now - since >= NEXT_TURN_TIME)
            {
                self.cancelled = None;
                self.next_turn = None;
            }
        }

        // Preserve the original immediate abort after turning through 30°.
        // With fresh route evidence it also suppresses a later repeat cue.
        if let Some((side, point)) = held.filter(|&(side, _)| {
            self.cancelled
                .is_none_or(|(cancelled, _)| cancelled != side)
                && i.aborted == Some(side)
                && i.pressed
        }) {
            self.cancelled = Some((side, point));
            self.next_turn = None;
        }
        let gesture = held.filter(|&(side, _)| {
            self.cancelled
                .is_none_or(|(cancelled, _)| cancelled != side)
                && i.pressed
                && i.torque.is_finite()
                && i.torque * side.sign() < 0.
                && i.angle.is_finite()
                && i.angle * side.sign() <= -OPPOSITE_ANGLE_DEG
        });
        self.opposite = gesture.map(|(side, _)| {
            let since = self
                .opposite
                .filter(|&(previous, _, last)| {
                    previous == side && (0. ..=MAX_STEERING_GAP).contains(&(i.now - last))
                })
                .map_or(i.now, |(_, since, _)| since);
            (side, since, i.now)
        });
        if let (Some((side, point)), Some((_, since, _))) = (gesture, self.opposite) {
            if i.now - since >= OPPOSITE_TIME {
                self.cancelled = Some((side, point));
                self.next_turn = None;
                self.opposite = None;
            }
        }
        self.cancelled.map(|(side, _)| side)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(now: f64, side: Side, distance: f64) -> Input {
        Input {
            now,
            navigation: Some((side, distance)),
            requested: Some(side),
            active: None,
            aborted: None,
            speed: 10.,
            valid: true,
            standstill: false,
            pressed: true,
            torque: -side.sign() * 250.,
            angle: -side.sign() * 7.,
        }
    }

    #[test]
    fn current_lamp_survives_early_navigation_change_but_can_still_be_cancelled() {
        for next in [None, Some((Side::Right, 60.)), Some((Side::Left, 400.))] {
            let mut cancel = TurnCancel::default();
            for tick in 0..=4 {
                let now = f64::from(tick) * 0.05;
                let mut sample = input(now, Side::Left, 0.);
                sample.navigation = next;
                sample.active = Some((Side::Left, -10. - now * 10.));
                cancel.update(sample);
            }
            assert_eq!(cancel.cancelled, Some((Side::Left, -10.)));
            assert!(!cancel.distinct_cue(Some((Side::Left, -12.)), next));
            assert!(!cancel.distinct_cue(Some((Side::Left, 0.)), next));
            assert_eq!(
                cancel.distinct_cue(Some((Side::Left, 400.)), next),
                next == Some((Side::Left, 400.))
            );
            for tick in 5..=19 {
                let mut sample = input(f64::from(tick) * 0.05, Side::Left, 0.);
                sample.navigation = next;
                sample.requested = None;
                cancel.update(sample);
            }
            assert_eq!(cancel.cancelled.is_none(), next.is_some());
        }
    }

    #[test]
    fn back_to_back_opposite_turns_can_each_be_cancelled_without_route_delay() {
        let mut cancel = TurnCancel::default();
        for (start, side) in [(0., Side::Left), (0.25, Side::Right)] {
            for tick in 0..=4 {
                let mut sample = input(start + 0.05 * f64::from(tick), side, 20.);
                if tick > 0 {
                    sample.navigation = None;
                }
                cancel.update(sample);
            }
            assert_eq!(cancel.cancelled.unwrap().0, side);
        }
    }

    #[test]
    fn existing_abort_suppresses_the_repeat_cue_without_waiting_for_another_gesture() {
        let mut cancel = TurnCancel::default();
        let mut first = input(10., Side::Right, 18.);
        first.angle = 1.;
        first.aborted = Some(Side::Right);
        assert_eq!(cancel.update(first), Some(Side::Right));
        for tick in 1..=80 {
            let mut repeat = input(10. + f64::from(tick) / 20., Side::Right, 18.);
            repeat.pressed = false;
            repeat.standstill = true;
            repeat.speed = 0.;
            assert_eq!(cancel.update(repeat), Some(Side::Right));
        }
    }

    #[test]
    fn sustained_driver_countersteer_cancels_on_either_side() {
        for side in [Side::Left, Side::Right] {
            let mut cancel = TurnCancel::default();
            for tick in 0..=4 {
                let now = f64::from(tick) * 0.05;
                let expected = (tick >= 3).then_some(side);
                assert_eq!(cancel.update(input(now, side, 60. - 10. * now)), expected);
            }
        }
    }

    #[test]
    fn ignores_noise_automatic_steering_and_wheel_return() {
        for perturb in [
            (|i: &mut Input| i.pressed = false) as fn(&mut Input),
            |i| i.torque = 250.,
            |i| i.angle = 4.,
            |i| i.requested = None,
            |i| i.valid = false,
        ] {
            let mut cancel = TurnCancel::default();
            for tick in 0..=20 {
                let now = f64::from(tick) * 0.05;
                let mut sample = input(now, Side::Left, 60. - 10. * now);
                if tick != 3 {
                    perturb(&mut sample);
                }
                assert_eq!(cancel.update(sample), None);
            }
        }
        let mut cancel = TurnCancel::default();
        for now in [0., 0.2, 0.4] {
            assert_eq!(cancel.update(input(now, Side::Left, 60. - 10. * now)), None);
        }
    }

    #[test]
    fn cancellation_survives_gaps_and_distance_wobble_until_another_turn() {
        let mut cancel = TurnCancel::default();
        for tick in 0..=100 {
            let now = f64::from(tick) * 0.05;
            let remaining = 38. - 10. * now;
            let mut sample = input(now, Side::Left, remaining);
            if tick > 4 {
                sample.pressed = false;
                if (12..=24).contains(&tick) {
                    sample.navigation = None;
                } else if (30..=43).contains(&tick) {
                    sample.navigation = Some((Side::Left, remaining + 40.));
                } else if (69..=71).contains(&tick) {
                    sample.navigation = Some((Side::Left, remaining + 18.));
                } else if tick >= 85 {
                    sample.navigation = Some((Side::Left, remaining + 25.));
                }
            }
            let cancelled = cancel.update(sample);
            if (4..=96).contains(&tick) {
                assert_eq!(cancelled, Some(Side::Left), "tick {tick}");
            } else if tick == 100 {
                assert_eq!(cancelled, None);
            }
        }
    }
}
