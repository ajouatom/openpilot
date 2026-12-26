//! Does the driver refuse a lane change that the model still follows? CD210
//! gets a change as one pulse and steers by it for 5 s, whatever has become of
//! it in `DesireHelper`. When this says so, the change ends and drivingd empties
//! that memory (`turn_memory`).
use crate::lever::LaneCrossing;

/// Model frames from the start on for which the model follows a change (5 s).
const REMEMBERED: u32 = 100;
/// A latched lever that is let go can spring into the other detent (6f/35).
const SPRING_FRAMES: u32 = 10;

/// The change the model still follows, until its line is crossed.
#[derive(Debug, Default)]
pub struct Refusal {
    /// 1 left, 2 right, 0 none.
    side: u8,
    age: u32,
    crossing: LaneCrossing,
    spring: u32,
}

impl Refusal {
    /// A change to `side` starts. True where the model still follows one to the
    /// other side: with both in its memory it goes on with the old one.
    pub fn watch(&mut self, side: u8) -> bool {
        let other = self.side != 0 && self.side != side;
        *self = Self {
            side,
            ..Self::default()
        };
        other
    }

    /// Once per model frame; the sides (0 none) the lever is latched to and was
    /// pressed to since the last one, and whether the change still `runs`. True
    /// once, when the driver refuses the change before its line.
    pub fn update(
        &mut self,
        latched: u8,
        press: u8,
        runs: bool,
        lane_lines: &[Vec<f64>; 4],
    ) -> bool {
        if self.side == 0 {
            return false;
        }
        self.age += 1;
        if self.age >= REMEMBERED && !runs {
            *self = Self::default();
            return false;
        }
        if self.crossing.update(lane_lines, self.side == 1) >= 0. {
            return false;
        }
        let other = 3 - self.side;
        let by_lever = latched == other || press == other && self.spring == 0;
        self.spring = if latched == self.side {
            SPRING_FRAMES
        } else {
            self.spring.saturating_sub(1)
        };
        if by_lever {
            *self = Self::default();
        }
        by_lever
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The car `y` m from both lines beside it.
    fn lines(y: f64) -> [Vec<f64>; 4] {
        [vec![-5.], vec![-y], vec![y], vec![5.]]
    }

    fn started(side: u8) -> Refusal {
        let mut change = Refusal::default();
        assert!(!change.watch(side));
        assert!(!change.update(0, 0, true, &lines(1.8)));
        change
    }

    /// The frame, from 1, of `frames` in which the change is refused.
    fn refused(change: &mut Refusal, input: (u8, u8), y: f64, frames: usize) -> Option<usize> {
        let (latched, press) = input;
        let told: Vec<_> = (1..=frames)
            .filter(|_| change.update(latched, press, false, &lines(y)))
            .collect();
        assert!(told.len() < 2, "said once");
        told.first().copied()
    }

    #[test]
    fn the_lever_to_the_other_side_refuses_before_the_line() {
        for (side, other) in [(1, 2), (2, 1)] {
            for input in [(0, other), (other, 0)] {
                assert_eq!(refused(&mut started(side), input, 0.5, 40), Some(1));
                // After it the next press is the next change's.
                let mut change = started(side);
                assert_eq!(refused(&mut change, (0, 0), 0.3, 1), None);
                assert_eq!(refused(&mut change, input, 1.9, 40), None);
            }
            assert_eq!(refused(&mut started(side), (0, side), 0.5, 40), None);
            // Let go, the latched lever springs over for a moment.
            let mut change = started(side);
            assert_eq!(refused(&mut change, (side, 0), 1.1, 3), None);
            assert_eq!(refused(&mut change, (0, other), 1.1, 10), None);
            assert_eq!(refused(&mut change, (0, other), 1.1, 40), Some(1));
        }
    }

    #[test]
    fn it_listens_for_as_long_as_the_model_follows_or_the_change_runs() {
        for (runs, heard) in [(false, false), (true, true)] {
            let mut change = started(1);
            for _ in 0..200 {
                assert!(!change.update(0, 0, runs, &lines(1.5)));
            }
            assert_eq!(change.update(0, 2, runs, &lines(1.5)), heard);
        }
    }

    #[test]
    fn a_change_to_the_other_side_replaces_the_one_still_remembered() {
        let mut change = started(1);
        assert!(!change.watch(1), "the next lane to the same side");
        assert_eq!(refused(&mut change, (0, 0), 0.3, 1), None);
        assert_eq!(refused(&mut change, (0, 0), 1.9, 60), None);
        assert!(change.watch(2), "also when it is over its line");
        assert_eq!(refused(&mut change, (0, 1), 1.8, 40), Some(1));
    }
}

/// The refusal in `DesireHelper`, on a car that shows the lamp only, a Kick car
/// and a Tesla.
#[cfg(test)]
mod helper_tests {
    use crate::{
        helper::DesireHelper,
        ported_tests::{kick_road, step, three_lanes},
        types::{Config, Input, State},
    };

    fn lamp(road: &mut Input, side: u8) {
        (road.car.left_blinker, road.car.right_blinker) = (side == 1, side == 2);
    }

    /// The driver's one-touch change to `side` runs at 72 km/h.
    fn started(car: &str, side: u8) -> (DesireHelper, Input) {
        let (mut helper, mut road) = match car {
            "kick" => kick_road(),
            _ => (
                DesireHelper::new(true, None).with_tesla(car == "tesla", 1),
                three_lanes(),
            ),
        };
        road.car.turn_signal_driver_valid = true;
        road.indicator.valid = true;
        for _ in 0..20 {
            step(&mut helper, &road);
        }
        road.lane_change_prob = 0.5;
        press(&mut road, side, 1);
        lamp(&mut road, side);
        step(&mut helper, &road);
        press(&mut road, 0, 0);
        for _ in 0..3 {
            step(&mut helper, &road);
        }
        assert_eq!(helper.lane_change_state, State::Starting, "{car} {side}");
        assert_eq!(helper.desire, side + 2);
        (helper, road)
    }

    fn press(road: &mut Input, side: u8, lever: u8) {
        road.car.turn_signal_driver_direction = side;
        road.car.blinker_lever = lever;
        if side != 0 {
            road.car.stalk_counts[usize::from(side) - 1] += 1;
        }
    }

    #[test]
    fn a_tap_to_the_other_side_ends_the_change_and_asks_for_nothing() {
        for car in ["lamp", "kick", "tesla"] {
            for (side, other) in [(1, 2), (2, 1)] {
                let (mut helper, mut road) = started(car, side);
                press(&mut road, other, 1);
                for frame in 0..60 {
                    assert_eq!(step(&mut helper, &road), State::Off, "{car} {side}");
                    assert_eq!(helper.lane_change_refused, frame == 0);
                    if frame == 4 {
                        press(&mut road, 0, 0);
                    }
                }
                lamp(&mut road, 0);
                step(&mut helper, &road);
                // The next press asks as always, also to the other side.
                press(&mut road, other, 1);
                lamp(&mut road, other);
                step(&mut helper, &road);
                assert_eq!(step(&mut helper, &road), State::Starting, "{car} {side}");
                assert_eq!(helper.desire, other + 2);
            }
        }
    }

    /// The car lights the lamp of the tap some frames later (48/4), at times with
    /// the lamp of the refused change still on.
    #[test]
    fn a_lamp_that_follows_the_refusing_tap_late_asks_for_nothing() {
        for car in ["lamp", "kick"] {
            for (side, other) in [(1, 2), (2, 1)] {
                // Both lamps in the frame of the press are the hazard lights.
                for (late, both) in (0..=12).flat_map(|late| [(late, 0), (late + 1, 3)]) {
                    let (mut helper, mut road) = started(car, side);
                    press(&mut road, other, 1);
                    lamp(&mut road, 0);
                    for frame in 0..60 {
                        if frame == 4 {
                            press(&mut road, 0, 0);
                        }
                        if frame == late {
                            (road.car.left_blinker, road.car.right_blinker) = (true, true);
                        }
                        if frame == late + both {
                            lamp(&mut road, other);
                        }
                        let state = step(&mut helper, &road);
                        assert_eq!(state, State::Off, "{car} {side} {late} {both} {frame}");
                    }
                    press(&mut road, other, 1);
                    step(&mut helper, &road);
                    assert_eq!(step(&mut helper, &road), State::Starting, "{car} {side}");
                    assert_eq!(helper.desire, other + 2);
                }
            }
        }
    }

    #[test]
    fn a_phone_request_after_the_refusing_tap_is_heard() {
        let (helper, mut road) = started("kick", 1);
        let mut helper = helper.with_kick(true);
        press(&mut road, 2, 1);
        lamp(&mut road, 0);
        step(&mut helper, &road);
        press(&mut road, 0, 0);
        for _ in 0..40 {
            assert_eq!(step(&mut helper, &road), State::Off);
        }
        road.indicator.bluetooth_lane = 2;
        lamp(&mut road, 2);
        step(&mut helper, &road);
        assert_eq!(step(&mut helper, &road), State::Starting);
        assert_eq!(helper.desire, 4);
    }

    #[test]
    fn a_lever_latched_to_the_other_side_asks_for_that_side() {
        for car in ["lamp", "kick"] {
            for (side, other) in [(1, 2), (2, 1)] {
                // Frames in the one-touch detent, and until the lamp follows.
                for (detent, dark) in [(1, 3), (1, 1), (1, 0), (0, 0)] {
                    let (mut helper, mut road) = started(car, side);
                    press(&mut road, other, if detent == 0 { 2 } else { 1 });
                    let states: Vec<_> = (0..6)
                        .map(|frame| {
                            if frame == detent {
                                road.car.blinker_lever = 2;
                            }
                            if frame == dark {
                                lamp(&mut road, other);
                            }
                            step(&mut helper, &road);
                            (helper.lane_change_state, helper.lane_change_direction)
                        })
                        .collect();
                    let why = format!("{car} {side} {detent} {dark} {states:?}");
                    let asks = detent.max(dark);
                    assert!(states[..asks].iter().all(|s| s.0 == State::Off), "{why}");
                    assert_eq!(states[asks], (State::PreLaneChange, other), "{why}");
                    assert_eq!(states[asks + 1], (State::Starting, other), "{why}");
                    assert_eq!(helper.desire, other + 2);
                }
            }
        }
    }

    #[test]
    fn a_change_to_the_other_side_leaves_nothing_of_the_old_one() {
        let (mut helper, mut road) = started("lamp", 1);
        // Over the line and done, 2 s after its start.
        for y in [0.3, 2.1, 1.8] {
            road.model.lane_lines[1][0] = y;
            step(&mut helper, &road);
        }
        road.lane_change_prob = 0.;
        lamp(&mut road, 0);
        for _ in 0..40 {
            step(&mut helper, &road);
        }
        assert_eq!(helper.lane_change_state, State::Off);
        press(&mut road, 2, 1);
        lamp(&mut road, 2);
        step(&mut helper, &road);
        assert!(!helper.lane_change_refused);
        assert_eq!(step(&mut helper, &road), State::Starting);
        assert!(helper.lane_change_refused, "the old pulse, not the new one");
        step(&mut helper, &road);
        assert!(!helper.lane_change_refused);
        road.model.orientation_rate_z.clear();
        helper.lane_change_refused = true;
        assert!(helper.update(&road, Config::default, |_| None).is_err());
        assert!(!helper.lane_change_refused);
    }
}
