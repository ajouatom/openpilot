//! Does the driver refuse a lane change that the model still follows? CD210
//! gets a change as one pulse and steers by it for 5 s, whatever has become of
//! it in `DesireHelper`: on 12-24 the change was off, the driver pushed right
//! for 3 s, and the car still went over the line on the left (77/206). When the hand
//! or, in the helper, the lever says so, the change ends and drivingd empties that
//! memory (`turn_memory`).
use crate::lever::LaneCrossing;

/// Model frames from the start on for which the model follows a change (5 s).
const REMEMBERED: u32 = 100;
/// A hand that means it pushes in six of ten frames (0.3 s of half a second). With
/// the lever still latched to that side it mostly steers through the change: there
/// it takes 0.75 s in a row.
const PUSH_FRAMES: u32 = 6;
const PUSH_WINDOW: u32 = (1 << 10) - 1;
const HELD_FRAMES: u32 = 15;
/// Within a metre of the line such a push mostly settles the car in the new
/// lane. There it is a refusal once the car has come back this far, at no more
/// than 0.8 m/s: in a crossing the line jumps to the car's other side.
const BACK_M: f64 = 0.6;
const BACK_STEP_M: f64 = 0.04;

/// The change the model still follows, until its line is crossed.
#[derive(Debug, Default)]
pub struct Refusal {
    /// 1 left, 2 right, 0 none.
    side: u8,
    age: u32,
    crossing: LaneCrossing,
    /// Frames in which the hand pushed against it, the last in bit 0.
    against: u32,
    pushed: bool,
    back: f64,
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

    /// Is the change before its line, so that `by_hand` says when the hand ends it?
    pub fn watches(&self) -> bool {
        self.side != 0 && self.crossing.since < 0.
    }

    /// The change is over its line. A watch that began anew on the line cannot see that:
    /// for it the car never came near.
    pub fn crossed(&mut self) {
        self.crossing.since = 0.;
    }

    /// Once per model frame, first: the side of the change that the model still follows
    /// before its line, 0 for none. It counts for as long as it still `runs`.
    pub fn follow(&mut self, runs: bool, lane_lines: &[Vec<f64>; 4]) -> u8 {
        if self.side == 0 {
            return 0;
        }
        self.age += 1;
        if self.age >= REMEMBERED && !runs {
            *self = Self::default();
        } else {
            self.crossing.update(lane_lines, self.side == 1);
        }
        if self.watches() {
            self.side
        } else {
            0
        }
    }

    /// Then the side (0 none) the hand pushes to, and whether the lever is `held`
    /// latched to the change. True once, when the hand refuses it before its line.
    pub fn by_hand(&mut self, push: u8, held: bool) -> bool {
        if !self.watches() {
            return false;
        }
        let other = 3 - self.side;
        self.against = self.against << 1 | u32::from(push == other);
        let long = if held {
            self.against.trailing_ones() >= HELD_FRAMES
        } else {
            (self.against & PUSH_WINDOW).count_ones() >= PUSH_FRAMES
        };
        self.pushed = (self.pushed || push == other && long) && push != self.side;
        self.back = self.crossing.back().min(self.back + BACK_STEP_M);
        let refused = self.pushed && (!self.crossing.near() || self.back >= BACK_M);
        if refused {
            *self = Self::default();
        }
        refused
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
        assert_eq!(change.follow(true, &lines(1.8)), side);
        change
    }

    /// The frame, from 1, of `frames` in which the hand refuses the change.
    fn refused(change: &mut Refusal, input: (u8, bool), y: f64, frames: usize) -> Option<usize> {
        let (push, held) = input;
        let told: Vec<_> = (1..=frames)
            .filter(|_| {
                change.follow(false, &lines(y));
                change.by_hand(push, held)
            })
            .collect();
        assert!(told.len() < 2, "said once");
        told.first().copied()
    }

    #[test]
    fn a_push_inside_the_lane_refuses_and_a_touch_does_not() {
        for (side, other) in [(1, 2), (2, 1)] {
            for (held, frames) in [(false, 6), (true, 15)] {
                let mut change = started(side);
                for toward in [side, 0] {
                    let hand = (other, held);
                    assert_eq!(refused(&mut change, hand, 1.1, frames - 1), None);
                    assert_eq!(refused(&mut change, (toward, held), 1.1, 9), None);
                }
                let told = refused(&mut change, (other, held), 1.1, 40);
                assert_eq!(told, Some(frames));
                let mut nothing = Refusal::default();
                assert_eq!(refused(&mut nothing, (other, held), 1.1, 40), None);
            }
            // With a break in it: enough within half a second, not latched.
            for held in [false, true] {
                let mut change = started(side);
                assert_eq!(refused(&mut change, (other, held), 1.1, 3), None);
                assert_eq!(refused(&mut change, (0, held), 1.1, 4), None);
                let told = refused(&mut change, (other, held), 1.1, 3);
                assert_eq!(told, (!held).then_some(3));
            }
        }
    }

    #[test]
    fn at_the_line_the_car_has_to_come_back_first() {
        for (side, other) in [(1, 2), (2, 1)] {
            let push = (other, false);
            let mut change = started(side);
            assert_eq!(refused(&mut change, push, 0.3, 40), None);
            assert_eq!(refused(&mut change, (0, false), 0.85, 20), None);
            // The hand may be off by then, but not back with the change.
            assert_eq!(refused(&mut change, (0, false), 0.95, 20), Some(2));
            let mut change = started(side);
            assert_eq!(refused(&mut change, push, 0.3, 10), None);
            assert_eq!(refused(&mut change, (side, false), 0.3, 1), None);
            assert_eq!(refused(&mut change, (0, false), 1.7, 60), None);
            // In a crossing the line slides over within a few frames.
            let mut change = started(side);
            assert_eq!(refused(&mut change, push, 0.3, 10), None);
            for y in [0.6, 1.2, 1.7] {
                assert_eq!(refused(&mut change, push, y, 3), None);
            }
            assert_eq!(refused(&mut change, push, 2.4, 40), None);
        }
    }

    #[test]
    fn it_listens_for_as_long_as_the_model_follows_or_the_change_runs() {
        for (runs, heard) in [(false, false), (true, true)] {
            let mut change = started(1);
            for _ in 0..200 {
                change.follow(runs, &lines(1.5));
            }
            assert_eq!(change.follow(runs, &lines(1.5)) == 1, heard);
            let pushed = (0..6).any(|_| {
                change.follow(runs, &lines(1.5));
                change.by_hand(2, false)
            });
            assert_eq!(pushed, heard);
        }
    }

    #[test]
    fn a_change_to_the_other_side_replaces_the_one_still_remembered() {
        let mut change = started(1);
        assert!(!change.watch(1), "the next lane to the same side");
        assert_eq!(refused(&mut change, (0, false), 0.3, 1), None);
        assert_eq!(refused(&mut change, (0, false), 1.9, 60), None);
        assert_eq!(change.follow(false, &lines(1.9)), 0, "over its line");
        assert!(change.watch(2), "also when it is over its line");
        assert_eq!(change.follow(false, &lines(1.8)), 2);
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
            // An Ioniq 5 PE with the Kick switched off.
            "stalk" => {
                let (helper, mut road) = kick_road();
                road.indicator.config = Some(crate::types::IndicatorConfig::default());
                (helper, road)
            }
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

    #[test]
    fn only_a_pressed_wheel_refuses_a_running_change() {
        for (side, torque) in [(1, -400.), (2, 400.)] {
            let (mut helper, mut road) = started("lamp", side);
            road.car.steering_torque = torque;
            for _ in 0..20 {
                assert_eq!(step(&mut helper, &road), State::Starting);
                assert!(!helper.lane_change_refused);
            }
            // With the lamp out no touch had ended it here.
            lamp(&mut road, 0);
            road.car.steering_pressed = true;
            for frame in 1..=10 {
                let state = step(&mut helper, &road);
                assert_eq!(state == State::Off, frame >= 6, "{frame}");
                assert_eq!(helper.lane_change_refused, frame == 6, "{frame}");
            }
        }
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
                for (late, both) in (0..=12).flat_map(|late| [(late, 0), (late, 3)]) {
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
                    // In the frame that ends the change nothing new begins.
                    let asks = detent.max(dark).max(1);
                    assert!(states[..asks].iter().all(|s| s.0 == State::Off), "{why}");
                    assert_eq!(states[asks], (State::PreLaneChange, other), "{why}");
                    assert_eq!(states[asks + 1], (State::Starting, other), "{why}");
                    assert_eq!(helper.desire, other + 2);
                }
            }
        }
    }

    /// The change is over on the screen, the model still follows it: for as long as
    /// that and before its line, the lever to the other side means it.
    #[test]
    fn the_lever_refuses_a_change_that_only_the_model_still_follows() {
        for (side, other) in [(1, 2), (2, 1)] {
            for (pressed, wait, crossed, sprung, refuses) in [
                (other, 0, false, false, true),
                (side, 0, false, false, false),
                (other, 100, false, false, false),
                (other, 0, true, false, false),
                (other, 0, false, true, false),
            ] {
                let (mut helper, mut road) = started("kick", side);
                if sprung {
                    press(&mut road, side, 2);
                    step(&mut helper, &road);
                    press(&mut road, 0, 0);
                }
                road.lateral_active = false;
                assert_eq!(step(&mut helper, &road), State::Off);
                road.lateral_active = true;
                lamp(&mut road, 0);
                for _ in 0..wait {
                    step(&mut helper, &road);
                }
                if crossed {
                    let line = usize::from(side);
                    for y in [0.4, 3.] {
                        road.model.lane_lines[line][0] =
                            road.model.lane_lines[line][0].signum() * y;
                        step(&mut helper, &road);
                    }
                }
                press(&mut road, pressed, 1);
                lamp(&mut road, pressed);
                step(&mut helper, &road);
                let why = format!("{side} {pressed} {wait} {crossed} {sprung}");
                assert_eq!(helper.lane_change_refused, refuses, "{why}");
                press(&mut road, 0, 0);
                step(&mut helper, &road);
                step(&mut helper, &road);
                let asked = (helper.lane_change_state != State::Off)
                    .then_some(helper.lane_change_direction);
                assert_eq!(asked, (!refuses && !sprung).then_some(pressed), "{why}");
            }
        }
    }

    /// Given up by the lever or CANCEL, the lamp of that side is still on when the lever
    /// moves to the other one: it does not ask for the old side again.
    #[test]
    fn the_lamp_of_a_change_given_up_does_not_bring_it_back() {
        for car in ["lamp", "kick", "stalk"] {
            for (side, other) in [(1, 2), (2, 1)] {
                for (cancel, lever) in [(false, 1), (false, 2), (true, 1), (true, 2)] {
                    let (mut helper, mut road) = started(car, side);
                    if cancel {
                        road.lateral_active = false;
                        step(&mut helper, &road);
                        road.lateral_active = true;
                        (road.car.left_blindspot, road.car.right_blindspot) = (true, true);
                        lamp(&mut road, 0);
                        // The model has forgotten the first one.
                        for _ in 0..120 {
                            step(&mut helper, &road);
                        }
                        press(&mut road, side, 1);
                        lamp(&mut road, side);
                        step(&mut helper, &road);
                        press(&mut road, 0, 0);
                        assert_eq!(step(&mut helper, &road), State::PreLaneChange);
                        road.car.cancel_button_count += 1;
                    } else {
                        press(&mut road, other, 1);
                    }
                    assert_eq!(step(&mut helper, &road), State::Off);
                    press(&mut road, 0, 0);
                    step(&mut helper, &road);
                    press(&mut road, other, lever);
                    for _ in 0..8 {
                        step(&mut helper, &road);
                        assert_ne!(helper.lane_change_direction, side, "{car} {cancel} {lever}");
                    }
                    lamp(&mut road, other);
                    for _ in 0..3 {
                        step(&mut helper, &road);
                    }
                    assert_eq!(
                        helper.lane_change_direction, other,
                        "{car} {cancel} {lever}"
                    );
                }
            }
        }
    }

    /// Kick off: once a lamp of our own is gone, no memory of it eats the lever.
    #[test]
    fn a_lamp_of_our_own_leaves_nothing_against_the_lever_with_the_kick_off() {
        let (mut helper, mut road) = started("stalk", 1);
        lamp(&mut road, 0);
        road.lateral_active = false;
        step(&mut helper, &road);
        road.lateral_active = true;
        helper.boundary_indicator.own(road.indicator.now, 1);
        lamp(&mut road, 1);
        step(&mut helper, &road);
        lamp(&mut road, 0);
        helper.boundary_indicator.blocked = 0;
        for _ in 0..120 {
            step(&mut helper, &road);
        }
        press(&mut road, 2, 1);
        lamp(&mut road, 2);
        for _ in 0..3 {
            step(&mut helper, &road);
        }
        assert_eq!(helper.lane_change_direction, 2);
    }

    /// A turn to the left is announced for the end of the block. The lever that gives the
    /// change to the left up, its lamp `late` or not, does not let that turn in.
    #[test]
    fn the_lever_that_ends_a_change_does_not_begin_the_turn_announced_to_that_side() {
        for (side, other) in [(1, 2), (2, 1)] {
            for late in [0, 1, 4] {
                let (mut helper, mut road) = started("kick", side);
                road.car.v_ego = 10.5;
                road.model.road_edges = [vec![-9.; 33], vec![9.; 33]];
                road.navigation.x_dist_to_turn = 15.;
                let name = if side == 1 { "turn left" } else { "turn right" };
                road.navigation.atc_type = name.into();
                assert_eq!(step(&mut helper, &road), State::Starting);
                assert_eq!(step(&mut helper, &road), State::Starting);
                press(&mut road, other, 1);
                for frame in 0..60 {
                    if frame == 3 {
                        press(&mut road, 0, 0);
                    }
                    if frame == late {
                        (road.car.left_blinker, road.car.right_blinker) = (true, true);
                    }
                    if frame == 12 {
                        lamp(&mut road, other);
                    }
                    assert_eq!(step(&mut helper, &road), State::Off);
                    assert_eq!(helper.desire, 0, "{side} {late} {frame}");
                }
            }
        }
    }

    /// The lever latched to the left turns the car there. Let go, it springs to the right,
    /// or it is pressed there: the turn ends, nothing is left for the model to forget and
    /// only the press asks for the lane on the right.
    #[test]
    fn the_lever_to_the_right_during_a_left_turn_ends_the_turn() {
        for sprung in [true, false] {
            let (mut helper, mut road) = kick_road();
            let config = || Config {
                latched_turn: 50. / 3.6,
                lever_turn_intent: true,
                ..Config::default()
            };
            helper.config = config();
            road.car.v_ego = 40. / 3.6;
            let run = |helper: &mut DesireHelper, road: &Input| {
                helper.update(road, config, |_| None).expect("valid model")
            };
            press(&mut road, 1, 2);
            lamp(&mut road, 1);
            for _ in 0..3 {
                run(&mut helper, &road);
            }
            assert!(helper.desire != 1);
            helper.turn_intent = Some((1, road.indicator.now));
            helper.rule_turn = true;
            for _ in 0..20 {
                assert_eq!(run(&mut helper, &road), 1);
                assert!(!helper.lane_change_refused);
            }
            press(&mut road, 0, 0);
            for _ in 0..if sprung { 2 } else { 12 } {
                assert_ne!(run(&mut helper, &road), 1);
            }
            // The lamp of the turn goes out before the other one is on alone.
            press(&mut road, 2, 1);
            lamp(&mut road, 2);
            let mut asked = 0;
            for frame in 0..40 {
                if frame == 3 {
                    press(&mut road, 0, 0);
                }
                asked = asked.max(run(&mut helper, &road));
                assert_ne!(helper.desire, 1, "{sprung} {frame}");
            }
            assert_eq!(asked, if sprung { 0 } else { 4 });
        }
    }

    /// The hand and the lever refuse in one frame, or the lever just before the hand:
    /// told once, and nothing is asked for. After the hand has ended the change the lever
    /// asks for its side.
    #[test]
    fn the_hand_and_the_lever_refuse_a_change_once() {
        for (side, other) in [(1, 2), (2, 1)] {
            for (tap, asks) in [(4, false), (5, false), (6, true)] {
                let (mut helper, mut road) = started("kick", side);
                road.car.steering_pressed = true;
                road.car.steering_torque = if side == 1 { -400. } else { 400. };
                let mut told = 0;
                for frame in 0..40 {
                    if frame == tap {
                        press(&mut road, other, 1);
                        (road.car.left_blinker, road.car.right_blinker) = (true, true);
                    }
                    if frame == tap + 3 {
                        press(&mut road, 0, 0);
                        lamp(&mut road, other);
                    }
                    step(&mut helper, &road);
                    told += u8::from(helper.lane_change_refused);
                }
                assert_eq!(told, 1, "{side} {tap}");
                let state = if asks { State::Starting } else { State::Off };
                assert_eq!(helper.lane_change_state, state, "{side} {tap}");
                assert_eq!(helper.desire, if asks { other + 2 } else { 0 });
            }
        }
    }

    /// A push toward the lamp asks again after the hand has ended the change (R2), not
    /// after the lever or CANCEL has: only the lever brings that one back.
    #[test]
    fn no_push_brings_back_what_the_lever_or_cancel_gave_up() {
        for (by, comes) in [("hand", true), ("lever", false), ("cancel", false)] {
            let (mut helper, mut road) = started("kick", 1);
            let torque = |road: &mut Input, torque: f64| {
                road.car.steering_pressed = torque != 0.;
                road.car.steering_torque = torque;
            };
            match by {
                "hand" => torque(&mut road, -400.),
                "lever" => press(&mut road, 2, 1),
                // A change that waits: nothing else hears CANCEL.
                _ => {
                    road.lateral_active = false;
                    step(&mut helper, &road);
                    road.lateral_active = true;
                    road.car.left_blindspot = true;
                    press(&mut road, 1, 1);
                    assert_eq!(step(&mut helper, &road), State::PreLaneChange);
                    road.car.cancel_button_count += 1;
                }
            }
            for _ in 0..6 {
                step(&mut helper, &road);
            }
            assert_eq!(helper.lane_change_state, State::Off, "{by}");
            press(&mut road, 0, 0);
            road.car.left_blindspot = false;
            torque(&mut road, 400.);
            let started = (0..60).any(|_| step(&mut helper, &road) != State::Off);
            assert_eq!(started, comes, "{by}");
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
