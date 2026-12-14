//! Two one-touch lever presses on the same side close together ask for two
//! lane changes in a row. Port of joongyu01/carrot-wip-dev `desire_helper.py`
//! (`double_tap_side`, `queued_from_double`, `lane_change_double`; 3b1d59643).
use crate::{
    lever::LEVER_LATCHED,
    types::{State, DT},
};

/// Two presses this close together are a double. A slower second press stays
/// the "re-light this change's lamp" press (ignored before the crossing).
pub const DOUBLE_TAP_S: f64 = 0.3;
/// The lamp (and so the FSM) can trail the presses by a few frames; with no
/// lane change at all this long after them the double ends.
const NO_CHANGE_END_S: f64 = 1.0;

#[derive(Debug, Default)]
pub struct DoubleTap {
    /// A double press asked for a second lane change after this one.
    side: u8,
    /// The queued lane change came from a double press.
    queued: bool,
    last_side: u8,
    last_frame: u64,
}

impl DoubleTap {
    /// Before the FSM. `press`: the side of this frame's lever press (0 =
    /// none); `frame`: the helper's frame counter.
    pub fn press(&mut self, press: u8, lever: u8, frame: u64) {
        if press == 0 {
            return;
        }
        if press == self.last_side
            && lever != LEVER_LATCHED
            && self.since_press(frame) <= DOUBLE_TAP_S + 1e-6
        {
            self.side = press;
        }
        self.last_side = press;
        self.last_frame = frame;
    }

    /// After the FSM and the queue's own rules; `state` is this frame's,
    /// `previous` the one the frame began with. A double becomes the queued
    /// next change once this change is under way (queued before the start,
    /// the start itself would clear it); the queue then keeps the lamp lit
    /// and skips the torque check. Returns modelV2.meta.laneChangeDouble:
    /// from the double press until the second change starts.
    pub fn settle(
        &mut self,
        state: State,
        previous: State,
        blinker: u8,
        frame: u64,
        queued: &mut u8,
    ) -> bool {
        if self.side != 0 {
            let changing = matches!(state, State::Starting | State::Finishing);
            // The other side, or no lane change at all, ends it.
            if (state == State::Off && self.since_press(frame) > NO_CHANGE_END_S)
                || (blinker != 0 && blinker != self.side)
            {
                self.side = 0;
            } else if changing && previous != State::PreLaneChange {
                *queued = std::mem::take(&mut self.side);
                self.queued = true;
            }
        }
        self.queued &= *queued != 0;
        self.side != 0 || self.queued
    }

    fn since_press(&self, frame: u64) -> f64 {
        frame.wrapping_sub(self.last_frame) as f64 * DT
    }
}

/// joongyu01/carrot-wip-dev `test_desire_helper_stalk.py`: the double
/// one-touch tests of `TestDesireHelperStalkRequest`.
#[cfg(test)]
mod tests {
    use super::DoubleTap;
    use crate::{
        helper::DesireHelper,
        types::{Config, Input, State},
    };

    /// Three lanes at 90 km/h, the car in the middle one, the left lever.
    struct Drive {
        helper: DesireHelper,
        left_count: u8,
    }

    impl Drive {
        fn new() -> Self {
            let mut drive = Self {
                helper: DesireHelper::new(false, None),
                left_count: 0,
            };
            for _ in 0..20 {
                drive.update(false, false, 0, 0.5);
            }
            drive
        }

        fn update(&mut self, left_blinker: bool, press: bool, lever: u8, prob: f64) -> State {
            if press {
                self.left_count = self.left_count.wrapping_add(1);
            }
            let mut input = Input::default();
            let line = |y: f64| vec![y; 33];
            input.model.lane_lines = [line(-5.25), line(-1.75), line(1.75), line(5.25)];
            input.model.lane_line_probs = [0.9; 4];
            input.model.road_edges = [line(-8.75), line(8.75)];
            input.car.v_ego = 90.0 / 3.6;
            input.car.left_blinker = left_blinker;
            input.car.blinker_lever = lever;
            input.car.stalk_counts = [self.left_count, 0];
            input.lane_change_prob = prob;
            self.helper
                .update(&input, Config::default, |_| None)
                .expect("valid model");
            self.helper.lane_change_state
        }

        /// The lamp stays on, no press.
        fn lamp(&mut self) -> State {
            self.update(true, false, 0, 0.5)
        }

        /// Two presses `gap` frames apart; the first one starts a lane change.
        fn double_tap(&mut self, gap: usize, lever: u8) {
            assert_eq!(self.update(true, true, 1, 0.5), State::PreLaneChange);
            for _ in 1..gap {
                self.lamp();
            }
            self.update(true, true, lever, 0.5);
            for _ in 0..5 {
                self.lamp();
            }
        }

        /// Starting -> Finishing -> its end: the model says the change is done.
        fn finish(&mut self) -> State {
            for _ in 0..12 {
                if self.update(true, false, 0, 0.0) == State::Finishing {
                    break;
                }
            }
            assert_eq!(self.helper.lane_change_state, State::Finishing);
            while self.helper.lane_change_state == State::Finishing {
                self.update(true, false, 0, 0.0);
            }
            self.helper.lane_change_state
        }
    }

    #[test]
    fn a_double_one_touch_asks_for_two_lane_changes() {
        let mut drive = Drive::new();
        drive.double_tap(4, 1); // 0.2 s
        let helper = &drive.helper;
        // the queued second change keeps the lamp lit
        assert_eq!(helper.blinker_hold_direction, 1);
        assert!(helper.lane_change_double, "cluster: analyzing driving lane");
        assert_eq!(drive.finish(), State::PreLaneChange);
        assert!(!drive.helper.next_lane_change, "no torque for the second");
        assert_eq!(drive.lamp(), State::Starting);
        // the message ends when the second change starts
        assert!(!drive.helper.lane_change_double);
    }

    #[test]
    fn a_slow_second_press_before_the_crossing_is_not_a_double() {
        let mut drive = Drive::new();
        drive.double_tap(12, 1); // 0.6 s
        assert_eq!(drive.helper.blinker_hold_direction, 0, "nothing queued");
        assert!(!drive.helper.lane_change_double);
        assert_eq!(drive.finish(), State::PreLaneChange);
        // one lane only: the next one needs torque
        assert!(drive.helper.next_lane_change);
    }

    #[test]
    fn a_double_press_with_a_latched_lever_is_not_a_double() {
        let mut drive = Drive::new();
        drive.double_tap(4, 2);
        assert_eq!(drive.helper.blinker_hold_direction, 0, "nothing queued");
        assert!(!drive.helper.lane_change_double);
    }

    fn double() -> DoubleTap {
        let mut tap = DoubleTap::default();
        tap.press(1, 1, 10);
        tap.press(1, 1, 14);
        tap
    }

    #[test]
    fn six_frames_apart_is_a_double_and_seven_is_not() {
        for (gap, expected) in [(6, true), (7, false)] {
            let mut tap = DoubleTap::default();
            tap.press(1, 1, 100);
            tap.press(1, 1, 100 + gap);
            let pre = State::PreLaneChange;
            assert_eq!(tap.settle(pre, pre, 1, 100 + gap, &mut 0), expected);
        }
        // the other side pressed right after is not a double
        let mut tap = DoubleTap::default();
        tap.press(1, 1, 10);
        tap.press(2, 1, 12);
        assert!(!tap.settle(State::PreLaneChange, State::Off, 2, 12, &mut 0));
    }

    #[test]
    fn a_double_is_queued_once_the_change_is_under_way() {
        let mut queued = 0;
        let mut tap = double();
        // still waiting to start (blocked): kept, nothing queued
        let pre = State::PreLaneChange;
        assert!(tap.settle(pre, pre, 1, 14, &mut queued));
        // the start frame clears the queue, so it is queued a frame later
        assert!(tap.settle(State::Starting, pre, 1, 15, &mut queued));
        assert_eq!(queued, 0);
        assert!(tap.settle(State::Starting, State::Starting, 1, 16, &mut queued));
        assert_eq!(queued, 1);
        // the queue's own rule empties it when the second change starts
        queued = 0;
        assert!(!tap.settle(State::Starting, pre, 1, 80, &mut queued));
    }

    #[test]
    fn the_other_side_or_no_lane_change_ends_a_double() {
        let mut tap = double();
        assert!(!tap.settle(State::PreLaneChange, State::Off, 2, 15, &mut 0));
        // the lamp can trail the presses: kept for 1 s with no change at all
        let mut tap = double();
        assert!(tap.settle(State::Off, State::Off, 0, 34, &mut 0));
        assert!(!tap.settle(State::Off, State::Off, 0, 35, &mut 0));
    }
}
