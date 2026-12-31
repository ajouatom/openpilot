//! Turn-signal lever rules for DesireHelper (Hyundai CAN-FD lever and stalk counters).
use crate::types::{Car, Model, State, DT};
use std::collections::VecDeque;

pub const LEVER_ONE_TOUCH: u8 = 1;
pub const LEVER_LATCHED: u8 = 2;
/// Model frames (0.5 s) in which a latched lever let go can spring over.
pub const LATCH_SPRING_FRAMES: u32 = 10;
const TURN_SIGNAL_FLASH_S: f64 = 0.8;
const LEVER_REQUEST_FLASHES: f64 = 5.0;
pub const LEVER_REQUEST_WAIT_S: f64 = LEVER_REQUEST_FLASHES * TURN_SIGNAL_FLASH_S;
const LAMP_DARK_RESET_S: f64 = 1.0;
/// Without a model-detected crossing, a press this early in Finishing is still the
/// driver re-lighting the lamp of the change that just crossed.
pub const STALK_QUEUE_GUARD_S: f64 = 0.3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LeverChoice {
    LaneChange,
    Turn,
}

/// (maneuver, undecided) chosen by the lever, or (None, false) when it does not decide.
/// `turn_speed_max` is in m/s, 0 = off. At or below it only the forced-turn gesture
/// is a turn; a lever still in the one-touch detent is undecided, because a latch
/// passes through it for ~0.1 s. Above it every lever input is a lane change.
pub fn lever_maneuver(
    lever: u8,
    v_ego: f64,
    turn_speed_max: f64,
    forced_turn: bool,
) -> (Option<LeverChoice>, bool) {
    if turn_speed_max <= 0. {
        (None, false)
    } else if v_ego > turn_speed_max {
        (Some(LeverChoice::LaneChange), false)
    } else if forced_turn {
        (Some(LeverChoice::Turn), false)
    } else {
        (Some(LeverChoice::LaneChange), lever == LEVER_ONE_TOUCH)
    }
}

/// One-touch lever, lamp lit -> dark -> lit, then latched: the turn gesture.
#[derive(Debug, Default)]
pub struct LeverForcedTurn {
    armed: bool,
    side: u8,
    lightings: u32,
    lit: bool,
    dark_s: f64,
    active: bool,
}

impl LeverForcedTurn {
    pub fn update(&mut self, lever: u8, lamp: u8) -> bool {
        if lever == LEVER_LATCHED {
            self.active = self.active || (self.armed && self.lightings >= 2);
            self.armed = false;
            return self.active;
        }
        self.active = false;
        if lever == LEVER_ONE_TOUCH && !self.armed {
            self.armed = true;
            self.side = lamp;
            self.lightings = u32::from(lamp != 0);
            self.lit = lamp != 0;
            self.dark_s = 0.;
            return false;
        }
        if !self.armed {
            return false;
        }
        if lamp != 0 {
            if lamp != self.side {
                self.side = lamp;
                self.lightings = 0;
            }
            if !self.lit {
                self.lightings += 1;
            }
            self.dark_s = 0.;
        } else {
            self.dark_s += DT;
            if self.dark_s > LAMP_DARK_RESET_S {
                self.armed = false;
            }
        }
        self.lit = lamp != 0;
        false
    }

    /// LeverTurnIntent: this latch counts as the gesture from now on and ends
    /// like it, when the lever leaves the latched detent.
    pub fn force(&mut self) {
        self.active = true;
    }
}

/// A one-touch press asks for one lane change for LEVER_REQUEST_FLASHES flashes.
#[derive(Debug, Default)]
pub struct LeverRequestWait {
    side: u8,
    timer: f64,
    gave_up: bool,
    /// The request ran out on this frame.
    pub ran_out: bool,
    pub hold_side: u8,
}

impl LeverRequestWait {
    /// Before the FSM (state is last frame's). True while the driver blinker must be ignored.
    pub fn update(
        &mut self,
        enabled: bool,
        stalk_press: u8,
        lever: u8,
        lamp_side: u8,
        state: State,
        start_delay: f64,
    ) -> bool {
        if !enabled {
            *self = Self::default();
            return false;
        }
        self.ran_out = false;
        if stalk_press != 0 {
            self.side = stalk_press;
            self.timer = 0.;
            self.gave_up = false;
        } else if self.side != 0 {
            self.timer += DT;
        }
        if lever == LEVER_LATCHED || state == State::Starting {
            self.side = 0;
        } else if self.side != 0 && self.timer >= LEVER_REQUEST_WAIT_S + start_delay {
            self.side = 0;
            self.gave_up = true;
            self.ran_out = true;
        }
        if self.gave_up && lamp_side == 0 {
            self.gave_up = false;
        }
        self.gave_up
    }

    /// After the FSM: the side whose lamp to hold (0 when not waiting for the requested change).
    pub fn update_hold(&mut self, state: State, blinker: u8) -> u8 {
        let waiting = state == State::PreLaneChange && blinker == self.side;
        self.hold_side = if waiting { self.side } else { 0 };
        self.hold_side
    }
}

/// Seconds since the car centre crossed the line toward the change side (-1 before).
#[derive(Debug)]
pub struct LaneCrossing {
    y: f64,
    y_min: Option<f64>,
    pub since: f64,
}

impl Default for LaneCrossing {
    fn default() -> Self {
        Self {
            y: 0.,
            y_min: None,
            since: -1.,
        }
    }
}

impl LaneCrossing {
    const NEAR_M: f64 = 1.0;
    const JUMP_M: f64 = 1.5;

    /// The car has come near the line: a wheel is on it.
    pub fn near(&self) -> bool {
        self.y_min.is_some_and(|y| y < Self::NEAR_M)
    }

    /// How far it has gone back from its nearest, m.
    pub fn back(&self) -> f64 {
        self.y_min.map_or(0., |y| self.y - y)
    }

    pub fn update(&mut self, lane_lines: &[Vec<f64>; 4], left: bool) -> f64 {
        if self.since >= 0. {
            self.since += DT;
            return self.since;
        }
        let Some(value) = lane_lines[if left { 1 } else { 2 }].first() else {
            return self.since;
        };
        let y = value.abs();
        let minimum = self.y_min.map_or(y, |previous| previous.min(y));
        (self.y, self.y_min) = (y, Some(minimum));
        if minimum < Self::NEAR_M && y - minimum > Self::JUMP_M {
            self.since = 0.;
        }
        self.since
    }
}

/// Has the car stopped on the line of its lane change? Between coloured guide lines, half a
/// lane beside the real ones, the model takes the line for the middle of a lane (83/60): the
/// lines it shows then say that the car keeps a lane, as they do after a crossing. Two things
/// tell the difference. In a crossing both lines beside the car change places within a second,
/// and the car has moved to the middle of the next lane, not to the line.
#[derive(Debug, Default)]
pub struct OnLine {
    /// The distance to the line when the change began.
    first: Option<f64>,
    /// Sideways way since then toward the line.
    moved: f64,
    /// Distances to the two lines beside the car, that of the change first.
    pair: VecDeque<[f64; 2]>,
    swap: f64,
    frames: u32,
    hand: bool,
}

impl OnLine {
    const WINDOW: usize = 20;
    /// 110 h of drives, hands off: the 784 changes that crossed moved the pair by 1.16 m or more
    /// on the drives this was chosen on, 0.95 on the others, and the crossings `LaneCrossing`
    /// missed by 0.89. At 83/60 it was 0.76.
    const SWAP_M: f64 = 0.9;
    /// Where the car is beside the line it is to cross: 0.6 m past it at 83/60, 1.0 or more
    /// after the crossings missed with the smallest swap, 0.75 or more short of it where the
    /// model kept its lane because a solid line or no lane was there.
    const SHORT_M: f64 = 0.3;
    const PAST_M: f64 = 0.9;
    /// Until the request leaves the model's memory (100 frames) the model decides.
    const REMEMBERED: u32 = 95;

    pub fn update(&mut self, model: &Model, car: &Car, left: bool) {
        let (near, far) = if left { (1, 2) } else { (2, 1) };
        let distance = |line: usize| model.lane_lines[line].first().map(|y| y.abs());
        let (Some(near), Some(far)) = (distance(near), distance(far)) else {
            return;
        };
        self.first.get_or_insert(near);
        self.frames += 1;
        self.hand |= car.steering_pressed;
        let slope = heading(model);
        self.moved += if left { slope } else { -slope } * car.v_ego * DT;
        self.pair.push_back([near, far]);
        for was in &self.pair {
            self.swap = self.swap.max((near - was[0] + was[1] - far) / 2.);
        }
        if self.pair.len() > Self::WINDOW {
            self.pair.pop_front();
        }
    }

    pub fn stuck(&self) -> bool {
        let past = self.first.map_or(f64::NAN, |first| self.moved - first);
        self.frames >= Self::REMEMBERED
            && !self.hand
            && self.swap < Self::SWAP_M
            && (-Self::SHORT_M..Self::PAST_M).contains(&past)
    }
}

/// How the lane lines run at the car, right positive: the slope at 0 of the parabola through
/// their points at 0, 3 and 12 m, weighted by what the model gives for each line.
fn heading(model: &Model) -> f64 {
    let (mut sum, mut weights) = (0., 1e-3);
    for ((y, x), p) in model
        .lane_lines
        .iter()
        .zip(&model.lane_line_x)
        .zip(model.lane_line_probs)
    {
        let (Some(y0), Some(y1), Some(y2)) = (y.first(), y.get(4), y.get(8)) else {
            continue;
        };
        let (Some(x0), Some(x1), Some(x2)) = (x.first(), x.get(4), x.get(8)) else {
            continue;
        };
        let (x1, x2) = (x1 - x0, x2 - x0);
        let slope = ((y1 - y0) / x1 * x2 - (y2 - y0) / x2 * x1) / (x2 - x1);
        if slope.is_finite() {
            sum += slope * p;
            weights += p;
        }
    }
    sum / weights
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plain_latch_is_a_lane_change_and_gesture_is_a_turn() {
        assert_eq!(lever_maneuver(1, 5., 0., false), (None, false));
        assert_eq!(
            lever_maneuver(1, 20., 10., false),
            (Some(LeverChoice::LaneChange), false)
        );
        assert_eq!(
            lever_maneuver(1, 5., 10., false),
            (Some(LeverChoice::LaneChange), true)
        );
        assert_eq!(
            lever_maneuver(2, 5., 10., true),
            (Some(LeverChoice::Turn), false)
        );
        let mut gesture = LeverForcedTurn::default();
        assert!(!gesture.update(LEVER_ONE_TOUCH, 1));
        assert!(!gesture.update(LEVER_ONE_TOUCH, 0));
        assert!(!gesture.update(LEVER_ONE_TOUCH, 1));
        assert!(gesture.update(LEVER_LATCHED, 1));
        let mut plain = LeverForcedTurn::default();
        assert!(!plain.update(LEVER_ONE_TOUCH, 1));
        assert!(!plain.update(LEVER_LATCHED, 1));
    }

    #[test]
    fn request_gives_up_after_five_flashes_until_the_lamp_goes_dark() {
        let mut wait = LeverRequestWait::default();
        assert!(!wait.update(true, 1, 1, 1, State::PreLaneChange, 0.));
        assert_eq!(wait.update_hold(State::PreLaneChange, 1), 1);
        let mut gave_up = false;
        for _ in 0..81 {
            gave_up = wait.update(true, 0, 0, 1, State::PreLaneChange, 0.);
        }
        assert!(gave_up);
        assert!(!wait.update(true, 0, 0, 0, State::Off, 0.));
    }

    /// 61 km/h, the car heading 0.7 m/s to the side for `seconds`, then straight for the rest
    /// of 5 s. The model shows the line no nearer than 0.7 m, and at 3 s the lines beside the
    /// car jump by `swap`.
    fn on_line(left: bool, seconds: f64, swap: f64, hand: bool) -> bool {
        let car = Car {
            v_ego: 17.,
            steering_pressed: hand,
            ..Car::default()
        };
        let mut model = Model {
            lane_line_probs: [0., 1., 1., 0.],
            ..Model::default()
        };
        let (side, mut near) = (if left { -1. } else { 1. }, 1.6);
        let mut line = OnLine::default();
        for frame in 0..100 {
            assert!(!line.stuck() || frame >= 95);
            let slope = if f64::from(frame) * DT < seconds {
                near = (near - 0.7 * DT).max(0.7);
                -side * 0.7 / car.v_ego
            } else {
                0.
            };
            if frame == 60 {
                near += swap;
            }
            let (to, from) = (side * near, side * (near - 3.4));
            let beside = if left { [to, from] } else { [from, to] };
            for (y, at) in model.lane_lines[1..3].iter_mut().zip(beside) {
                *y = (0..33).map(|i| at + slope * 3. * f64::from(i)).collect();
            }
            line.update(&model, &car, left);
        }
        line.stuck()
    }

    #[test]
    fn the_car_is_on_the_line_when_it_went_there_and_the_lines_did_not_swap() {
        for left in [true, false] {
            assert!(on_line(left, 3., 0.7, false), "83/60: 0.5 m past it");
            assert!(!on_line(left, 3., 0.7, true), "the driver steers");
            assert!(!on_line(left, 3., 1., false), "both lines moved over");
            assert!(!on_line(left, 1.5, 0.7, false), "0.5 m short of it");
            assert!(!on_line(left, 4., 0.7, false), "1.2 m past it");
        }
    }

    #[test]
    fn lines_that_drift_apart_over_seconds_have_not_swapped() {
        for (frames, swapped) in [(60, false), (15, true)] {
            let (mut line, mut model) = (OnLine::default(), Model::default());
            for frame in 0..=frames {
                let drift = 1.2 * f64::from(frame) / f64::from(frames);
                (model.lane_lines[1][0], model.lane_lines[2][0]) = (-0.7 - drift, 2.7 - drift);
                line.update(&model, &Car::default(), true);
            }
            assert_eq!(line.swap >= OnLine::SWAP_M, swapped, "{}", line.swap);
        }
    }

    #[test]
    fn crossing_fires_after_the_line_relabels_outward() {
        let mut lines: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.]);
        let mut crossing = LaneCrossing::default();
        lines[1][0] = -0.8;
        assert_eq!(crossing.update(&lines, true), -1.);
        lines[1][0] = -2.5;
        assert_eq!(crossing.update(&lines, true), 0.);
    }
}
