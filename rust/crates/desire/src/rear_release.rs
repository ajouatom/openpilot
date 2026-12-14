//! The blind-spot hold lets go of a car that is falling back behind us.
//! Port of joongyu01/carrot-wip-dev `desire_lib/side_state.py`
//! (`_bsd_rear_receding`, `rear_release_distance`; 91efe82f8, 85d90c21a).
//!
//! The OEM indicator stays on until the car we just passed is about 17 m
//! behind. The rear-corner distance (carState.left/rightRearLongDist, one
//! object at a time) shows it falling back.
use crate::types::DT;
use std::collections::VecDeque;

const MIN_DIST: f64 = 8.0;
/// The display saturates at about 24.8-25.5 m: an approaching car beyond it
/// is unseen.
const MAX_DIST: f64 = 24.8;
const WINDOW_SEC: f64 = 0.5;
/// m/s; a growing distance is a receding car.
const MIN_RATE: f64 = 1.0;
/// Metres per frame; a larger jump is a different object.
const MAX_STEP: f64 = 2.0;
/// After a jump up from a near object (under `MIN_DIST`) that object may
/// still be beside us.
const JUMP_HOLD_SEC: f64 = 2.0;

/// The rear distance the release may use. carState.*Blindspot also carries
/// the front-corner block (0..7 m, a car beside us) and the vision BSD; the
/// release only answers for a car behind, so it stays off (0) while either of
/// those is set.
pub fn rear_release_distance(front_dist: f64, rear_dist: f64, vision_blindspot: bool) -> f64 {
    if (0.0 < front_dist && front_dist < 7.0) || vision_blindspot {
        0.0
    } else {
        rear_dist
    }
}

/// carrot `SideState.bsd_rear_dist_history`, `bsd_rear_jump_frames` and
/// `bsd_rear_last_valid`.
#[derive(Debug, Default)]
pub struct RearRelease {
    history: VecDeque<f64>,
    jump_frames: u32,
    last_valid: f64,
}

impl RearRelease {
    /// `rear_dist`: 0 = nothing reported. True while the reported car keeps
    /// falling back.
    pub fn update(&mut self, rear_dist: f64) -> bool {
        let frames = 1 + (WINDOW_SEC / DT).round() as usize;
        if self.history.len() == frames {
            self.history.pop_front();
        }
        self.history.push_back(rear_dist);
        // 1109 seg100 (11-12 replay): 3.8 m -> 18.8 m in one frame, then 0.5 s
        // continuous: released while the near car (now hidden behind the
        // farther one on the single-object display) may still be there.
        // Compared with the last reported distance, so a 0 frame between the
        // near and the far object does not hide the jump.
        let last = self.last_valid;
        if rear_dist > 0.0 {
            self.last_valid = rear_dist;
        }
        if 0.0 < last && last < MIN_DIST && rear_dist - last >= MAX_STEP {
            self.jump_frames = (JUMP_HOLD_SEC / DT).round() as u32;
        } else {
            self.jump_frames = self.jump_frames.saturating_sub(1);
        }
        let h = &self.history;
        self.jump_frames == 0
            && h.len() == frames
            && rear_dist >= MIN_DIST
            && h.iter().all(|d| 0.0 < *d && *d < MAX_DIST)
            && h.iter()
                .zip(h.iter().skip(1))
                .all(|(a, b)| (b - a).abs() < MAX_STEP)
            && (rear_dist - h[0]) / ((frames - 1) as f64 * DT) > MIN_RATE
    }
}

/// joongyu01/carrot-wip-dev `test_lane_change_side_obstacles.py`
/// (`TestBsdRearDistanceRelease` and the two tests after it).
#[cfg(test)]
mod tests {
    use super::rear_release_distance;
    use crate::{
        helper::DesireHelper,
        side::SideState,
        types::{Config, Input, Lead, State},
    };

    /// One model frame (20 Hz) with the BSD indicator lit; returns the hold.
    fn rear_step(side: &mut SideState, rear_dist: f64) -> u32 {
        side.update_obstacles(25.0, &Lead::default(), true, false, &[], rear_dist);
        side.compute_available(true, false);
        side.bsd_hold_counter
    }

    fn rear_side() -> SideState {
        let mut side = SideState::new("left");
        side.lane_available = true;
        side
    }

    /// The hold after each of `frames` frames at `start + step * i` metres
    /// (0.08 m a frame = 1.6 m/s).
    fn run(side: &mut SideState, start: f64, step: f64, frames: u32) -> Vec<u32> {
        (0..frames)
            .map(|i| rear_step(side, start + step * f64::from(i)))
            .collect()
    }

    #[test]
    fn a_receding_passed_car_releases_the_hold() {
        let mut side = rear_side();
        let holds = run(&mut side, 8.0, 0.08, 50);
        assert!(holds[..10].iter().all(|h| *h > 0), "0.5 s of history first");
        assert_eq!(holds[10], 0);
        assert!(side.lane_change_available);
    }

    #[test]
    fn an_approaching_car_keeps_blocking() {
        let mut side = rear_side();
        assert!(run(&mut side, 12.0, -0.08, 50).iter().all(|h| *h > 0));
        assert!(!side.lane_change_available);
    }

    #[test]
    fn a_saturated_or_missing_distance_keeps_blocking() {
        for rear_dist in [25.0, 0.0] {
            let mut side = rear_side();
            assert!(run(&mut side, rear_dist, 0.0, 50).iter().all(|h| *h > 0));
            assert!(!side.lane_change_available);
        }
    }

    #[test]
    fn a_jump_up_from_a_near_car_waits_two_seconds() {
        let mut side = rear_side();
        run(&mut side, 2.0, 0.0, 20);
        // the near car may now be hidden behind the farther one on the
        // single-object display (1109 seg100, 11-12)
        let holds = run(&mut side, 16.0, 0.08, 50);
        assert!(holds[..40].iter().all(|h| *h > 0));
        assert_eq!(holds[40], 0);
    }

    #[test]
    fn a_jump_through_a_missing_frame_still_waits_two_seconds() {
        let mut side = rear_side();
        run(&mut side, 2.0, 0.0, 20);
        rear_step(&mut side, 0.0); // e.g. masked for one frame by the front-corner guard
        let holds = run(&mut side, 16.0, 0.08, 50);
        assert!(holds[..39].iter().all(|h| *h > 0));
    }

    #[test]
    fn a_jump_between_far_objects_waits_for_a_continuous_window() {
        let mut side = rear_side();
        run(&mut side, 9.0, 0.0, 20);
        let holds = run(&mut side, 16.0, 0.08, 30);
        assert!(holds[..10].iter().all(|h| *h > 0));
        assert_eq!(holds[10], 0);
    }

    #[test]
    fn the_hold_rearms_when_the_car_closes_again() {
        let mut side = rear_side();
        let mut d = 8.0;
        for _ in 0..20 {
            d += 0.08;
            rear_step(&mut side, d);
        }
        assert_eq!(side.bsd_hold_counter, 0);
        let released: Vec<bool> = (0..10)
            .map(|_| {
                d -= 0.08;
                rear_step(&mut side, d) == 0
            })
            .collect();
        // the window rate drops under 1 m/s on the 2nd closing frame
        assert_eq!(released.iter().position(|r| !r), Some(1));
        assert_eq!(side.bsd_hold_counter, 40);
        assert!(!side.lane_change_available);
    }

    #[test]
    fn receding_under_the_minimum_distance_keeps_the_hold() {
        let mut side = rear_side();
        let holds = run(&mut side, 5.0, 0.08, 45);
        assert!(holds[37] > 0, "7.96 m");
        assert_eq!(holds[38], 0, "8.04 m");
    }

    #[test]
    fn no_rear_distance_keeps_the_old_hold() {
        let mut side = SideState::new("left");
        side.update_obstacles(25.0, &Lead::default(), true, false, &[], 0.0);
        for _ in 0..10 {
            side.update_obstacles(25.0, &Lead::default(), false, false, &[], 0.0);
        }
        assert_eq!(side.bsd_hold_counter, 30);
    }

    #[test]
    fn the_release_ignores_cars_beside() {
        for (front, vision, rear, expected) in [
            // only a car behind: the release may use it
            (0.0, false, 12.0, 12.0),
            // a car beside (front corner 0..7 m) also sets the blindspot
            (5.0, false, 12.0, 0.0),
            // a front object beyond 7 m does not set the blindspot
            (9.0, false, 12.0, 12.0),
            // the vision BSD also feeds the blindspot
            (0.0, true, 12.0, 0.0),
        ] {
            assert_eq!(rear_release_distance(front, rear, vision), expected);
        }
    }

    /// Three lanes, the car in the middle one.
    fn three_lanes() -> Input {
        let mut input = Input::default();
        let line = |y: f64| vec![y; 33];
        input.model.lane_lines = [line(-5.25), line(-1.75), line(1.75), line(5.25)];
        input.model.lane_line_probs = [0.9; 4];
        input.model.road_edges = [line(-8.75), line(8.75)];
        input
    }

    fn step(helper: &mut DesireHelper, input: &Input) -> State {
        helper
            .update(input, Config::default, |_| None)
            .expect("valid model");
        helper.lane_change_state
    }

    #[test]
    fn the_helper_gives_each_side_its_own_rear_distance() {
        let run = |front_right: f64, vision_right: bool| {
            let mut helper = DesireHelper::new(false, None);
            for i in 0..15 {
                let mut input = three_lanes();
                input.car.right_blindspot = true;
                input.car.rear_long_dist = [3.0, 12.0 + 0.08 * f64::from(i)];
                input.car.long_dist = [0.0, front_right];
                input.car.blindspot_vision = [false, vision_right];
                step(&mut helper, &input);
            }
            (
                helper.left.bsd_rear_receding,
                helper.right.bsd_rear_receding,
                helper.right.bsd_hold_counter,
            )
        };
        assert_eq!(run(0.0, false), (false, true, 0));
        // a car beside on the right, or the vision BSD: only the right side
        // loses the rear release
        assert_eq!(run(5.0, false), (false, false, 40));
        assert_eq!(run(0.0, true), (false, false, 40));
    }

    /// The driver's right blinker beside a car the BSD indicator still
    /// shows; `rear(i)` is that car's rear-corner distance on frame i.
    fn right_request(rear: impl Fn(u32) -> f64, frames: u32) -> Vec<State> {
        let mut helper = DesireHelper::new(false, None);
        for _ in 0..20 {
            step(&mut helper, &three_lanes());
        }
        (0..frames)
            .map(|i| {
                let mut input = three_lanes();
                input.car.right_blinker = true;
                input.car.right_blindspot = true;
                input.car.rear_long_dist = [0.0, rear(i)];
                step(&mut helper, &input)
            })
            .collect()
    }

    #[test]
    fn a_change_the_release_started_is_not_sent_back_by_the_lit_indicator() {
        // falling back 1.6 m/s from 9 m: 0.5 s of history, then it starts
        let states = right_request(|i| 9.0 + 0.08 * f64::from(i), 40);
        assert!(states[..10].iter().all(|s| *s == State::PreLaneChange));
        assert!(
            states[10..].iter().all(|s| *s == State::Starting),
            "{states:?}"
        );
        // the same car keeping its distance: the indicator blocks as before
        let states = right_request(|_| 9.0, 40);
        assert!(!states.contains(&State::Starting), "{states:?}");
    }

    #[test]
    fn a_car_closing_again_before_the_line_makes_the_change_wait_again() {
        // falls back until frame 12, then closes 1.6 m/s: the window rate
        // drops under 1 m/s on the 2nd closing frame
        let rear = |i: u32| 9.0 + 0.08 * f64::from(if i <= 12 { i } else { 24 - i });
        let states = right_request(rear, 20);
        assert_eq!(states[13], State::Starting, "{states:?}");
        assert!(
            states[14..].iter().all(|s| *s == State::PreLaneChange),
            "{states:?}"
        );
    }
}
