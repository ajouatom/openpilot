//! The chance that the car turns left within the next 60 m, for a left lever
//! that is latched. Learned from what the driver of this car did in 100 h
//! (2026-08 to 12, CD210): every moment at 3 to 55 km/h, as if the lever were
//! latched there, so that going straight on and changing lanes count as much
//! as turning; pulling away straight on and bends to the left count four and
//! six times more. How, and the check that this file gives the same numbers:
//! 06_dev/fp_first_20261225/turns, `final2.py` and `parity2.py`.
mod weights;

use super::{at, first_y, GAP_S};
use crate::Error;
use openpilot_cereal::log_capnp::model_data_v2;
use openpilot_desire::turn_intent::median;
use std::collections::VecDeque;

/// Model frames in a median, 0.3 s.
const MEDIAN: usize = 7;
const PAST_S: f64 = 2.;
/// Farther from the last stop all distances are alike.
const STOP_MAX_M: f64 = 200.;
/// In place of the distance when no car is ahead.
const NO_LEAD_M: f64 = 80.;

/// What counts by its median, metres and degrees left positive: the model's
/// expected left turn 4, 6 and 8 s ahead and left lane change 2 s ahead, its
/// left turn now, room left of the left line and right of the right one, its
/// heading 5.6 s ahead, the probabilities of the far left and the right line,
/// the spread of the left line and the distance to it, how far the left road
/// edge moves away over 72 m, and how far the car gets in 3.9 s.
pub(super) const VALUES: usize = 14;
const NEAR: usize = 11;
const OUTER: usize = 8;

pub(super) fn values(data: model_data_v2::Reader<'_>) -> Result<[f64; VALUES], Error> {
    let (lines, edges) = (data.get_lane_lines()?, data.get_road_edges()?);
    let (probs, stds) = (data.get_lane_line_probs()?, data.get_lane_line_stds()?);
    let (meta, position) = (data.get_meta()?, data.get_position()?);
    let ahead = meta.get_desire_prediction()?;
    let edge = edges
        .try_get(0)
        .ok_or(Error::Contract("left road edge"))?
        .get_y()?;
    let [left, right] = [1, 2].map(|i| first_y(lines.try_get(i)));
    Ok([
        at(ahead, 9),
        at(ahead, 17),
        at(ahead, 25),
        at(ahead, 3),
        at(meta.get_desire_state()?, 1),
        left - at(edge, 0),
        first_y(edges.try_get(1)) - right,
        -at(data.get_orientation()?.get_z()?, 24).to_degrees(),
        at(probs, 0),
        at(probs, 2),
        at(stds, 1),
        -left,
        at(edge, 4) - at(edge, 20),
        at(position.get_x()?, 20),
    ])
}

struct Past {
    t: f64,
    speed: f64,
    near: f64,
    outer: f64,
}

pub(super) struct Score {
    /// This frame and up to six before it, since the last model gap.
    recent: VecDeque<[f64; VALUES]>,
    past: VecDeque<Past>,
    since_stop: f64,
    last: Option<f64>,
}

impl Default for Score {
    fn default() -> Self {
        Self {
            recent: VecDeque::new(),
            past: VecDeque::new(),
            since_stop: STOP_MAX_M,
            last: None,
        }
    }
}

impl Score {
    /// Steps a frame of another model, whose outputs the weights do not know: only the way
    /// from the last stop goes on.
    pub fn skip(&mut self, now: f64, v_ego: f64) {
        self.drive(now, v_ego);
        self.forget();
    }

    fn forget(&mut self) {
        self.recent.clear();
        self.past.clear();
    }

    fn drive(&mut self, now: f64, v_ego: f64) {
        let dt = self.last.replace(now).map_or(0., |last| now - last);
        if dt > GAP_S {
            self.forget();
        } else if v_ego.is_finite() {
            self.since_stop = (self.since_stop + v_ego * dt).min(STOP_MAX_M);
        }
        if 3.6 * v_ego < 1. {
            self.since_stop = 0.;
        }
    }

    /// Steps one published model frame, with or without a lever. `line` is
    /// carState.leftLaneLine; `lead_m` is infinite without a car ahead. NaN
    /// when anything is missing.
    pub fn update(
        &mut self,
        now: f64,
        v_ego: f64,
        line: i16,
        lead_m: f64,
        values: [f64; VALUES],
    ) -> f64 {
        let speed = 3.6 * v_ego;
        self.drive(now, v_ego);
        self.recent.push_back(values);
        if self.recent.len() > MEDIAN {
            self.recent.pop_front();
        }
        let value: [f64; VALUES] =
            std::array::from_fn(|i| median(self.recent.iter().map(|values| values[i])));
        let [turn_4s, turn_6s, turn_8s, change_2s, turning, room, room_right, heading, _, right, spread, _, edge_far, reach] =
            value;
        self.past.push_back(Past {
            t: now,
            speed,
            near: value[NEAR],
            outer: value[OUTER],
        });
        while self.past.get(1).is_some_and(|p| p.t <= now - PAST_S) {
            self.past.pop_front();
        }
        // The newest frame this old, else the oldest.
        let ago = |seconds: f64| {
            let mut frames = self.past.iter();
            frames
                .rfind(|p| p.t <= now - seconds)
                .unwrap_or(&self.past[0])
        };
        let x = [
            turn_6s,
            room,
            heading,
            change_2s,
            room_right,
            turn_8s,
            ago(1.).outer,
            speed - ago(1.).speed,
            turn_4s,
            if lead_m == f64::INFINITY {
                NO_LEAD_M
            } else {
                lead_m
            },
            self.since_stop,
            value[NEAR] - ago(2.).near,
            spread,
            f64::from(u8::from(matches!(line, 10..=19 | 30..=39))),
            turning,
            edge_far,
            right,
            reach,
        ]
        .map(|x| f64::from(x as f32));
        if x.iter().all(|x| x.is_finite()) {
            weights::TURN.score(&x).unwrap_or(f64::NAN)
        } else {
            f64::NAN
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 20 Hz on a straight road: dashes in sight, no lane on the left.
    fn road(turn: f64) -> [f64; VALUES] {
        [
            turn, turn, turn, 0., 0., 1.2, 4.5, 0., 0.02, 0.98, 0.1, 1.7, 0., 60.,
        ]
    }

    fn run(score: &mut Score, frames: usize, from: f64, turn: f64) -> f64 {
        (0..frames).fold(f64::NAN, |_, i| {
            score.update(from + i as f64 * 0.05, 8., 10, f64::INFINITY, road(turn))
        })
    }

    #[test]
    fn a_likely_turn_scores_higher_and_a_missing_input_nothing() {
        let straight = run(&mut Score::default(), 60, 0., 0.);
        let turn = run(&mut Score::default(), 60, 0., 0.9);
        assert!(straight < 0.1 && turn > straight + 0.2, "{straight} {turn}");
        // The far left line's probability counts a second later.
        for missing in (0..VALUES + 2).filter(|&i| i != OUTER) {
            let mut score = Score::default();
            run(&mut score, 60, 0., 0.9);
            let mut values = road(0.9);
            if missing < VALUES {
                values[missing] = f64::NAN;
            }
            let v_ego = if missing == VALUES { f64::NAN } else { 8. };
            let lead = if missing > VALUES { f64::NAN } else { 30. };
            assert!(
                score.update(3., v_ego, 10, lead, values).is_nan(),
                "{missing}"
            );
        }
    }

    #[test]
    fn what_another_model_saw_is_no_part_of_the_score() {
        let stop = |score: &mut Score| score.update(0., 0., 10, f64::INFINITY, road(0.));
        let (mut one, mut two) = (Score::default(), Score::default());
        stop(&mut one);
        stop(&mut two);
        run(&mut one, 40, 0.05, 0.);
        run(&mut two, 40, 0.05, 0.9);
        for i in 41..50 {
            one.skip(i as f64 * 0.05, 8.);
            two.skip(i as f64 * 0.05, 8.);
        }
        assert!((one.since_stop - 8. * 49. * 0.05).abs() < 1e-6);
        let [one, two] = [one, two].map(|mut score| run(&mut score, 1, 2.5, 0.));
        assert!(one.is_finite() && one.to_bits() == two.to_bits());
    }

    #[test]
    fn a_model_gap_forgets_the_past_but_not_the_last_stop() {
        let mut score = Score::default();
        for i in 0..100 {
            score.update(i as f64 * 0.05, 0., 10, f64::INFINITY, road(0.));
        }
        run(&mut score, 21, 5., 0.);
        assert!((score.since_stop - 8. * 21. * 0.05).abs() < 1e-6);
        assert_eq!((score.recent.len(), score.past.len()), (MEDIAN, 41));
        run(&mut score, 1, 6.2, 0.);
        assert_eq!((score.recent.len(), score.past.len()), (1, 1));
        assert!((score.since_stop - 8. * 21. * 0.05).abs() < 1e-6);
    }
}
