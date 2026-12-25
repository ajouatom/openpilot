//! Manual lane change without the blinker: the car starting to cross a lane
//! line, from modelV2 lane lines. Port of joongyu01/carrot-wip-dev
//! `opendbc/car/hyundai/lane_crossing.py`; the evidence for each threshold is
//! recorded there.

/// Near line this close to the car centre: the tyre is on it.
const NEAR_M: f64 = 0.8;
/// Below 30 km/h, junctions and alleys: closer, and both lines seen lately.
const SLOW_MPS: f64 = 30. / 3.6;
const SLOW_NEAR_M: f64 = 0.6;
/// Moving toward it, while the far line moves away at least as fast.
const RATE_MPS: f64 = 0.4;
/// Below `SLOW_MPS`. Line probabilities fall to ~0.01 while crossing, so both lines only have
/// to have been seen (> 0.5) this lately.
const SEEN_S: f64 = 3.0;
/// A bigger one-frame jump is the model relabelling lines, not motion.
const RELABEL_M: f64 = 0.4;
/// The relabelled line shows up close and "approaching" right after a crossing.
const RELABEL_HOLD_S: f64 = 2.0;
const COOLDOWN_S: f64 = 5.0;
/// The near line was this far within `FROM_S`: a real approach from inside
/// the lane, not a line that just stays close.
const FROM_M: f64 = 1.0;
const FROM_S: f64 = 2.0;
/// Road edge this close past the line: never a lane there...
const EDGE_ROOM_M: f64 = 2.0;
/// ...or this close while the line beyond was not seen (> 0.3) for
/// `OUTER_UNSEEN_S`.
const EDGE_ROOM_UNSEEN_M: f64 = 3.0;
const OUTER_UNSEEN_S: f64 = 5.0;
/// CAN-FD steeringPressed threshold.
pub const TORQUE_MIN: f64 = 250.;
/// The driver pushed toward the crossed line within this long.
const TORQUE_S: f64 = 1.0;
/// The driver leaves the path the model wants: 1.4 s ahead (`orientation.z`
/// at this index) it does not head this much toward the crossed line itself.
pub const PATH_INDEX: u32 = 12;
const PATH_TOWARD_RAD: f64 = 0.02;
/// Already across, whatever was missed before: the close line jumped a lane
/// away and the far one came close within `RENAMED_S`.
const RENAMED_S: f64 = 0.6;
const RENAMED_NEAR_M: f64 = 0.8;
const RENAMED_JUMP_M: f64 = 1.5;
/// Not twice for one line, but the next lane of the same move counts.
const RENAMED_GAP_S: f64 = 2.0;
const RENAMED_MIN_MPS: f64 = 8. / 3.6;
/// More wheel than this within the last second is a junction, where lines
/// jump too; below `SLOW_MPS` the second value.
const RENAMED_WHEEL_DEG: [f64; 2] = [45., 60.];

/// What this observer reads from one modelV2 frame: `y[0]` of every lane line
/// and road edge (`None`: the line has no points) and the lane-line
/// probabilities. `lines[1]` is the left line, `lines[2]` the right one.
pub struct Model<'a> {
    pub frame_id: u32,
    pub lines: &'a [Option<f64>],
    pub probs: &'a [f64],
    pub edges: &'a [Option<f64>],
    /// The path's heading 1.4 s ahead (`PATH_INDEX`), + = right.
    pub heading: Option<f64>,
}

/// The car's own motion next to the model frame.
#[derive(Clone, Copy)]
pub struct Motion {
    pub v_ego: f64,
    /// carState.steeringAngleDeg.
    pub angle: f64,
}

/// Index 0 is the left line, 1 the right line.
pub struct LaneCrossing {
    frame_id: Option<u32>,
    /// `(y, t)` of the previous model frame.
    prev: [Option<(f64, f64)>; 2],
    /// `(t, y)` over the last `FROM_S`.
    hist: [Vec<(f64, f64)>; 2],
    rate: [f64; 2],
    seen: [f64; 2],
    /// The line beyond the left line (`lines[0]`) and the right one (`lines[3]`).
    outer_seen: [f64; 2],
    hold: f64,
    last: f64,
    /// The last finished crossing, and the wheel last turned for a junction.
    renamed: f64,
    turned: f64,
    /// How close the last reported line had come, for the lamp's hold.
    pub nearest: f64,
    /// `(t, driver torque)`, + = left.
    torque: Vec<(f64, f64)>,
}

impl Default for LaneCrossing {
    fn default() -> Self {
        Self {
            frame_id: None,
            prev: [None; 2],
            hist: [Vec::new(), Vec::new()],
            rate: [0.; 2],
            seen: [-99.; 2],
            outer_seen: [-99.; 2],
            hold: -99.,
            last: -99.,
            renamed: -99.,
            turned: -99.,
            nearest: f64::INFINITY,
            torque: Vec::new(),
        }
    }
}

impl LaneCrossing {
    /// 3 (left) or 4 (right) on the model frame a crossing starts (or is seen
    /// done) while `allowed`, else 0. `torque` is carState.steeringTorque; given, a
    /// crossing also needs the driver pushing toward it.
    pub fn update(
        &mut self,
        model: Option<&Model<'_>>,
        t: f64,
        allowed: bool,
        torque: Option<f64>,
        torque_min: f64,
        motion: Motion,
    ) -> u8 {
        let slow = motion.v_ego < SLOW_MPS;
        let straight = motion.angle.abs() < RENAMED_WHEEL_DEG[usize::from(slow)];
        if !straight {
            self.turned = t;
        }
        if let Some(torque) = torque {
            self.torque.retain(|&(at, _)| t - at < TORQUE_S);
            self.torque.push((t, torque));
        }
        let Some(model) = model else {
            return 0;
        };
        if Some(model.frame_id) == self.frame_id {
            return 0;
        }
        let complete = model.lines.len() >= 3
            && model.probs.len() >= 3
            && (1..3)
                .all(|i| model.lines[i].is_some_and(f64::is_finite) && model.probs[i].is_finite());
        if !complete {
            self.hold = t;
            return 0;
        }
        self.frame_id = Some(model.frame_id);
        let y = [1, 2].map(|i| model.lines[i].unwrap_or(f64::NAN).abs());
        for side in 0..2 {
            if let Some((previous, at)) = self.prev[side] {
                if (previous - y[side]).abs() > RELABEL_M {
                    self.rate[side] = 0.;
                    self.hold = t;
                } else {
                    self.rate[side] =
                        0.5 * self.rate[side] + 0.5 * (previous - y[side]) / (t - at).max(1e-3);
                }
            }
            self.prev[side] = Some((y[side], t));
            self.hist[side].retain(|&(at, _)| t - at < FROM_S);
            self.hist[side].push((t, y[side]));
            if model.probs[side + 1] > 0.5 {
                self.seen[side] = t;
            }
            if model.probs.len() > 3 && model.probs[3 * side] > 0.3 {
                self.outer_seen[side] = t;
            }
        }
        if !allowed {
            return 0;
        }
        if motion.v_ego >= RENAMED_MIN_MPS
            && t - self.turned >= 1.
            && t - self.renamed >= RENAMED_GAP_S
        {
            if let Some(side) = (0..2).find(|&side| self.across(side, y, t)) {
                self.renamed = t;
                self.nearest = self.closest(side, t);
                return if side == 0 { 3 } else { 4 };
            }
        }
        if t - self.hold < RELABEL_HOLD_S || t - self.last < COOLDOWN_S {
            return 0;
        }
        if slow && t - self.seen[0].min(self.seen[1]) >= SEEN_S {
            return 0;
        }
        for side in 0..2 {
            let from = self.hist[side]
                .iter()
                .fold(f64::NEG_INFINITY, |far, &(_, y)| far.max(y));
            if y[side] < if slow { SLOW_NEAR_M } else { NEAR_M }
                && driver_leaves(model, side)
                && self.rate[side] > RATE_MPS
                && -self.rate[1 - side] > RATE_MPS
                && from >= FROM_M
                && !self.no_lane_beyond(model, side, y[side], t)
                && self.pushed(side, torque.is_some(), torque_min)
            {
                self.last = t;
                self.nearest = y[side];
                return if side == 0 { 3 } else { 4 };
            }
        }
        0
    }

    fn closest(&self, side: usize, t: f64) -> f64 {
        self.recent(side, t).fold(f64::INFINITY, f64::min)
    }

    fn recent(&self, side: usize, t: f64) -> impl Iterator<Item = f64> + '_ {
        let recent = self.hist[side].iter();
        recent
            .filter(move |&&(at, _)| t - at <= RENAMED_S)
            .map(|&(_, y)| y)
    }

    /// The model has given the crossed line its new name.
    fn across(&self, side: usize, y: [f64; 2], t: f64) -> bool {
        let near = self.closest(side, t);
        let far = self.recent(1 - side, t).fold(f64::NEG_INFINITY, f64::max);
        near < RENAMED_NEAR_M
            && y[side] - near > RENAMED_JUMP_M
            && far - y[1 - side] > RENAMED_JUMP_M
            && (2.3..4.8).contains(&(y[0] + y[1]))
    }

    fn pushed(&self, side: usize, gated: bool, torque_min: f64) -> bool {
        let sign = if side == 0 { 1. } else { -1. };
        !gated || self.torque.iter().any(|&(_, q)| sign * q >= torque_min)
    }

    /// The road edge is right behind the near line: no lane to change into.
    fn no_lane_beyond(&self, model: &Model<'_>, side: usize, y: f64, t: f64) -> bool {
        if model.edges.len() < 2 {
            return false;
        }
        let Some(edge) = model.edges[side] else {
            return false;
        };
        let room = edge.abs() - y;
        room < EDGE_ROOM_M
            || (room < EDGE_ROOM_UNSEEN_M && t - self.outer_seen[side] >= OUTER_UNSEEN_S)
    }
}

fn driver_leaves(model: &Model<'_>, side: usize) -> bool {
    let sign = if side == 0 { -1. } else { 1. };
    model
        .heading
        .filter(|heading| heading.is_finite())
        .is_none_or(|heading| sign * heading < PATH_TOWARD_RAD)
}

#[cfg(test)]
mod tests {
    //! The scenarios of `opendbc/car/hyundai/tests/test_lane_crossing.py`.
    use super::*;

    struct Frame {
        lines: Vec<Option<f64>>,
        probs: Vec<f64>,
        edges: Vec<Option<f64>>,
        heading: Option<f64>,
        motion: Motion,
    }

    #[derive(Clone, Copy, Default)]
    struct Extra {
        rprob: Option<f64>,
        /// Road edge this far past the left and the right line.
        edges: Option<(f64, f64)>,
        outer: f64,
        heading: Option<f64>,
        /// Default 20 m/s and a straight wheel.
        motion: Option<Motion>,
    }
    const CRUISE: Motion = Motion {
        v_ego: 20.,
        angle: 0.,
    };
    const ALLEY: Motion = Motion {
        v_ego: 5.,
        angle: 0.,
    };

    fn frame(left: f64, right: f64, prob: f64, extra: Extra) -> Frame {
        Frame {
            lines: vec![Some(-5.), Some(-left), Some(right), Some(5.)],
            probs: vec![extra.outer, prob, extra.rprob.unwrap_or(prob), extra.outer],
            edges: extra
                .edges
                .map_or(Vec::new(), |(l, r)| vec![Some(-left - l), Some(right + r)]),
            heading: extra.heading,
            motion: extra.motion.unwrap_or(CRUISE),
        }
    }

    fn step(
        observer: &mut LaneCrossing,
        id: u32,
        frame: &Frame,
        allowed: bool,
        torque: Option<f64>,
        torque_min: f64,
    ) -> u8 {
        let model = Model {
            frame_id: id,
            lines: &frame.lines,
            probs: &frame.probs,
            edges: &frame.edges,
            heading: frame.heading,
        };
        observer.update(
            Some(&model),
            f64::from(id) * 0.05,
            allowed,
            torque,
            torque_min,
            frame.motion,
        )
    }

    /// `track`: (left, right, prob) per 20 Hz model frame -> side per frame.
    fn run_with(
        track: &[(f64, f64, f64)],
        allowed: bool,
        extra: Extra,
        torque: Option<f64>,
        torque_min: f64,
    ) -> Vec<u8> {
        let mut observer = LaneCrossing::default();
        track
            .iter()
            .enumerate()
            .map(|(i, &(left, right, prob))| {
                step(
                    &mut observer,
                    i as u32,
                    &frame(left, right, prob, extra),
                    allowed,
                    torque,
                    torque_min,
                )
            })
            .collect()
    }

    fn run(track: &[(f64, f64, f64)]) -> Vec<u8> {
        run_with(track, true, Extra::default(), None, TORQUE_MIN)
    }

    fn count(out: &[u8], side: u8) -> usize {
        out.iter().filter(|&&v| v == side).count()
    }

    fn quiet(out: &[u8]) -> bool {
        out.iter().all(|&v| v == 0)
    }

    /// 1.6/1.8 m in lane, then 0.8 m/s to the left; probabilities collapse
    /// while crossing.
    fn lane_change_left() -> Vec<(f64, f64, f64)> {
        let mut track = vec![(1.6, 1.8, 1.0); 40];
        for k in 0..40 {
            let left = (1.6 - 0.04 * f64::from(k)).max(0.05);
            track.push((left, 3.4 - left, if left > 1.4 { 1.0 } else { 0.02 }));
        }
        track
    }

    #[test]
    fn an_incomplete_model_does_not_poison_later_observations() {
        for bad in [
            "left_empty",
            "right_empty",
            "short_probs",
            "nan_left",
            "nan_prob",
        ] {
            let mut observer = LaneCrossing::default();
            let mut first = frame(1.7, 1.7, 1.0, Extra::default());
            match bad {
                "left_empty" => first.lines[1] = None,
                "right_empty" => first.lines[2] = None,
                "short_probs" => first.probs = vec![1.],
                "nan_left" => first.lines[1] = Some(f64::NAN),
                _ => first.probs[2] = f64::NAN,
            }
            assert_eq!(
                step(&mut observer, 0, &first, true, Some(300.), TORQUE_MIN),
                0,
                "{bad}"
            );
            let out: Vec<u8> = lane_change_left()
                .iter()
                .enumerate()
                .map(|(i, &(left, right, prob))| {
                    step(
                        &mut observer,
                        i as u32 + 1,
                        &frame(left, right, prob, Extra::default()),
                        true,
                        Some(300.),
                        TORQUE_MIN,
                    )
                })
                .collect();
            assert_eq!(count(&out, 3), 1, "{bad}");
        }
    }

    #[test]
    fn a_left_crossing_is_reported_once_before_the_centre_crosses() {
        let out = run(&lane_change_left());
        assert_eq!((count(&out, 3), count(&out, 4)), (1, 0));
        let hit = out.iter().position(|&v| v == 3).unwrap() - 40;
        // tyre on the line, centre still in lane
        assert!(1.6 - 0.04 * (hit as f64) < 0.8);
    }

    #[test]
    fn a_right_crossing_is_reported() {
        let track: Vec<_> = lane_change_left()
            .into_iter()
            .map(|(left, right, prob)| (right, left, prob))
            .collect();
        assert_eq!(count(&run(&track), 4), 1);
    }

    #[test]
    fn lane_keeping_wobble_and_not_allowed_stay_quiet() {
        let wobble: Vec<_> = (0..200)
            .map(|i| {
                let d = 0.15 * f64::from((i / 10) % 2);
                (1.7 + d, 1.7 - d, 1.0)
            })
            .collect();
        assert!(quiet(&run(&wobble)));
        assert!(quiet(&run_with(
            &lane_change_left(),
            false,
            Extra::default(),
            None,
            TORQUE_MIN
        )));
    }

    #[test]
    fn a_relabel_after_a_crossing_is_not_a_new_crossing() {
        // right after a left crossing the crossed line becomes the right line
        // at 0.1 m and the new left line appears at 3.3 m
        let mut track = vec![(1.7, 1.7, 1.0); 40];
        track.push((3.3, 0.1, 0.02));
        track.extend((0..30).map(|k| {
            let d = 0.04 * f64::from(k);
            (3.3 - d, 0.1 + d, 0.02)
        }));
        assert!(quiet(&run(&track)));
    }

    #[test]
    fn a_road_narrowing_on_one_side_only_stays_quiet() {
        // the left line closes in but the right line does not move away
        let mut track = vec![(1.7, 1.7, 1.0); 40];
        track.extend((0..40).map(|k| (1.7 - 0.04 * f64::from(k), 1.7, 1.0)));
        assert!(quiet(&run(&track)));
    }

    #[test]
    fn a_line_that_just_stays_close_stays_quiet() {
        // Azera alley: left line wobbling 0.35-0.6 m, right line never seen
        let close: Vec<_> = (0..300)
            .map(|i| {
                let d = 0.25 * f64::from((i / 8) % 2);
                (0.35 + d, 2.2 - d)
            })
            .collect();
        let unseen: Vec<_> = close.iter().map(|&(l, r)| (l, r, 0.7)).collect();
        let extra = Extra {
            rprob: Some(0.1),
            ..Extra::default()
        };
        assert!(quiet(&run_with(&unseen, true, extra, None, TORQUE_MIN)));
        let extra = Extra {
            motion: Some(ALLEY),
            ..extra
        };
        assert!(quiet(&run_with(&unseen, true, extra, None, TORQUE_MIN)));
        // with a seen right line the near line still never came from inside
        // the lane (>= 1.0 m)
        let seen: Vec<_> = close.iter().map(|&(l, r)| (l, r, 0.9)).collect();
        assert!(quiet(&run(&seen)));
    }

    #[test]
    fn no_kick_toward_a_road_edge() {
        let edges = |past: f64, outer: f64| {
            run_with(
                &lane_change_left(),
                true,
                Extra {
                    edges: Some((past, 9.)),
                    outer,
                    ..Extra::default()
                },
                None,
                TORQUE_MIN,
            )
        };
        // the road edge 1.3 m past the line: no lane to change into
        assert!(quiet(&edges(1.3, 0.)));
        // 2.5 m past it: a lane only if the line beyond was seen lately
        assert!(quiet(&edges(2.5, 0.)));
        assert_eq!(count(&edges(2.5, 1.), 3), 1);
        // a normal lane beyond
        assert_eq!(count(&edges(3.5, 0.), 3), 1);
    }

    fn with(track: &[(f64, f64, f64)], heading: f64, motion: Motion) -> Vec<u8> {
        let extra = Extra {
            heading: Some(heading),
            motion: Some(motion),
            ..Extra::default()
        };
        run_with(track, true, extra, None, TORQUE_MIN)
    }

    fn mirror(track: &[(f64, f64, f64)]) -> Vec<(f64, f64, f64)> {
        track.iter().map(|&(l, r, p)| (r, l, p)).collect()
    }

    #[test]
    fn worn_lines_count_at_speed_but_not_in_an_alley() {
        let faint: Vec<_> = lane_change_left()
            .into_iter()
            .map(|(l, r, _)| (l, r, 0.1))
            .collect();
        assert_eq!(count(&with(&faint, 0., CRUISE), 3), 1);
        assert!(quiet(&with(&faint, 0., ALLEY)));
        // seen lines still count there, closer to the line
        let slow = with(&lane_change_left(), 0., ALLEY);
        let first = |out: &[u8]| out.iter().position(|&v| v == 3).unwrap();
        assert_eq!(count(&slow, 3), 1);
        assert!(first(&slow) > first(&run(&lane_change_left())));
    }

    #[test]
    fn no_kick_where_the_model_itself_is_heading() {
        // cutting a bend: the model's own path goes toward that line too
        let left = lane_change_left();
        assert!(quiet(&with(&left, -0.05, CRUISE)));
        assert_eq!(count(&with(&left, 0.05, CRUISE), 3), 1);
        assert!(quiet(&with(&mirror(&left), 0.05, CRUISE)));
        assert_eq!(count(&with(&mirror(&left), -0.05, CRUISE), 4), 1);
    }

    /// Over the line with nothing the early rule accepts (the model heads
    /// there too), then the lines get their new names over `steps` frames.
    fn across_left(steps: u32) -> Vec<(f64, f64, f64)> {
        let mut track = vec![(1.6, 1.8, 1.0); 40];
        track.extend((0..36).map(|k| {
            let d = 0.04 * f64::from(k);
            (1.6 - d, 1.8 + d, 0.02)
        }));
        track.extend((1..=steps).map(|k| {
            let d = 2.8 * f64::from(k) / f64::from(steps);
            (0.2 + d, 3.2 - d, 0.02)
        }));
        track.extend((0..30).map(|k| {
            let d = 0.04 * f64::from(k);
            (3.0 - d, 0.4 + d, 0.02)
        }));
        track
    }

    #[test]
    fn a_finished_crossing_is_reported_once_whatever_was_missed() {
        for steps in [1, 3, 6] {
            let track = across_left(steps);
            let out = with(&track, -0.05, CRUISE);
            assert_eq!((count(&out, 3), count(&out, 4)), (1, 0), "{steps}");
            let at = out.iter().position(|&v| v == 3).unwrap();
            assert!((76..=76 + steps as usize).contains(&at), "{steps}: {at}");
            let out = with(&mirror(&track), 0.05, CRUISE);
            assert_eq!((count(&out, 3), count(&out, 4)), (0, 1), "{steps}");
        }
        let track = across_left(6);
        // not at a junction (wheel turned), nor crawling, nor with a lamp on
        let turned = Motion {
            angle: 90.,
            ..CRUISE
        };
        let crawling = Motion {
            v_ego: 1.,
            ..CRUISE
        };
        assert!(quiet(&with(&track, -0.05, turned)));
        assert!(quiet(&with(&track, -0.05, crawling)));
        let extra = Extra {
            heading: Some(-0.05),
            ..Extra::default()
        };
        assert!(quiet(&run_with(&track, false, extra, None, TORQUE_MIN)));
        // only the near line jumped: a fork or a widening lane
        let mut fork = vec![(1.0, 1.8, 1.); 40];
        fork.extend([(0.7, 1.8, 1.); 20]);
        fork.extend([(3.0, 1.8, 1.); 40]);
        assert!(quiet(&run(&fork)));
    }

    #[test]
    fn a_kick_needs_driver_torque_toward_the_line() {
        let torque = |q: f64, minimum: f64| {
            run_with(
                &lane_change_left(),
                true,
                Extra::default(),
                Some(q),
                minimum,
            )
        };
        assert_eq!(count(&torque(300., TORQUE_MIN), 3), 1); // pushing left
        assert!(quiet(&torque(100., TORQUE_MIN))); // below the threshold
        assert!(quiet(&torque(-300., TORQUE_MIN))); // pushing the other way
                                                    // classic CAN steeringPressed is 150: the kick takes the car's threshold
        assert_eq!(count(&torque(160., 150.), 3), 1);
        assert!(quiet(&torque(160., TORQUE_MIN)));
        assert!(quiet(&torque(140., 150.)));
    }
}
