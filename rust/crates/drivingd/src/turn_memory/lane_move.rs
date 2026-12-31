//! Tells native CD210 of a lane change that the driver makes by hand.
//!
//! With no turn signal, or a late one, nobody asks the model for a lane change. It keeps to
//! its lane and the command stays behind the driver's hands, up to 48 degrees right after a
//! turn. With the hands off in the middle of it the replayed car went back to the old lane.
//!
//! `over_line` decides, with a higher mark than for the lamp: a driver who only rides the line
//! past something must not be taken into the next lane. The model is told of a lane change and
//! it is taken out of its memory again 1.5 s after the car is over the line, so that another
//! lane does not follow, or when the driver stops it. Before the line it also ends 0.3 s after
//! the score has let go: a driver who stops beside the line and takes the hands off only wanted to
//! pass something. Kept for the 4 s it had, the notice took the replayed car over the line.
//!
//! Replayed in a closed loop from original video with the hands off from that moment on, the
//! car was within 0.3 m of the driver's line in the new lane after 5 s in all of 6 moves;
//! without it, 5 of them went back by 1.5 m or more. In 100 h of logs, each drive judged by
//! what the others taught, it knew 251 of 533 changes before the line and was wrong 3 or 4
//! times; the rule before it, on push, distance and speed toward the line, 176 and 55 times.
//!
//! Only over a line that was white before the car came near it: from a yellow centre line or a
//! blue one the car must come back with the hands off. Over a dashed one at once, over a solid
//! or double one when the score has stayed for 0.15 s and nothing yellow or blue was read in
//! the last 3 s. With the dashed ones alone 90 of the 283 changes missed in those 100 h had the
//! score in time; now 300 of 533 are known before the line, on 14 ways to split the drives, and
//! the wrong ones are the same 3 to 5.
//!
//! Not in a turn (45 degrees of wheel), not with a car beside, by the checks of a lane change
//! with the lever, or the other turn signal, and nothing reaches `DesireHelper`, the lamps or
//! remote models.
use openpilot_control_policy::over_line::{GONE, TOLD};
use std::collections::VecDeque;

const TURN_DEG: f64 = 45.;
const MIN_SPEED: f64 = 15. / 3.6;
/// Driver torque (steeringPressed is 250).
const PUSH: f64 = 150.;
/// How fast the car still comes nearer to the line (m/s).
const RATE_END: f64 = 0.1;
const RATE_WINDOW_S: f64 = 0.5;
/// After a notice has ended the car must come nearer this fast (m/s) for the next one on that
/// side, until the score has let go. A car held beside the line under a score that stays high
/// was told of a change again on the very next frame. The first notice does not wait: that
/// would lose 7 of 243 in time.
const AGAIN: f64 = 0.3;
/// The score has to stay for this many frames (0.15 s) over a white line that is not dashed: a
/// peak of one to three was wrong 3 times.
const STAYS: u32 = 4;
/// The model's lines move over by a lane when the car is on one, at once or in a few frames.
const SWAP: f64 = 0.8;
const OVER: f64 = 1.;
/// From the line to the edge of the road (m).
const ROOM: f64 = 2.2;
/// The driver keeps pushing and the car no longer comes nearer: it is held there. Or the score is
/// under `GONE`, with the hands on or off: once told, the model plans the change, which holds the
/// score up as long as the car goes on.
const STOPPED_S: f64 = 0.3;
const HOLD_S: f64 = 4.;
/// Once over the line, until the model is at home in the new lane: it went back from two of
/// eleven when this was 0.
const SETTLE_S: f64 = 1.5;
/// The hand the other way for this long (time without it counts back), or this hard at once: the
/// driver goes back. He also straightens the car like that. In 6 h on the car one frame of it
/// ended 6 notices before the line; the command swung back to the old lane, and he finished all
/// 6 changes.
const AGAINST_S: f64 = 0.3;
const PULL: f64 = 400.;
const MAX_GAP: f64 = 0.15;

/// Of the last published model. The left one first, distances from the car outward.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct View {
    pub line: [f64; 2],
    pub edge: [f64; 2],
    /// `over_line` for it.
    pub over: [f64; 2],
    /// The line was dashed white before the car came near it.
    pub dashed: [bool; 2],
    /// It was another white one, for certain.
    pub white: [bool; 2],
}

/// Angle and torque are left positive.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Car {
    pub speed: f64,
    pub wheel: f64,
    pub torque: f64,
    pub beside: [bool; 2],
    pub lamp: [bool; 2],
}

struct Hold {
    side: usize,
    since: f64,
    stopped: f64,
    against: f64,
    nearest: f64,
    /// Since when the car is over the line.
    over: Option<f64>,
}

#[derive(Default)]
pub struct LaneMove {
    last: Option<f64>,
    track: VecDeque<(f64, [f64; 2])>,
    hold: Option<Hold>,
    /// Frames in a row with the score over `TOLD`.
    sure: [u32; 2],
    /// A notice has ended on that side and the score has not let go since.
    ended: [bool; 2],
    /// The driver refused a lane change he had asked for: nothing is told until the score,
    /// which the car on its way to that line still holds up, has let go.
    refused: [bool; 2],
}

impl LaneMove {
    pub fn refuse(&mut self) {
        self.end();
        self.refused = [true; 2];
    }

    fn end(&mut self) {
        if let Some(hold) = self.hold.take() {
            self.ended[hold.side] = true;
        }
    }

    /// The side (0 left, 1 right) of the move in progress. `car` and `view` are None where
    /// they are stale or something else is asked of the model.
    pub fn update(&mut self, now: f64, car: Option<&Car>, view: Option<&View>) -> Option<usize> {
        let last = self.last;
        let dt = last.map_or(f64::NAN, |last| now - last);
        let (Some(car), Some(view), true) = (car, view, dt > 0. && dt <= MAX_GAP) else {
            self.end();
            *self = Self {
                last: Some(now),
                ended: self.ended,
                refused: self.refused,
                ..Self::default()
            };
            return None;
        };
        self.last = Some(now);
        let before = self.track.back().map(|(_, line)| *line);
        let swapped = before
            .is_some_and(|line| (0..2).any(|side| (view.line[side] - line[side]).abs() > SWAP));
        let out = car.speed <= MIN_SPEED || car.wheel.abs() >= TURN_DEG;
        if out {
            self.end();
        }
        if out || swapped {
            self.track.clear();
        }
        self.track.push_back((now, view.line));
        while self
            .track
            .front()
            .is_some_and(|(t, _)| now - t > RATE_WINDOW_S)
        {
            self.track.pop_front();
        }
        for side in 0..2 {
            let near = view.line[side];
            let rate = match self.track.front() {
                Some((t, line)) if self.track.len() > 4 => {
                    (line[side] - near) / (now - t).max(0.25)
                }
                _ => 0.,
            };
            let push = if side == 0 { car.torque } else { -car.torque };
            // The next attempt.
            self.ended[side] &= view.over[side] >= GONE;
            self.refused[side] &= view.over[side] >= GONE;
            self.sure[side] = if view.over[side] > TOLD {
                self.sure[side].saturating_add(1)
            } else {
                0
            };
            let needed = if view.dashed[side] {
                1
            } else if view.white[side] {
                STAYS
            } else {
                u32::MAX
            };
            let free = !car.beside[side] && !car.lamp[1 - side] && !out;
            if let Some(hold) = self.hold.as_mut().filter(|hold| hold.side == side) {
                // In the next lane both lines move over at once, or this one is farther off and
                // stays there: a line that jumps for one frame is taken back in the next.
                let was = before.unwrap_or(view.line);
                let both = near - was[side] > SWAP && was[1 - side] - view.line[1 - side] > SWAP;
                if was[side] - near < SWAP {
                    hold.nearest = hold.nearest.min(near);
                }
                if both || near - hold.nearest > OVER {
                    hold.over.get_or_insert(now);
                } else if hold.over == last && near - hold.nearest < SWAP {
                    hold.over = None;
                }
                hold.stopped = if (push > PUSH && rate < RATE_END) || view.over[side] < GONE {
                    hold.stopped + dt
                } else {
                    0.
                };
                hold.against = if push < -PUSH {
                    hold.against + dt
                } else {
                    (hold.against - dt).max(0.)
                };
                let refused = push < -PULL || hold.against >= AGAINST_S - 1e-6;
                let done = match hold.over {
                    Some(over) => now - over >= SETTLE_S - 1e-6,
                    None => hold.stopped >= STOPPED_S - 1e-6 || now - hold.since > HOLD_S,
                };
                if !free || refused || done {
                    self.end();
                }
            } else if self.hold.is_none()
                && free
                && push >= -PUSH
                && self.sure[side] >= needed
                && (!self.ended[side] || rate > AGAIN)
                && !self.refused[side]
                && view.edge[side] - near > ROOM
            {
                self.ended[side] = false;
                self.hold = Some(Hold {
                    side,
                    since: now,
                    stopped: 0.,
                    against: 0.,
                    nearest: near,
                    over: None,
                });
            }
        }
        self.hold.as_ref().map(|hold| hold.side)
    }
}

#[cfg(test)]
mod tests {
    use super::{Car, LaneMove, View};

    /// The driver takes the lane on the right at 0.5 m/s. `mirror` true for
    /// the other way round.
    #[derive(Clone, Copy)]
    struct Scene {
        car: Car,
        view: View,
        rate: f64,
    }

    fn scene() -> Scene {
        Scene {
            car: Car {
                speed: 12.,
                wheel: -3.,
                torque: -300.,
                ..Car::default()
            },
            view: View {
                line: [2., 1.],
                edge: [9., 6.],
                over: [0., 0.99],
                dashed: [true; 2],
                white: [false; 2],
            },
            rate: 0.5,
        }
    }

    #[derive(Default)]
    struct Drive {
        m: LaneMove,
        now: f64,
        mirror: bool,
    }

    impl Drive {
        fn step(&mut self, s: &mut Scene) -> Option<usize> {
            self.now += 0.05;
            s.view.line[1] -= s.rate * 0.05;
            s.view.line[0] += s.rate * 0.05;
            let (mut car, mut view) = (s.car, s.view);
            if self.mirror {
                (car.wheel, car.torque) = (-car.wheel, -car.torque);
                car.beside.reverse();
                car.lamp.reverse();
                view.line.reverse();
                view.edge.reverse();
                view.over.reverse();
                view.dashed.reverse();
                view.white.reverse();
            }
            let side = self.m.update(self.now, Some(&car), Some(&view));
            side.map(|side| if self.mirror { 1 - side } else { side })
        }

        fn run(&mut self, s: &mut Scene, steps: usize) -> Vec<Option<usize>> {
            (0..steps).map(|_| self.step(s)).collect()
        }
    }

    fn drive(mirror: bool) -> Drive {
        Drive {
            mirror,
            ..Drive::default()
        }
    }

    fn started(mirror: bool) -> (Drive, Scene) {
        let (mut drive, mut s) = (drive(mirror), scene());
        s.view.over[1] = 0.97;
        assert!(drive.run(&mut s, 6).iter().all(Option::is_none), "not sure");
        s.view.over[1] = 0.99;
        assert_eq!(drive.step(&mut s), Some(1));
        // Once told, the model plans the change: the score stays above GONE as long as it goes on.
        s.view.over[1] = 0.5;
        (drive, s)
    }

    #[test]
    fn it_lasts_with_the_hands_off_until_the_car_is_over_the_line() {
        for mirror in [false, true] {
            let (mut drive, mut s) = started(mirror);
            // The driver lets go.
            (s.car.torque, s.car.wheel) = (0., 0.);
            assert!(drive.run(&mut s, 25).iter().all(|side| *side == Some(1)));
            // Over it there is no score of the line that was crossed.
            (s.view.line, s.view.over, s.rate) = ([0.4, 2.6], [0.; 2], 0.);
            let out = drive.run(&mut s, 60);
            assert!(out[..30].iter().all(Option::is_some));
            assert!(out[30..].iter().all(Option::is_none));
        }
        // The lines move over in a few frames.
        let (mut drive, mut s) = started(false);
        (s.car.torque, s.rate) = (0., -6.);
        drive.run(&mut s, 5);
        s.rate = 0.;
        let out = drive.run(&mut s, 32);
        assert!(out[25].is_some() && out[31].is_none());
    }

    #[test]
    fn nothing_where_the_car_must_not_go_by_itself() {
        let none = |change: &dyn Fn(&mut Scene)| {
            let (mut drive, mut s) = (drive(false), scene());
            change(&mut s);
            drive.run(&mut s, 20).iter().all(Option::is_none)
        };
        assert!(!none(&|_| {}));
        type Case<'a> = (&'a str, &'a dyn Fn(&mut Scene));
        let cases: [Case<'_>; 7] = [
            ("in a turn", &|s| s.car.wheel = 50.),
            ("yellow, blue or unknown", &|s| s.view.dashed[1] = false),
            ("pushed back", &|s| s.car.torque = 200.),
            ("the edge of the road", &|s| s.view.edge[1] = 1.6),
            ("a car beside", &|s| s.car.beside[1] = true),
            ("the other turn signal", &|s| s.car.lamp[0] = true),
            ("slow", &|s| s.car.speed = 4.),
        ];
        for (why, change) in cases {
            assert!(none(change), "{why}");
        }
    }

    /// As on 2026-12-30 (83/156): solid white, the score over the mark well before the line.
    #[test]
    fn over_another_white_line_the_score_has_to_stay() {
        for mirror in [false, true] {
            let (mut drive, mut s) = (drive(mirror), scene());
            (s.view.dashed, s.view.white) = ([false; 2], [false, true]);
            // The first one only starts it.
            let out = drive.run(&mut s, 5);
            assert_eq!(out, [None, None, None, None, Some(1)]);
            // Peaks of three frames are not enough, nor is what was before a gap.
            let (mut drive, mut s) = (self::drive(mirror), scene());
            (s.view.dashed, s.view.white, s.rate) = ([false; 2], [false, true], 0.1);
            for _ in 0..5 {
                s.view.over[1] = 0.99;
                assert!(drive.run(&mut s, 3).iter().all(Option::is_none));
                s.view.over[1] = 0.97;
                assert_eq!(drive.step(&mut s), None);
            }
            s.view.over[1] = 0.99;
            drive.run(&mut s, 3);
            drive.now += 0.2;
            let out = drive.run(&mut s, 5);
            assert_eq!(out, [None, None, None, None, Some(1)]);
        }
    }

    #[test]
    fn it_ends_before_the_line_when_the_car_stops_and_the_hands_go_off() {
        for mirror in [false, true] {
            let (mut drive, mut s) = started(mirror);
            // Up to the line, 0.65 m off it, and no farther: as over_line has it, 0.24.
            assert!(drive.run(&mut s, 6).iter().all(Option::is_some));
            (s.car.torque, s.car.wheel, s.rate) = (0., 0., 0.);
            // A few frames of it are nothing yet.
            for over in [0.24, 0.5] {
                s.view.over[1] = over;
                assert!(drive.run(&mut s, 4).iter().all(Option::is_some));
            }
            s.view.over[1] = 0.24;
            let out = drive.run(&mut s, 80);
            assert!(out[4].is_some() && out[6..].iter().all(Option::is_none));
        }
    }

    #[test]
    fn a_line_that_jumps_for_a_frame_is_not_the_next_lane() {
        for (line, jump) in [(0, -1.5), (0, 1.5), (1, -1.5), (1, 1.5)] {
            for mirror in [false, true] {
                let (mut drive, mut s) = started(mirror);
                (s.car.torque, s.car.wheel, s.rate, s.view.over[1]) = (0., 0., 0., 0.24);
                s.view.line[line] += jump;
                assert!(drive.step(&mut s).is_some());
                s.view.line[line] -= jump;
                let out = drive.run(&mut s, 7);
                assert!(out[6].is_none(), "line {line} by {jump}");
            }
        }
    }

    /// As reviewed: the car stands beside the line, the driver pushes on and the score stays high.
    #[test]
    fn a_car_that_no_longer_moves_over_is_told_of_once() {
        for mirror in [false, true] {
            // It ends by itself, on a hard pull the other way or on inputs that go stale.
            for how in 0..3 {
                let (mut drive, mut s) = started(mirror);
                (s.car.torque, s.view.over[1], s.rate) = (-350., 0.99, 0.);
                if how == 1 {
                    s.car.torque = 405.;
                    assert_eq!(drive.step(&mut s), None);
                    s.car.torque = -350.;
                } else if how == 2 {
                    drive.now += 0.05;
                    assert_eq!(drive.m.update(drive.now, None, None), None);
                }
                let out = drive.run(&mut s, 200);
                let from = if how == 2 { 0 } else { 16 };
                assert!(out[from..].iter().all(Option::is_none), "{how}");
                // Not while it only drifts, but as soon as it moves over again.
                s.rate = 0.25;
                assert!(drive.run(&mut s, 20).iter().all(Option::is_none));
                s.rate = 0.6;
                assert!(drive.run(&mut s, 10).iter().any(Option::is_some));
                // Or when the score has let go: that is the next attempt.
                s.rate = 0.;
                drive.run(&mut s, 200);
                s.view.over[1] = 0.2;
                assert_eq!(drive.step(&mut s), None);
                s.view.over[1] = 0.99;
                assert_eq!(drive.step(&mut s), Some(1));
            }
        }
    }

    /// As on 2026-12-30 (82/22), astride the line: 0.15 s at up to 245 the other way.
    #[test]
    fn a_touch_the_other_way_does_not_end_it_but_a_push_does() {
        for mirror in [false, true] {
            let (mut drive, mut s) = started(mirror);
            // Nor do touches with a gap as long, one hard frame, or a light hand.
            for (torque, steps) in [
                (245., 5),
                (-100., 5),
                (245., 5),
                (-100., 5),
                (395., 1),
                (0., 1),
                (145., 10),
            ] {
                s.car.torque = torque;
                let out = drive.run(&mut s, steps);
                assert!(out.iter().all(Option::is_some), "{torque}");
            }
            s.car.torque = 155.;
            let out = drive.run(&mut s, 7);
            assert!(out[4].is_some() && out[5..].iter().all(Option::is_none));
            // A push that wavers, one frame in six off: two frames later.
            let (mut drive, mut s) = started(mirror);
            for (torque, steps) in [(200., 5), (0., 1), (200., 1)] {
                s.car.torque = torque;
                let out = drive.run(&mut s, steps);
                assert!(out.iter().all(Option::is_some));
            }
            assert_eq!(drive.step(&mut s), None);
            // Over the line a hard pull ends it at once too.
            let (mut drive, mut s) = started(mirror);
            (s.view.line, s.view.over, s.rate) = ([0.4, 2.6], [0.; 2], 0.);
            assert!(drive.run(&mut s, 5).iter().all(Option::is_some));
            s.car.torque = 405.;
            assert_eq!(drive.step(&mut s), None);
        }
    }

    #[test]
    fn it_ends_when_the_move_ends() {
        // The driver holds it in the lane after all: the rate is of the last 0.5 s.
        let (mut drive, mut s) = started(false);
        s.rate = 0.;
        let out = drive.run(&mut s, 30);
        assert!(out[8].is_some() && out[16..].iter().all(Option::is_none));
        let changes: [&dyn Fn(&mut Scene); 5] = [
            &|s| s.car.wheel = -50.,
            &|s| s.car.torque = 405.,
            &|s| s.car.beside[1] = true,
            &|s| s.car.lamp[0] = true,
            &|s| s.car.speed = 4.,
        ];
        for change in changes {
            let (mut drive, mut s) = started(false);
            change(&mut s);
            assert_eq!(drive.step(&mut s), None);
        }
        // With the hands off it goes on, for 4 s at most.
        let (mut drive, mut s) = started(false);
        (s.rate, s.car.torque) = (0., 0.);
        let out = drive.run(&mut s, 85);
        assert!(out[75].is_some() && out[82].is_none());
        // Stale inputs, or a request: at once.
        let (mut drive, mut s) = started(false);
        drive.now += 0.05;
        assert_eq!(drive.m.update(drive.now, None, None), None);
        s.view.over[1] = 0.99;
        assert!(drive.run(&mut s, 8).iter().any(Option::is_some));
    }
}
