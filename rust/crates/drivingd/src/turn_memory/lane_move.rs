//! Tells native CD210 of a lane change that the driver makes by hand.
//!
//! With no turn signal, or a late one, nobody asks the model for a lane change. It keeps to
//! its lane and the command stays behind the driver's hands, up to 48 degrees right after a
//! turn. With the hands off in the middle of it the replayed car went back to the old lane.
//!
//! The lane line decides, not the hands alone: the driver has pushed toward it, it is near
//! and coming nearer, the road goes on behind it, and the car steers the other way. The model
//! is then told of a lane change. It is taken out of its memory again 1.5 s after the car is
//! over the line, so that another lane does not follow, or when the driver stops it.
//!
//! Replayed in a closed loop from original video with the hands off from that moment on, the
//! car ended within 0.6 m of the driver's line in the new lane in 13 of 14 moves; without
//! it, it went back 1.6 to 4.0 m. In 16.9 h of logs 110 lane changes were found and 24 times
//! something else, mostly for less than 1 s with the driver steering.
//!
//! Only over a line that the car's own camera has as dashed white just then. Two of the
//! drivers' moves went over a yellow centre line and one over a blue one: with the hands off
//! the car must come back from there. Not in a turn (45 degrees of wheel), not with a car
//! beside or the other turn signal, and nothing reaches `DesireHelper`, the lamps or remote
//! models.
use std::collections::VecDeque;

const TURN_DEG: f64 = 45.;
const MIN_SPEED: f64 = 15. / 3.6;
/// Driver torque (steeringPressed is 250) and for how long.
const PUSH: f64 = 150.;
const PUSH_S: f64 = 0.25;
/// From the middle of the car to the line (m), and how fast that shrinks (m/s).
const NEAR: f64 = 1.05;
const RATE: f64 = 0.25;
const RATE_END: f64 = 0.1;
const RATE_WINDOW_S: f64 = 0.5;
/// The model's lines move over by a lane when the car is on one, at once or in a few frames.
const SWAP: f64 = 0.8;
const OVER: f64 = 1.;
/// The line was sure this recently; under the car it is often lost.
const SEEN_PROB: f64 = 0.3;
const SEEN_S: f64 = 1.5;
/// From the line to the edge of the road (m).
const ROOM: f64 = 2.2;
/// The command is this far behind the wheel, the wheel is out of the turn and the path does
/// not lead over the line: else the road bends, or the model goes there itself.
const BEHIND_DEG: f64 = 8.;
const WHEEL_DEG: f64 = 25.;
const PATH_DEG: f64 = 1.;
/// The driver keeps pushing and the car no longer comes nearer: it is held there.
const STOPPED_S: f64 = 0.3;
const HOLD_S: f64 = 4.;
/// Once over the line, until the model is at home in the new lane: it went back from two of
/// eleven when this was 0.
const SETTLE_S: f64 = 1.5;
const MAX_GAP: f64 = 0.15;

/// Of the last published model. The left one first, distances from the car outward.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct View {
    pub line: [f64; 2],
    pub prob: [f64; 2],
    pub edge: [f64; 2],
    /// Heading of the path 2.5 s ahead, degrees to the left.
    pub heading: f64,
}

/// Angles and torque are left positive.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Car {
    pub speed: f64,
    pub wheel: f64,
    pub command: f64,
    pub torque: f64,
    pub beside: [bool; 2],
    pub lamp: [bool; 2],
    /// What the car's camera has of the lines: dashed white, and yellow.
    pub dashed: [bool; 2],
    pub yellow: [bool; 2],
}

struct Hold {
    side: usize,
    since: f64,
    stopped: f64,
    nearest: f64,
    /// Since when the car is over the line.
    over: Option<f64>,
}

#[derive(Default)]
pub struct LaneMove {
    last: Option<f64>,
    seen: [Option<f64>; 2],
    pushed: [f64; 2],
    track: VecDeque<(f64, [f64; 2])>,
    hold: Option<Hold>,
}

impl LaneMove {
    /// The side (0 left, 1 right) of the move in progress. `car` and `view` are None where
    /// they are stale or something else is asked of the model.
    pub fn update(&mut self, now: f64, car: Option<&Car>, view: Option<&View>) -> Option<usize> {
        let dt = self.last.map_or(f64::NAN, |last| now - last);
        let (Some(car), Some(view), true) = (car, view, dt > 0. && dt <= MAX_GAP) else {
            *self = Self {
                last: Some(now),
                ..Self::default()
            };
            return None;
        };
        self.last = Some(now);
        let swapped = self.track.back().is_some_and(|(_, line)| {
            (0..2).any(|side| (view.line[side] - line[side]).abs() > SWAP)
        });
        let out = car.speed <= MIN_SPEED || car.wheel.abs() >= TURN_DEG;
        if out {
            self.hold = None;
        }
        if out || swapped {
            self.pushed = [0.; 2];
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
            let left = if side == 0 { 1. } else { -1. };
            let near = view.line[side];
            let push = left * car.torque;
            if (SEEN_PROB..=1.).contains(&view.prob[side]) {
                self.seen[side] = Some(now);
            }
            self.pushed[side] = if push > PUSH {
                self.pushed[side] + dt
            } else {
                0.
            };
            let rate = match self.track.front() {
                Some((t, line)) if self.track.len() > 4 => {
                    (line[side] - near) / (now - t).max(0.25)
                }
                _ => 0.,
            };
            let free =
                push >= -PUSH && !car.beside[side] && !car.lamp[1 - side] && car.speed > MIN_SPEED;
            if let Some(hold) = self.hold.as_mut().filter(|hold| hold.side == side) {
                hold.nearest = hold.nearest.min(near);
                if swapped || near - hold.nearest > OVER {
                    hold.over.get_or_insert(now);
                }
                hold.stopped = if push > PUSH && rate < RATE_END {
                    hold.stopped + dt
                } else {
                    0.
                };
                let done = match hold.over {
                    Some(over) => now - over >= SETTLE_S - 1e-6,
                    None => hold.stopped >= STOPPED_S - 1e-6 || now - hold.since > HOLD_S,
                };
                if !free || car.yellow[side] || done {
                    self.hold = None;
                    self.pushed[side] = 0.;
                }
            } else if self.hold.is_none()
                && free
                && car.dashed[side]
                && self.pushed[side] >= PUSH_S - 1e-6
                && self.seen[side].is_some_and(|t| now - t < SEEN_S)
                && near < NEAR
                && rate > RATE
                && view.edge[side] - near > ROOM
                && left * (car.command - car.wheel) < -BEHIND_DEG
                && left * car.wheel < WHEEL_DEG
                && left * view.heading < PATH_DEG
            {
                self.hold = Some(Hold {
                    side,
                    since: now,
                    stopped: 0.,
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
                command: 20.,
                torque: -300.,
                dashed: [true; 2],
                ..Car::default()
            },
            view: View {
                line: [1.6, 1.4],
                prob: [0.1, 0.6],
                edge: [9., 6.],
                heading: 3.,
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
                for v in [
                    &mut car.wheel,
                    &mut car.command,
                    &mut car.torque,
                    &mut view.heading,
                ] {
                    *v = -*v;
                }
                car.beside.reverse();
                car.lamp.reverse();
                car.dashed.reverse();
                car.yellow.reverse();
                view.line.reverse();
                view.prob.reverse();
                view.edge.reverse();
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
        let out = drive.run(&mut s, 17);
        assert_eq!(out[16], Some(1));
        // Not before the line is within 1.05 m.
        assert!(out[..13].iter().all(Option::is_none));
        (drive, s)
    }

    #[test]
    fn it_lasts_with_the_hands_off_until_the_car_is_over_the_line() {
        for mirror in [false, true] {
            let (mut drive, mut s) = started(mirror);
            // The driver lets go and the line is lost under the car.
            (s.car.torque, s.car.wheel, s.view.prob[1]) = (0., 0., 0.);
            s.car.dashed = [false; 2];
            assert!(drive.run(&mut s, 25).iter().all(|side| *side == Some(1)));
            (s.view.line, s.rate) = ([0.4, 2.6], 0.);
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
    fn nothing_where_the_driver_only_follows_the_road() {
        let none = |mut drive: Drive, change: &dyn Fn(&mut Scene)| {
            let mut s = scene();
            change(&mut s);
            drive.run(&mut s, 45).iter().all(Option::is_none)
        };
        assert!(!none(drive(false), &|_| {}));
        type Case<'a> = (&'a str, &'a dyn Fn(&mut Scene));
        let cases: [Case<'_>; 12] = [
            ("in a turn", &|s| (s.car.wheel, s.car.command) = (50., 70.)),
            ("yellow, solid or unknown", &|s| s.car.dashed[1] = false),
            ("no push", &|s| s.car.torque = -100.),
            ("not nearer", &|s| (s.rate, s.view.line[1]) = (0.1, 0.9)),
            ("the edge of the road", &|s| s.view.edge[1] = 1.6),
            ("a car beside", &|s| s.car.beside[1] = true),
            ("the other turn signal", &|s| s.car.lamp[0] = true),
            ("the command is with the hands", &|s| s.car.command = 2.),
            ("deep in a bend", &|s| {
                (s.car.wheel, s.car.command) = (-30., 0.)
            }),
            ("the path leads over the line", &|s| s.view.heading = -3.),
            ("no line", &|s| s.view.prob[1] = 0.1),
            ("slow", &|s| s.car.speed = 4.),
        ];
        for (why, change) in cases {
            assert!(none(drive(false), change), "{why}");
        }
    }

    #[test]
    fn it_ends_when_the_move_ends() {
        // The driver holds it in the lane after all: the rate is of the last 0.5 s.
        let (mut drive, mut s) = started(false);
        s.rate = 0.;
        let out = drive.run(&mut s, 30);
        assert!(out[8].is_some() && out[16..].iter().all(Option::is_none));
        let changes: [&dyn Fn(&mut Scene); 6] = [
            &|s| s.car.wheel = -50.,
            &|s| s.car.yellow[1] = true,
            &|s| s.car.torque = 200.,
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
        s.view.line = [1.6, 1.4];
        assert!(drive.run(&mut s, 30).iter().any(Option::is_some));
    }
}
