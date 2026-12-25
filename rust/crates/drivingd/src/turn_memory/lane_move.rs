//! Tells native CD210 of a lane change that the driver makes by hand right after a turn.
//!
//! With no turn signal, or a late one, nobody asks the model for a lane change. It keeps to
//! the lane it came out of the turn in, and the command stays up to 48 degrees behind the
//! driver's hands: nine turns of 12-23 and 12-24 ended so. With the hands off in the middle
//! of it the replayed car went back to the old lane.
//!
//! The lane line decides, not the hands alone: the driver has pushed toward it, it is near
//! and coming nearer, the road goes on behind it, and the car steers the other way. The model
//! is then told of a lane change. It is taken out of its memory again when the car is over
//! the line, so that another lane does not follow, or when the driver stops it.
//!
//! Replayed in a closed loop from original video with the hands off from that moment on, the
//! car ended in the new lane in eight moves of eight; without it, it went back 1.7 to 3.2 m.
//! Two scenes where the driver changed no lane moved the car by 0.13 m at most.
//!
//! Only over a line that the car's own camera has as dashed white just then. Two of the
//! drivers' moves went over a yellow centre line and one over a blue one: with the hands off
//! the car must come back from there.
//!
//! Only within 8 s of a wheel angle of 45 degrees, not with a car beside or the other
//! turn signal, and nothing reaches `DesireHelper`, the lamps or remote models.
use std::collections::VecDeque;

const TURN_DEG: f64 = 45.;
const AFTER_TURN_S: f64 = 8.;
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
}

#[derive(Default)]
pub struct LaneMove {
    last: Option<f64>,
    turned: Option<f64>,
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
            // The turn is remembered through a request that ends.
            let turned = car.filter(|c| c.wheel.abs() >= TURN_DEG).map(|_| now);
            *self = Self {
                last: Some(now),
                turned: turned.or(self.turned),
                ..Self::default()
            };
            return None;
        };
        self.last = Some(now);
        if car.wheel.abs() >= TURN_DEG {
            self.turned = Some(now);
        }
        let after = self
            .turned
            .is_some_and(|t| now > t && now - t <= AFTER_TURN_S);
        let swapped = self.track.back().is_some_and(|(_, line)| {
            (0..2).any(|side| (view.line[side] - line[side]).abs() > SWAP)
        });
        if !after || swapped || car.speed <= MIN_SPEED {
            self.pushed = [0.; 2];
            self.track.clear();
            self.hold = None;
        }
        if !after {
            return None;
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
                hold.stopped = if push > PUSH && rate < RATE_END {
                    hold.stopped + dt
                } else {
                    0.
                };
                if !free
                    || car.yellow[side]
                    || near - hold.nearest > OVER
                    || hold.stopped >= STOPPED_S - 1e-6
                    || now - hold.since > HOLD_S
                {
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
                });
            }
        }
        self.hold.as_ref().map(|hold| hold.side)
    }
}

#[cfg(test)]
mod tests {
    use super::{Car, LaneMove, View};

    /// Left turn done, the driver takes the lane on the right at 0.5 m/s. `mirror` true for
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

    fn turned(mirror: bool) -> Drive {
        let mut drive = Drive {
            mirror,
            ..Drive::default()
        };
        let mut turn = scene();
        (turn.car.wheel, turn.rate) = (90., 0.);
        assert!(drive.run(&mut turn, 20).iter().all(Option::is_none));
        drive
    }

    fn started(mirror: bool) -> (Drive, Scene) {
        let (mut drive, mut s) = (turned(mirror), scene());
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
            s.view.line = [0.4, 2.6];
            assert!(drive.run(&mut s, 40).iter().all(Option::is_none));
        }
        // The lines move over in a few frames.
        let (mut drive, mut s) = started(false);
        (s.car.torque, s.rate) = (0., -6.);
        let out = drive.run(&mut s, 6);
        assert!(out[1].is_some() && out[5].is_none());
    }

    #[test]
    fn nothing_without_a_turn_before_or_where_the_driver_only_follows_the_road() {
        let none = |mut drive: Drive, change: &dyn Fn(&mut Scene)| {
            let mut s = scene();
            change(&mut s);
            drive.run(&mut s, 45).iter().all(Option::is_none)
        };
        assert!(!none(turned(false), &|_| {}));
        assert!(none(Drive::default(), &|_| {}), "no turn");
        let mut late = turned(false);
        let mut straight = scene();
        (straight.car.torque, straight.rate) = (0., 0.);
        late.run(&mut straight, 165);
        assert!(none(late, &|_| {}), "8 s after it");
        let cases: [(&str, &dyn Fn(&mut Scene)); 11] = [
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
            assert!(none(turned(false), change), "{why}");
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
        // Stale inputs, or a request: at once, and the turn is not forgotten.
        let (mut drive, mut s) = started(false);
        drive.now += 0.05;
        assert_eq!(drive.m.update(drive.now, None, None), None);
        s.view.line = [1.6, 1.4];
        assert!(drive.run(&mut s, 30).iter().any(Option::is_some));
    }
}
