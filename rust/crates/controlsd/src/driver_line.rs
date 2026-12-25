//! Keeps the place on a lane line that the driver has taken by hand.
//!
//! To pass a parked car, a bus or a truck the driver steers onto the line and stays there. The
//! model and the lane planner go back to the middle: in 218 such rides of a second or more
//! (100 h of the owner's IONIQ 5 PE) the driver held half of the time more than 320 against it,
//! and the car went back as soon as the hands were off. It is no lane change either, so
//! `over_line` lights no lamp and tells the model nothing.
//!
//! So once the driver has pushed the car onto a line for half a second, the path is moved to
//! where the car is: pure pursuit of the lane middle plus that offset, as `centering` and
//! `pocket_hold` do it, with the same small force, and only against going back. It follows
//! the driver as long as the push lasts, stays for 3 s after that, while a car is beside on
//! the other side for up to 8 s, and then lets the car go back. The driver taking it back, a
//! car beside on the side of the line, a turn signal, a lane change or a bend ends it at
//! once. On a yellow line, or one whose colour the camera does not know, it lasts only as
//! long as the push: with the hands off the car must come back from oncoming traffic.
//!
//! A line that the car has just come over is another matter. The driver then pushes toward it
//! to straighten the car in the new lane, so for 4 s a push onto it counts for nothing.
//!
//! Replayed in a closed loop from original video (11 rides, hands off in the middle of them):
//! after 3 s the car was 0.17 m from the driver's place, without this 0.62 m, and after 8 s
//! back in the middle. In 100 h of logs it held 160 times outside lane changes, 10 minutes in
//! all, 10 of them on the line just come over; without the 4 s 207 times, 49 of them so.
//!
//! Model y and curvature are positive to the right, torque to the left.

use crate::centering::at;

const DT: f64 = 0.01;
const MIN_SPEED: f64 = 30. / 3.6;
const CURVATURE_MAX: f64 = 1. / 200.;
const LINE_PROB_MIN: f64 = 0.3;
const WIDTH: std::ops::Range<f64> = 2.4..4.6;
/// Driver torque (steeringPressed is 250) and for how long, with the tyre on the line.
const PUSH: f64 = 150.;
const PUSH_S: f64 = 0.5;
const ON_LINE: f64 = 1.;
const BACK_S: f64 = 0.1;
/// This much nearer to the middle of the lane than the place: the driver took the car back, or
/// it is over the line and the model gives the next lane.
const BACK_M: f64 = 0.5;
/// With the other line nearer than this the car may be going over it, and from then on has it
/// on this side: no push onto this side counts for so long.
const OVER: f64 = 0.8;
const OVER_S: f64 = 4.;
/// Nearer than this the car's camera already gives the colour of the next line.
const CLEAR: f64 = 1.05;
/// A line is yellow for this long after it was last seen so, not counted on the line.
const YELLOW_S: f64 = 1.;
/// Never held nearer to the line than this, the tyre a hand's breadth or two over it.
const REST: f64 = 0.55;
const KEEP_S: f64 = 3.;
const KEEP_BESIDE_S: f64 = 8.;
/// The lines may be unsure for this long.
const LOST_S: f64 = 1.;
const LOOKAHEAD_S: f64 = 1.5;
const LOOKAHEAD_MIN: f64 = 12.;
const LOOKAHEAD_MAX: f64 = 40.;
/// m/s² of added lateral acceleration, and its change per second.
const ACCEL_MAX: f64 = 0.5;
const RATE: f64 = 1.;

pub struct Sample<'a> {
    /// Steering, with no lane change, turn, ATC or turn signal.
    pub allowed: bool,
    pub torque: f64,
    /// A car beside, on the left and on the right.
    pub beside: [bool; 2],
    /// carState's leftLaneLine and rightLaneLine: tens 1 white 2 yellow 3 blue.
    pub colour: [i32; 2],
    pub speed: f64,
    pub model_curvature: f64,
    pub lane_x: &'a [f64],
    pub left_y: &'a [f64],
    pub right_y: &'a [f64],
    pub left_prob: f64,
    pub right_prob: f64,
    pub path_x: &'a [f64],
    pub path_y: &'a [f64],
}

struct Hold {
    /// Of the line: 0 left, 1 right.
    side: usize,
    /// Of the car from the middle of the lane, m to the right.
    place: f64,
    /// Seconds since the last push, of going back, and without sure lines.
    quiet: f64,
    back: f64,
    lost: f64,
}

#[derive(Default)]
pub struct DriverLine {
    /// Seconds of pushing on the left and on the right line.
    pushed: [f64; 2],
    /// Seconds for which the car may have come over the left and the right line just now.
    over: [f64; 2],
    hold: Option<Hold>,
    /// Seconds for which the left and the right line still count as yellow.
    yellow: [f64; 2],
    /// Lateral acceleration added (m/s², + right).
    accel: f64,
}

impl DriverLine {
    /// Also while the last of it fades: the lane planner would drop it at once.
    pub fn holds(&self) -> bool {
        self.hold.is_some() || self.accel != 0.
    }

    /// The curvature (1/m, + right) to add to the model's this step.
    pub fn update(&mut self, s: &Sample<'_>) -> f64 {
        let lines = lines(s);
        for side in 0..2 {
            self.over[side] = if lines.is_some_and(|near| near[1 - side] < OVER) {
                OVER_S
            } else {
                (self.over[side] - DT).max(0.)
            };
        }
        let near = lines.filter(|near| sure(s, near[0] + near[1]));
        self.follow(s, near);
        let wanted = match (&self.hold, near) {
            (Some(hold), Some(_)) => {
                let accel = pull(s, hold.place).unwrap_or(0.);
                if hold.side == 0 {
                    accel.clamp(-ACCEL_MAX, 0.)
                } else {
                    accel.clamp(0., ACCEL_MAX)
                }
            }
            _ => 0.,
        };
        self.accel += (wanted - self.accel).clamp(-RATE * DT, RATE * DT);
        self.accel / s.speed.max(MIN_SPEED).powi(2)
    }

    /// Where the driver wants to be, if he does.
    fn follow(&mut self, s: &Sample<'_>, near: Option<[f64; 2]>) {
        let push = [s.torque, -s.torque];
        if !s.allowed || !s.torque.is_finite() {
            self.hold = None;
        }
        for side in (0..2).filter(|&side| near.is_some_and(|near| near[side] >= CLEAR)) {
            let left = &mut self.yellow[side];
            *left = match s.colour[side].div_euclid(10) {
                1 | 3 => (*left - DT).max(0.),
                2 => YELLOW_S,
                // Not known, and as good as yellow until it is.
                _ => left.max(DT),
            };
        }
        let Some(hold) = &mut self.hold else {
            for side in 0..2 {
                let on = s.allowed
                    && push[side] > PUSH
                    && self.over[side] <= 0.
                    && near.is_some_and(|near| near[side] < ON_LINE);
                self.pushed[side] = if on { self.pushed[side] + DT } else { 0. };
                if self.pushed[side] >= PUSH_S - 1e-9 {
                    self.hold = Some(Hold {
                        side,
                        place: 0.,
                        quiet: 0.,
                        back: 0.,
                        lost: 0.,
                    });
                }
            }
            return;
        };
        self.pushed = [0.; 2];
        let pushing = push[hold.side] > PUSH;
        hold.quiet = if pushing { 0. } else { hold.quiet + DT };
        let mut back = push[hold.side] < -PUSH;
        match near {
            Some([left, right]) => {
                hold.lost = 0.;
                let car = (left - right) / 2.;
                let inward = hold.place - car;
                back |= if hold.side == 0 { -inward } else { inward } > BACK_M;
                if pushing {
                    let most = (left + right) / 2. - REST;
                    hold.place = car.clamp(-most, most);
                }
            }
            None => hold.lost += DT,
        }
        hold.back = if back { hold.back + DT } else { 0. };
        let keep = if s.beside[1 - hold.side] {
            KEEP_BESIDE_S
        } else {
            KEEP_S
        };
        if hold.quiet > keep
            || hold.back >= BACK_S - 1e-9
            || hold.lost > LOST_S
            || (!pushing && (s.beside[hold.side] || self.yellow[hold.side] > 0.))
        {
            self.hold = None;
        }
    }
}

/// From the car to the left and to the right line, sure or not.
fn lines(s: &Sample<'_>) -> Option<[f64; 2]> {
    let start = s.lane_x.first().copied()?;
    Some([
        -at(s.lane_x, s.left_y, start)?,
        at(s.lane_x, s.right_y, start)?,
    ])
}

/// Whether they can be trusted, `width` apart.
fn sure(s: &Sample<'_>, width: f64) -> bool {
    let sure = |p: f64| (LINE_PROB_MIN..=1.).contains(&p);
    s.speed.is_finite()
        && s.speed >= MIN_SPEED
        && s.model_curvature.abs() <= CURVATURE_MAX
        && sure(s.left_prob)
        && sure(s.right_prob)
        && WIDTH.contains(&width)
}

/// The lateral acceleration that takes the path to `place` from the lane middle ahead.
fn pull(s: &Sample<'_>, place: f64) -> Option<f64> {
    let ahead = (s.speed * LOOKAHEAD_S).clamp(LOOKAHEAD_MIN, LOOKAHEAD_MAX);
    let middle = (at(s.lane_x, s.left_y, ahead)? + at(s.lane_x, s.right_y, ahead)?) / 2.;
    let offset = middle + place - at(s.path_x, s.path_y, ahead)?;
    Some(2. * offset * s.speed.powi(2) / ahead.powi(2))
}

#[cfg(test)]
mod tests {
    use super::{DriverLine, Sample, ACCEL_MAX, KEEP_BESIDE_S, KEEP_S, REST};

    const XS: [f64; 33] = {
        let mut xs = [0.; 33];
        let mut i = 0;
        while i < 33 {
            xs[i] = 192. * (i as f64 / 32.) * (i as f64 / 32.);
            i += 1;
        }
        xs
    };

    /// 1/s, critically damped.
    const BACK: f64 = 0.65;

    /// 20 m/s on a straight 3.4 m lane with a model that goes back to its middle in 3 s, as in
    /// the recorded rides (0.27 m/s² at 0.64 m).
    struct Road {
        hold: DriverLine,
        /// The car from the middle of the lane, m to the right, and its lateral speed.
        y: f64,
        speed: f64,
        torque: f64,
        beside: [bool; 2],
        colour: [i32; 2],
        allowed: bool,
        prob: f64,
        bend: f64,
        mirror: bool,
        /// The driver holds the car here against everything.
        hands: Option<f64>,
    }

    impl Road {
        fn new(mirror: bool) -> Self {
            Self {
                hold: DriverLine::default(),
                y: 0.,
                speed: 0.,
                torque: 0.,
                beside: [false; 2],
                colour: [10; 2],
                allowed: true,
                prob: 0.9,
                bend: 0.,
                mirror,
                hands: None,
            }
        }

        /// Lateral acceleration added, toward the driver's line (the right one, or mirrored).
        fn step(&mut self) -> f64 {
            let sign = if self.mirror { -1. } else { 1. };
            let y = self.y * sign;
            let left = XS.map(|_| -1.7 - y);
            let right = XS.map(|_| 1.7 - y);
            // Where the model by itself would be, seen from the car.
            let rate = self.speed * sign + BACK * y;
            let path = XS.map(|x| (y + rate * x / 20.) * (-BACK * x / 20.).exp() - y);
            let (mut beside, mut colour) = (self.beside, self.colour);
            if self.mirror {
                beside.reverse();
                colour.reverse();
            }
            let curvature = self.hold.update(&Sample {
                allowed: self.allowed,
                torque: -sign * self.torque,
                beside,
                colour,
                speed: 20.,
                model_curvature: self.bend * sign,
                lane_x: &XS,
                left_y: &left,
                right_y: &right,
                left_prob: self.prob,
                right_prob: self.prob,
                path_x: &XS,
                path_y: &path,
            });
            let added = curvature * 400. * sign;
            let accel = -BACK * BACK * self.y - 2. * BACK * self.speed + added;
            self.speed += accel * 0.01;
            self.y += self.speed * 0.01;
            if let Some(y) = self.hands {
                (self.y, self.speed) = (y, 0.);
            }
            added
        }

        fn run(&mut self, seconds: f64) -> f64 {
            let steps = (seconds * 100.).round() as usize;
            (0..steps).map(|_| self.step()).last().unwrap_or(0.)
        }

        /// Pushed onto the line, 0.8 m off it, for a second.
        fn riding(mirror: bool) -> Self {
            let mut road = Self::new(mirror);
            (road.hands, road.torque) = (Some(0.9), 320.);
            road.run(0.4);
            assert!(road.hold.hold.is_none());
            road.run(0.6);
            assert!(road.hold.hold.is_some());
            (road.hands, road.torque) = (None, 0.);
            road
        }
    }

    #[test]
    fn the_car_stays_where_the_driver_put_it_and_goes_back_later() {
        for mirror in [false, true] {
            let mut road = Road::riding(mirror);
            road.run(KEEP_S - 0.1);
            assert!((0.65..1.).contains(&road.y), "{}", road.y);
            road.run(8.);
            assert!(!road.hold.holds() && road.y.abs() < 0.1, "{}", road.y);
            // Without it the car is most of the way back by then.
            let mut alone = Road::new(mirror);
            alone.y = 0.9;
            alone.run(KEEP_S - 0.1);
            assert!(alone.y < 0.45, "{}", alone.y);
        }
    }

    #[test]
    fn it_stays_longer_beside_a_car_and_never_beside_one_on_the_line_side() {
        let mut road = Road::riding(false);
        road.beside = [true, false];
        road.run(KEEP_S + 2.);
        assert!(road.hold.hold.is_some());
        road.run(KEEP_BESIDE_S - KEEP_S - 1.9);
        assert!(road.hold.hold.is_none());
        let mut road = Road::riding(true);
        road.beside = [false, true];
        road.run(0.01);
        assert!(road.hold.hold.is_none());
    }

    #[test]
    fn it_ends_at_once_when_the_driver_or_the_road_says_so() {
        type End<'a> = (&'a str, &'a dyn Fn(&mut Road), f64);
        let ends: [End<'_>; 6] = [
            ("pushed back", &|r| r.torque = -200., 0.11),
            ("taken back gently", &|r| r.hands = Some(0.2), 0.12),
            ("over the line", &|r| r.hands = Some(-1.6), 0.12),
            (
                "a lane change, a turn or a signal",
                &|r| r.allowed = false,
                0.01,
            ),
            ("a bend", &|r| r.bend = 1. / 150., 1.02),
            ("no lines", &|r| r.prob = 0.1, 1.02),
        ];
        for (why, change, after) in ends {
            for mirror in [false, true] {
                let mut road = Road::riding(mirror);
                road.run(0.5);
                change(&mut road);
                road.run(after);
                assert!(road.hold.hold.is_none(), "{why}");
                // What is left of the force fades in half a second, for the lines that are
                // lost before the end.
                assert_eq!(road.hold.holds(), after < 1., "{why}");
                assert_eq!(road.run(0.6), 0., "{why}");
                assert!(!road.hold.holds(), "{why}");
            }
        }
    }

    #[test]
    fn on_a_yellow_line_it_lasts_as_long_as_the_push() {
        for (mirror, unsafe_line) in [(false, 20), (true, 20), (false, 0), (true, -1)] {
            let mut road = Road::new(mirror);
            road.colour = [10, unsafe_line];
            (road.hands, road.torque) = (Some(0.9), 320.);
            road.run(0.1);
            // On the line the camera gives the next one.
            road.colour = [10, 10];
            road.run(3.);
            assert!(road.hold.hold.is_some());
            road.torque = 0.;
            road.run(0.01);
            assert!(road.hold.hold.is_none());
            // And the other way round: a white line before a yellow one.
            let mut road = Road::riding(mirror);
            road.colour = [10, 20];
            road.run(1.);
            assert!(road.hold.hold.is_some());
        }
    }

    #[test]
    fn the_line_it_has_just_come_over_is_no_place_to_keep() {
        for mirror in [false, true] {
            // Over the right line, which the model loses and then has as the left one.
            let mut road = Road::new(mirror);
            (road.hands, road.torque, road.prob) = (Some(1.2), 320., 0.1);
            road.run(1.);
            (road.hands, road.torque, road.prob) = (Some(-0.9), -320., 0.9);
            road.run(3.9);
            assert!(road.hold.hold.is_none(), "straightened in the new lane");
            road.run(1.);
            assert!(road.hold.hold.is_some(), "still there after that");
        }
    }

    #[test]
    fn it_never_pushes_further_out_or_harder_than_it_may() {
        let mut road = Road::new(false);
        // Deep over the line by hand: held no nearer than REST.
        (road.hands, road.torque) = (Some(1.5), 320.);
        road.run(1.);
        (road.hands, road.torque) = (None, 0.);
        let mut most: f64 = 0.;
        for _ in 0..290 {
            let added = road.step();
            assert!((0. ..=ACCEL_MAX + 1e-9).contains(&added), "{added}");
            most = most.max(added);
        }
        assert!(most > 0.2 && road.y <= 1.7 - REST + 0.1, "{}", road.y);
        // A push in the middle of the lane, or a short one on the line, holds nothing.
        for (y, seconds) in [(0.3, 3.), (0.9, 0.4)] {
            let mut road = Road::new(false);
            (road.hands, road.torque) = (Some(y), 400.);
            assert_eq!(road.run(seconds), 0.);
            assert!(road.hold.hold.is_none());
        }
    }

    #[test]
    fn a_bad_value_holds_nothing() {
        let mut road = Road::riding(false);
        road.torque = f64::NAN;
        assert!(road.run(0.05).is_finite());
        assert!(road.hold.hold.is_none());
    }
}
