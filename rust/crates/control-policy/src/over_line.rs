//! How sure it is that the driver is taking the car over a lane line, and not only onto it.
//!
//! One score for everyone who has to know: the lamp that the Kick lights for a lane change by
//! hand (card) and the lane change that native CD210 is told of (drivingd). Rules on the lines
//! alone cannot tell a change from riding the line past a parked car, or do so too late.
//!
//! Learned on 100 h of the owner's IONIQ 5 PE (August to December 2026, 551 lane changes without
//! lever or signal; 200 doubtful moments of the last month were looked at in the video). Learned
//! on one half of the year, with its threshold from there, and tested on the other, both ways
//! (98 h, 617 changes with those that openpilot finished on our lamp): the lamp is on before
//! the middle of the car is over the line 458 times, with 25 false ones. The rule of every
//! other car, `lane_crossing`, has 318 and 147 on them; its lamp waits 0.4 s (`kick.rs`).
//!
//! Only for that car: the driver's torque and the angle that controls asks for count.
use openpilot_cereal::{
    car_capnp::{car_control, car_state},
    log_capnp::{model_data_v2, radar_state},
};
use std::collections::VecDeque;

mod trees;

/// Points of a laneLine that are read: 0, 3, 12 and 23 m ahead.
pub const POINTS: [u32; 4] = [0, 4, 8, 11];
/// Point of `orientation.z` that is read: 3.9 s ahead.
pub const PATH: u32 = 20;
/// Above this the change is certain enough for the lamp, and for telling the model.
pub const LAMP: f64 = 0.95;
pub const TOLD: f64 = 0.975;
/// Below this the driver has thought better of it.
pub const GONE: f64 = 0.3;
/// Farther from the line than this there is no score.
pub const REACH: f64 = 1.3;

/// Slope at 0 m of the parabola through the four `POINTS`.
const SLOPE: [f64; 4] = [
    -0.127_430_568_759_427_7,
    0.000_949_094_320_011_373_3,
    0.173_811_017_733_328_27,
    -0.047_329_543_293_911_78,
];
const WINDOW: usize = 200;
const MAX_GAP: f64 = 0.3;
const MIN_KPH: f64 = 8.;
const WIDTH: std::ops::Range<f64> = 2. ..5.5;
const FAR: f64 = 150.;
/// Nearer than this the car's camera already gives the colour of the next line.
const CLEAR: f64 = 1.05;
const TINT_S: f64 = 3.;

/// One published model with the car as it was then, at 20 Hz.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Frame {
    pub now: f64,
    /// `laneLines` at `POINTS`, m to the right, and their probabilities.
    pub lines: [[f64; 4]; 4],
    pub probs: [f64; 4],
    /// `orientation.z` at `PATH`, rad to the right.
    pub heading: f64,
    /// `desireState` of a lane change to the left and to the right.
    pub changing: [f64; 2],
    pub speed: f64,
    pub accel: f64,
    /// Degrees and torque to the left. The command is that of carControl, while it steers.
    pub wheel: f64,
    pub command: Option<f64>,
    pub torque: f64,
    /// To the nearest car ahead in the lane on the left and on the right, m. None while the
    /// radar says nothing: that is not an empty road.
    pub beside: Option<[Option<f64>; 2]>,
    /// carState's leftLaneLine and rightLaneLine: tens 1 white 2 yellow 3 blue, units 0 dashed.
    pub colour: [i32; 2],
}

impl Frame {
    /// The last published model and the car as it is now; None where a part is missing.
    /// `radar`: None while radarState is stale or invalid.
    pub fn read(
        now: f64,
        model: model_data_v2::Reader<'_>,
        car: car_state::Reader<'_>,
        control: car_control::Reader<'_>,
        radar: Option<radar_state::Reader<'_>>,
    ) -> Option<Self> {
        let (lane, sure) = (
            model.get_lane_lines().ok()?,
            model.get_lane_line_probs().ok()?,
        );
        let expected = model.get_meta().ok()?.get_desire_state().ok()?;
        if lane.len() < 4 || sure.len() < 4 || expected.len() < 5 {
            return None;
        }
        let (mut lines, mut probs) = ([[0.; 4]; 4], [0.; 4]);
        for k in 0..4 {
            let y = lane.get(k).get_y().ok()?;
            for (value, point) in lines[k as usize].iter_mut().zip(POINTS) {
                *value = f64::from(y.try_get(point)?);
            }
            probs[k as usize] = f64::from(sure.get(k));
        }
        let path = model.get_orientation().ok()?.get_z().ok()?;
        let nearest = |cars: capnp::struct_list::Reader<'_, radar_state::lead_data::Owned>| {
            let beside = cars.iter().filter(|car| car.get_y_rel().abs() < 6.);
            beside
                .map(|car| f64::from(car.get_d_rel()))
                .reduce(f64::min)
        };
        let command = control.get_actuators().ok()?.get_steering_angle_deg();
        Some(Self {
            now,
            lines,
            probs,
            heading: f64::from(path.try_get(PATH)?),
            changing: [expected.get(3).into(), expected.get(4).into()],
            speed: car.get_v_ego().into(),
            accel: car.get_a_ego().into(),
            wheel: car.get_steering_angle_deg().into(),
            command: control.get_lat_active().then_some(command.into()),
            torque: car.get_steering_torque().into(),
            beside: match radar {
                Some(radar) => Some([
                    nearest(radar.get_leads_left().ok()?),
                    nearest(radar.get_leads_right().ok()?),
                ]),
                None => None,
            },
            colour: [
                car.get_left_lane_line().into(),
                car.get_right_lane_line().into(),
            ],
        })
    }
}

#[derive(Clone, Copy)]
struct Past {
    near: [f64; 2],
    prob: [f64; 2],
    /// Of the car from the middle of the lane, m to the left.
    offset: f64,
    /// Across the lane, m/s to the right.
    drift: f64,
    torque: f64,
    /// The wheel ahead of the command, degrees to the left.
    ahead: f64,
}

#[derive(Default)]
pub struct OverLine {
    last: Option<f64>,
    /// The newest first.
    past: VecDeque<Past>,
    colours: [VecDeque<i32>; 2],
    /// Of the lines, as they were before the car came near them.
    pub colour: [i32; 2],
    tint: [Option<f64>; 2],
    /// A line was read yellow or blue in the last 3 s, whatever is kept.
    pub tinted: [bool; 2],
}

impl OverLine {
    /// The probability that the car goes over the left and the right line now; 0 away from it.
    /// While the radar says nothing, the lower one of nobody and of a car right beside: 436 of
    /// 573 changes by hand are still over `LAMP` before the line (462 with it), and a third
    /// fewer frames. Taken for an empty road there would be more than with the radar.
    pub fn update(&mut self, f: &Frame) -> [f64; 2] {
        let near = [-f.lines[1][0], f.lines[2][0]];
        let width = near[0] + near[1];
        let (mut slope, mut weight) = (0., 0.);
        for (k, line) in f.lines.iter().enumerate() {
            let w = (f.probs[k] + 0.03) * if k == 1 || k == 2 { 1. } else { 0.3 };
            slope += w * line.iter().zip(SLOPE).map(|(y, c)| y * c).sum::<f64>();
            weight += w;
        }
        // Lines that run to the right ahead: the car goes to the left.
        let drift = -slope / weight * f.speed;
        let ahead = f.command.map_or(0., |command| f.wheel - command);
        let values = [
            f.now,
            width,
            drift,
            ahead,
            f.torque,
            f.accel,
            f.heading,
            f.changing[0],
            f.changing[1],
        ];
        let next = self
            .last
            .is_some_and(|last| (0. ..=MAX_GAP).contains(&(f.now - last)));
        if !next || values.iter().any(|value| !value.is_finite()) {
            *self = Self::default();
        }
        if values.iter().any(|value| !value.is_finite()) {
            return [0.; 2];
        }
        self.last = Some(f.now);
        self.past.truncate(WINDOW - 1);
        self.past.push_front(Past {
            near,
            prob: [f.probs[1], f.probs[2]],
            offset: (near[1] - near[0]) / 2.,
            drift,
            torque: f.torque,
            ahead,
        });
        self.keep_colours(f.now, near, f.colour);
        let mean = |n: usize, value: fn(&Past) -> f64| {
            let n = n.min(self.past.len());
            self.past.iter().take(n).map(value).sum::<f64>() / n as f64
        };
        let drift = mean(5, |p| p.drift);
        let offset = self.past[0].offset - mean(WINDOW, |p| p.offset);
        let torque = [mean(5, |p| p.torque), mean(10, |p| p.torque)];
        let ahead = mean(10, |p| p.ahead);
        std::array::from_fn(|side| {
            let left = if side == 0 { 1. } else { -1. };
            if near[side] >= REACH || !WIDTH.contains(&width) || f.speed * 3.6 < MIN_KPH {
                return 0.;
            }
            let last = |n: usize| self.past.iter().take(n);
            let nearest = last(40).map(|p| p.near[side]).fold(f64::INFINITY, f64::min);
            let seen = last(60).map(|p| p.prob[side]).fold(0., f64::max);
            let with = |distance: f64| {
                score(&[
                    near[side],
                    nearest,
                    -left * drift,
                    left * offset,
                    self.past[0].prob[side],
                    seen,
                    left * torque[0],
                    left * torque[1],
                    left * ahead,
                    -left * f.heading,
                    f.changing[side],
                    f.speed * 3.6,
                    f.accel,
                    f64::from(u8::from(f.command.is_some())),
                    distance,
                ])
            };
            match f.beside {
                Some(beside) => with(beside[side].map_or(FAR, |distance| distance.min(FAR))),
                None => with(FAR).min(with(0.)),
            }
        })
    }

    /// The colour seen most in the last ten frames clear of the line; of two the later.
    fn keep_colours(&mut self, now: f64, near: [f64; 2], colour: [i32; 2]) {
        for side in 0..2 {
            if near[side] >= CLEAR && matches!(colour[side].div_euclid(10), 2 | 3) {
                self.tint[side] = Some(now);
            }
            self.tinted[side] = self.tint[side].is_some_and(|seen| now - seen < TINT_S);
            if near[side] < CLEAR {
                continue;
            }
            let seen = &mut self.colours[side];
            seen.truncate(9);
            seen.push_front(colour[side]);
            let count = |c: i32| seen.iter().filter(|&&other| other == c).count();
            let known = seen.iter().copied().filter(|&c| c >= 10);
            self.colour[side] = known.rev().max_by_key(|&c| count(c)).unwrap_or(0);
        }
    }
}

fn score(values: &[f64; 15]) -> f64 {
    let sum: f64 = trees::TREES
        .iter()
        .map(|(feature, threshold, leaves)| {
            let node = (0..3).fold(0, |node, _| {
                let above = values[usize::from(feature[node])] as f32 > threshold[node];
                2 * node + 1 + usize::from(above)
            });
            f64::from(leaves[node - 7])
        })
        .sum();
    1. / (1. + (-trees::BASE - sum).exp())
}

#[cfg(test)]
mod tests {
    use super::{Frame, OverLine, GONE, LAMP};

    /// Mirrored for the other side.
    fn mirror(f: &Frame) -> Frame {
        let mut m = *f;
        m.lines = std::array::from_fn(|k| f.lines[3 - k].map(|y| -y));
        m.probs.reverse();
        m.heading = -f.heading;
        m.changing.reverse();
        (m.wheel, m.command, m.torque) = (-f.wheel, f.command.map(|c| -c), -f.torque);
        m.beside.iter_mut().for_each(|beside| beside.reverse());
        m.colour.reverse();
        m
    }

    /// 72 km/h in the middle of a 3.4 m lane for 5 s, then to the left by `rate` m/s until the
    /// left line is `stop` m off. With `pushed` the driver does it, the command and the path
    /// point back to the lane, and the model loses the line: the middle of the recorded changes.
    fn drive(rate: f64, stop: f64, pushed: bool, mirrored: bool) -> Vec<f64> {
        let mut observer = OverLine::default();
        let (mut out, mut near) = (Vec::new(), 1.7);
        for k in 0..220 {
            let moving = k >= 100 && near > stop;
            near -= if moving { rate * 0.05 } else { 0. };
            let slope = if moving { rate / 20. } else { 0. };
            let line = |y: f64| [0., 3., 12., 23.].map(|x| y + slope * x);
            let pushing = pushed && k >= 90 && moving;
            let f = Frame {
                now: f64::from(k) * 0.05,
                lines: [
                    line(-near - 3.4),
                    line(-near),
                    line(3.4 - near),
                    line(6.8 - near),
                ],
                probs: [0.5, if near < 1.2 { 0.06 } else { 0.95 }, 0.9, 0.5],
                heading: if moving { 0.03 } else { 0. },
                changing: [if pushing { 0.003 } else { 0. }, 0.],
                speed: 20.,
                command: Some(if pushing { -5. } else { 0. }),
                wheel: if pushing { 2. } else { 0. },
                torque: if pushing { 350. } else { 0. },
                colour: [10; 2],
                beside: Some([None; 2]),
                ..Frame::default()
            };
            let side = usize::from(mirrored);
            let score = observer.update(&if mirrored { mirror(&f) } else { f });
            assert!(score[1 - side] < 0.5, "the other line");
            out.push(score[side]);
        }
        out
    }

    #[test]
    fn a_change_is_certain_before_the_line_and_a_touch_is_over_when_it_stops() {
        for mirrored in [false, true] {
            // Over the line at 100 + 1.7 / 0.04 = 142.
            let over = drive(0.8, 0.1, true, mirrored);
            let first = over.iter().position(|&score| score > LAMP).unwrap();
            assert!((110..125).contains(&first), "{first}");
            assert!(over[first..140].iter().all(|&score| score > LAMP));
            // Onto the line, 0.95 m off at 150, and along it.
            let touch = drive(0.3, 0.95, true, mirrored);
            assert!(touch[160..].iter().all(|&score| score < GONE));
            // Up to the line, 0.65 m off at 127, and the hands go off.
            let given_up = drive(0.8, 0.65, true, mirrored);
            assert!(given_up[125] > LAMP && given_up[130..].iter().all(|&score| score < GONE));
            // The car drifts there by itself.
            let drift = drive(0.3, 0.95, false, mirrored);
            assert!(drift.iter().all(|&score| score < LAMP));
            let still = drive(0., 0., false, mirrored);
            assert!(still.iter().all(|&score| score == 0.));
        }
    }

    #[test]
    fn a_line_keeps_the_colour_it_had_before_the_car_was_on_it() {
        let mut observer = OverLine::default();
        let mut now = 0.;
        let mut step = |near: f64, colour: i32| {
            now += 0.05;
            observer.update(&Frame {
                now,
                lines: [
                    [-near - 3.4; 4],
                    [-near; 4],
                    [3.4 - near; 4],
                    [6.8 - near; 4],
                ],
                colour: [colour, 11],
                speed: 20.,
                ..Frame::default()
            });
            (observer.colour[0], observer.tinted[0])
        };
        assert_eq!((0..6).map(|_| step(1.5, 10)).last(), Some((10, false)));
        assert_eq!(step(1.4, 0), (10, false), "one frame without");
        // The next line is yellow, and the camera says so before the car is over this one.
        assert!((0..20).all(|_| step(0.7, 21) == (10, false)));
        assert_eq!((0..11).map(|_| step(1.6, 21)).last(), Some((21, true)));
        // White again, but one frame of blue among it counts for 3 s, also on the line.
        assert_eq!((0..100).map(|_| step(1.6, 11)).last(), Some((11, false)));
        assert_eq!(step(1.6, 34), (11, true));
        assert!((0..59).all(|_| step(0.9, 11) == (11, true)));
        assert_eq!((0..2).map(|_| step(0.9, 11)).last(), Some((11, false)));
    }

    #[test]
    fn no_radar_is_not_an_empty_road() {
        let frame = |k: u32, beside| Frame {
            now: f64::from(k) * 0.05,
            lines: [[-4.4; 4], [-1.; 4], [2.4; 4], [5.8; 4]],
            speed: 20.,
            torque: 300.,
            colour: [10; 2],
            beside,
            ..Frame::default()
        };
        let mut lines: [OverLine; 4] = std::array::from_fn(|_| OverLine::default());
        for k in 0..30 {
            let lost = (10..20).contains(&k);
            let known = [None, Some(0.)].map(|distance| Some([distance; 2]));
            let [nobody, car, unknown, gap] = &mut lines;
            let nobody = nobody.update(&frame(k, known[0]))[0];
            let car = car.update(&frame(k, known[1]))[0];
            let unknown = unknown.update(&frame(k, None))[0];
            let gap = gap.update(&frame(k, if lost { None } else { known[0] }))[0];
            assert!(car > 0. && car != nobody);
            assert_eq!(unknown, car.min(nobody));
            assert_eq!(gap, if lost { unknown } else { nobody }, "{k}");
        }
    }

    #[test]
    fn a_gap_or_a_bad_value_starts_over() {
        let good = Frame {
            now: 1.,
            lines: [[-4.4; 4], [-1.; 4], [2.4; 4], [5.8; 4]],
            speed: 20.,
            beside: Some([None; 2]),
            ..Frame::default()
        };
        let mut observer = OverLine::default();
        let first = observer.update(&good)[0];
        assert!(first > 0.);
        observer.update(&Frame {
            now: 1.05,
            torque: 900.,
            ..good
        });
        assert_ne!(observer.update(&Frame { now: 1.1, ..good })[0], first);
        assert_eq!(
            observer.update(&Frame { now: 9., ..good })[0],
            first,
            "a gap"
        );
        let bad = Frame {
            now: 9.05,
            torque: f64::NAN,
            ..good
        };
        assert_eq!(observer.update(&bad), [0.; 2]);
        assert_eq!(observer.update(&Frame { now: 9.1, ..good })[0], first);
    }
}
