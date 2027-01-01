//! Turn intent from a latched physical lever, decided once per latch.
//!
//! A detector beside `DesireHelper`: rules.py `timed` of
//! 06_dev/turn_intent_replay_20261218, stepped once per published model frame
//! (20 Hz). It reads that frame, the lane-change state and desire published
//! with it and the validated lever, and returns a candidate or the reason it
//! holds. drivingd hands a candidate to `DesireHelper`, whose next update makes
//! the latch the forced turn of `lever::LeverForcedTurn` when LeverTurnIntent
//! is on and the gesture's own gates allow it, or drops it (`Take`).
//!
//! On the left a learned score decides instead where drivingd has one (`Left`).
use crate::{helper::Gates, types::State};
use std::{collections::VecDeque, ops::RangeInclusive};

/// carState and carControl older than this count as missing.
pub const CAR_MAX_AGE_S: f64 = 0.06;
/// A validated 0x3C1 lever frame older than this counts as missing.
pub const LEVER_MAX_AGE_S: f64 = 0.32;
/// A longer model gap clears the speed history, the stable timer and the
/// latch; a candidate is taken only by an update within it.
pub const GAP_S: f64 = 0.15;
const WINDOW_S: f64 = 0.3;
const WINDOW_MIN: usize = 5;
const HOLD_S: f64 = 0.5;
const STABLE_S: f64 = 0.4;
const MIN_KPH: f64 = 8.;
const MAX_KPH: f64 = 35.;
const NEAR_M: f64 = 1.15;
const OUTER_MAX: f64 = 0.3;
const ROOM_M: f64 = 3.5;
const STEER_DEG: f64 = 25.;
const TURNED_DEG: f64 = 40.;

/// `Left::score` this high for `SURE_RUNS` frames asks. Over 100 h, with every
/// drive scored by a model that had not seen it: 133 of 174 left turns in time
/// and 1 wrong request in 1349 lever uses. The rules, which the right lever
/// keeps: 97 and 30 (06_dev/fp_first_20261225/turns).
const SURE: f64 = 0.7;
const SURE_RUNS: u32 = 6;
/// Below `BENT_ONLY_KPH` only once the model's plan or the wheel goes left: slow,
/// the model follows a wrong request most readily, and a right one that comes
/// late still turns the car (`turn_memory` enters it old). Up to 25 instead of
/// 15 km/h spares 36 of 163 wrong requests for 1 of 134 turns in time.
const BENT_PLAN_DEG: f64 = 8.;
const BENT_WHEEL_DEG: f64 = 6.;
const BENT_ONLY_KPH: f64 = 25.;
const SCORED_KPH: RangeInclusive<f64> = 3.0..=50.;
/// A left lane change that has run longer goes on: until then the car has moved
/// 0.1 m (median of 634). Above 30 km/h a lever latched in the turning lane
/// starts one at once, across the centre line.
const JUST_BEGUN_S: f64 = 1.;
const SCORED_STEER_DEG: f64 = 60.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Car {
    pub can_valid: bool,
    /// gearShifter == drive.
    pub drive: bool,
    pub trailer: bool,
    pub v_ego: f64,
    /// Left positive.
    pub steering_angle_deg: f64,
    /// carState.blinkerLever: 0 released, 1 one-touch, 2 latched.
    pub blinker_lever: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Control {
    /// The carControl event's valid flag.
    pub valid: bool,
    pub lat_active: bool,
}

/// The CRC-checked 0x3C1 lever: `direction` 1 left, 2 right, 3 both;
/// `position` 0 released, 1 one-touch, 2 latched.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lever {
    pub direction: u8,
    pub position: u8,
}

/// One published model frame and what arrived before it. A missing or stale
/// input is `None` or NaN, never 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// modelV2 publication, monotonic seconds.
    pub t: f64,
    pub model_valid: bool,
    /// Answered by the internal model, not by an external one.
    pub native: bool,
    /// Lane-change state and desire published with this frame.
    pub phase: State,
    pub desire: u8,
    /// laneLines[1].y[0] and laneLines[2].y[0], metres, right positive.
    pub lines: [f64; 2],
    /// roadEdges[0].y[0] and roadEdges[1].y[0].
    pub edges: [f64; 2],
    /// laneLineProbs[0] and laneLineProbs[3].
    pub outer_probs: [f64; 2],
    /// meta.desireState[1] (turn left) and [2] (turn right).
    pub turn_probs: [f64; 2],
    /// orientation.z[16]: heading 2.5 s ahead, radians, right positive.
    pub heading: f64,
    /// carState within CAR_MAX_AGE_S.
    pub car: Option<Car>,
    /// carControl within CAR_MAX_AGE_S.
    pub control: Option<Control>,
    /// The lever within LEVER_MAX_AGE_S.
    pub lever: Option<Lever>,
}

/// The left side of the same model frame, on a car and model with a score.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Left {
    /// The chance that the car turns left within 60 m; NaN when an input is missing.
    pub score: f64,
    /// The model's heading 3.9 s ahead, degrees, left positive.
    pub plan_deg: f64,
    /// A lane lies there: its line is in sight and not yellow, or the
    /// blind-spot warning shows a car in it.
    pub lane: bool,
    /// A car is beside or closing in there, as for a lane change.
    pub beside: bool,
}

/// Why a latch holds, by rules.py's trace names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Emitted,
    Inactive,
    Past40,
    LaneOrRecovery,
    Steering,
    Hold,
    Speed,
    Outer,
    Near,
    WaitForBendOrDecel,
    RoadOrAcceleration,
    Stabilizing,
    /// `Left`: the score is too low or missing.
    Unsure,
    /// `Left`: the turn would cross a lane with a car in it.
    CarBeside,
}

impl Status {
    pub fn name(self) -> &'static str {
        match self {
            Self::Emitted => "emitted",
            Self::Inactive => "inactive",
            Self::Past40 => "past40",
            Self::LaneOrRecovery => "laneOrRecovery",
            Self::Steering => "steering",
            Self::Hold => "hold",
            Self::Speed => "speed",
            Self::Outer => "outer",
            Self::Near => "near",
            Self::WaitForBendOrDecel => "waitForBendOrDecel",
            Self::RoadOrAcceleration => "roadOrAcceleration",
            Self::Stabilizing => "stabilizing",
            Self::Unsure => "unsure",
            Self::CarBeside => "carBeside",
        }
    }
}

/// What the DesireHelper update after a candidate did with it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Take {
    /// The latch became the forced turn, as after the one-touch gesture.
    Applied,
    /// LeverTurnIntent is off.
    SettingOff,
    /// Released, reversed or unverified lever, not the driver's lamp, or no
    /// update within GAP_S.
    LatchEnded,
    /// A lane change already runs, on the left only one to the right (the detector
    /// itself lets one to the left go on), so the gesture gives no turn now; the
    /// candidate is dropped, never kept for a later Off.
    LaneChange,
    Blocked,
    NotVehicleReady,
    NotTurnAllowed,
    /// BlinkerLatchedTurn is 0 or the car is faster than it.
    LatchedTurnSpeed,
    /// The left blind-spot warning came on after the score: it asks again.
    CarBeside,
}

impl Take {
    /// The first rule that refuses a candidate, in this order, else Applied.
    pub fn decide(
        setting: bool,
        latched: bool,
        lane_change_off: bool,
        gates: Gates,
        lever_turn: bool,
    ) -> Self {
        if !setting {
            Self::SettingOff
        } else if !latched {
            Self::LatchEnded
        } else if !lane_change_off {
            Self::LaneChange
        } else if gates.blocked {
            Self::Blocked
        } else if !gates.vehicle_ready {
            Self::NotVehicleReady
        } else if !gates.turn_allowed {
            Self::NotTurnAllowed
        } else if !lever_turn {
            Self::LatchedTurnSpeed
        } else {
            Self::Applied
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Applied => "applied",
            Self::SettingOff => "settingOff",
            Self::LatchEnded => "latchEnded",
            Self::LaneChange => "laneChange",
            Self::Blocked => "blocked",
            Self::NotVehicleReady => "notVehicleReady",
            Self::NotTurnAllowed => "notTurnAllowed",
            Self::LatchedTurnSpeed => "latchedTurnSpeed",
            Self::CarBeside => "carBeside",
        }
    }
}

/// A frame with a latched lever.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    pub status: Status,
    /// This frame is the latch's one candidate.
    pub candidate: bool,
    /// 1 left, 2 right.
    pub direction: u8,
    /// Latch start and its age, seconds.
    pub start: f64,
    pub hold: f64,
    /// rules.py `long`: branch B (a lane change seen, latched above 40 km/h
    /// or held 4 s), else branch A.
    pub long: bool,
    /// km/h, and its change over about 1 s.
    pub speed: f64,
    pub delta: f64,
    /// Steering toward the lever side, degrees.
    pub angle: f64,
    /// 0.3 s medians on the lever side.
    pub near: f64,
    pub room: f64,
    pub outer: f64,
    pub yaw: f64,
    pub prob: f64,
}

#[derive(Debug, Default)]
pub struct TurnIntent {
    /// Set before `update`, which takes it.
    pub left: Option<Left>,
    previous: Option<f64>,
    /// Last frame that was inactive, invalid, in a lane change or with a desire.
    clear: f64,
    /// First frame of the lane change that runs.
    changing: Option<f64>,
    speeds: VecDeque<(f64, f64)>,
    latch: Option<Latch>,
}

#[derive(Debug)]
struct Latch {
    direction: u8,
    start: f64,
    start_speed: f64,
    turned: bool,
    lane: bool,
    count: u32,
    emitted: bool,
    window: VecDeque<(f64, [f64; 5])>,
}

impl TurnIntent {
    /// Steps one published model frame; `None` while no lever is latched.
    pub fn update(&mut self, f: &Frame) -> Option<Step> {
        let now = f.t;
        let left = self.left.take();
        if self.previous.is_none_or(|previous| now - previous > GAP_S) {
            self.speeds.clear();
            self.clear = now;
            self.latch = None;
        }
        // The same frame again, or an older one, confirms nothing.
        let newer = self.previous.is_none_or(|previous| now > previous);
        self.previous = Some(now);
        let good = f.model_valid
            && f.native
            && f.car
                .is_some_and(|car| car.can_valid && car.drive && !car.trailer)
            && f.control.is_some_and(|control| control.valid);
        // Lamps, one-touch afterglow and Kick lamps never latch: only the lever.
        let direction = match (f.car, f.lever) {
            (Some(car), Some(lever))
                if good
                    && matches!(lever.direction, 1 | 2)
                    && lever.position == 2
                    && car.blinker_lever == 2 =>
            {
                lever.direction
            }
            _ => 0,
        };
        let speed = f.car.map_or(f64::NAN, |car| 3.6 * car.v_ego);
        self.speeds.push_back((now, speed));
        while self.speeds.get(1).is_some_and(|&(t, _)| t <= now - 1.) {
            self.speeds.pop_front();
        }
        let delta = speed - self.speeds.front().map_or(f64::NAN, |&(_, v)| v);
        let active = f.control.is_some_and(|control| control.lat_active);
        if f.phase != State::Off || f.desire != 0 || !active || !good {
            self.clear = now;
        }
        self.changing = matches!(f.phase, State::Starting | State::Finishing)
            .then(|| self.changing.unwrap_or(now));
        if self.latch.as_ref().map_or(0, |latch| latch.direction) != direction {
            self.latch = (direction != 0).then(|| Latch {
                direction,
                start: now,
                start_speed: speed,
                turned: false,
                lane: false,
                count: 0,
                emitted: false,
                window: VecDeque::new(),
            });
        }
        let car = f.car?;
        let latch = self.latch.as_mut()?;
        let left = left.filter(|_| direction == 1);
        let side = if direction == 2 { 1. } else { -1. };
        let angle = -side * car.steering_angle_deg;
        latch.turned |= angle >= TURNED_DEG;
        let hold = now - latch.start;
        let (near, room, outer, prob) = if direction == 2 {
            (
                f.lines[1],
                f.edges[1] - f.lines[1],
                f.outer_probs[1],
                f.turn_probs[1],
            )
        } else {
            (
                -f.lines[0],
                f.lines[0] - f.edges[0],
                f.outer_probs[0],
                f.turn_probs[0],
            )
        };
        // np.degrees' own constant, so a threshold compares the same bits.
        let yaw = f.heading * (180. / std::f64::consts::PI) * side;
        latch
            .window
            .push_back((now, [near, room, outer, yaw, prob]));
        while latch
            .window
            .front()
            .is_some_and(|&(t, _)| t < now - WINDOW_S)
        {
            latch.window.pop_front();
        }
        let [near, room, outer, yaw, prob] =
            std::array::from_fn(|i| median(latch.window.iter().map(|(_, values)| values[i])));
        latch.lane |= matches!(f.phase, State::Starting | State::Finishing)
            || matches!(f.desire, 3 | 4)
            || near < 0.85;
        let long = latch.lane || latch.start_speed > 40. || hold >= 4.;
        let stable = now - self.clear;
        let samples = latch.window.len() >= WINDOW_MIN;
        let speed_ok = (MIN_KPH..=MAX_KPH).contains(&speed);
        let base = active
            && f.phase == State::Off
            && f.desire == 0
            && !latch.turned
            && angle.abs() < STEER_DEG
            && stable >= STABLE_S
            && hold >= HOLD_S
            && speed_ok
            && outer < OUTER_MAX
            && near >= NEAR_M
            && samples;
        let room_ok = (0. ..=ROOM_M).contains(&room);
        // A: a road opens beside the lane or the path bends, not while pulling away slowly.
        let direct = (room_ok || (yaw >= 4. && prob >= 0.01)) && (delta < 3. || speed >= 15.);
        // B: after a lane change, a fast start or a long hold, the bend or the slowing for it.
        let slow_approach = speed <= 22. && delta <= -1.5 && stable >= 1.2 && angle.abs() <= 15.;
        let staged = room_ok && (yaw >= 12. || slow_approach);
        let scored = left.map(|left| {
            if !SCORED_KPH.contains(&speed) {
                Status::Speed
            } else if angle.is_nan() || angle.abs() >= SCORED_STEER_DEG {
                Status::Steering
            } else if latch.turned {
                // The score stays high while the wheel unwinds out of the turn.
                Status::Past40
            } else if self.changing.is_some_and(|t| now - t > JUST_BEGUN_S) {
                Status::LaneOrRecovery
            } else if left.beside && (left.lane || f.phase != State::Off) {
                Status::CarBeside
            } else if left.score >= SURE {
                Status::Stabilizing
            } else {
                Status::Unsure
            }
        });
        let holds = match scored {
            Some(status) => active && status == Status::Stabilizing,
            None => base && if long { staged } else { direct },
        };
        latch.count = if holds && newer {
            latch.count.saturating_add(1)
        } else {
            0
        };
        let bent = |left: Left| left.plan_deg >= BENT_PLAN_DEG || angle >= BENT_WHEEL_DEG;
        let needed = match left {
            Some(left) if !bent(left) && speed < BENT_ONLY_KPH => u32::MAX,
            Some(_) => SURE_RUNS,
            None if long => 5,
            None => 3,
        };
        // Scored, it is asked again until `DesireHelper` has taken it: at the
        // start of a latch the lamp may still be dark. And once it has let go of it.
        if left.is_some() {
            latch.emitted = f.desire == 1;
        }
        let candidate = !latch.emitted && latch.count >= needed;
        latch.emitted |= candidate && left.is_none();
        let status = if latch.emitted {
            Status::Emitted
        } else if !active {
            Status::Inactive
        } else if let Some(status) = scored {
            status
        } else if latch.turned {
            Status::Past40
        } else if stable < STABLE_S {
            Status::LaneOrRecovery
        } else if angle.abs() >= STEER_DEG {
            Status::Steering
        } else if hold < HOLD_S || !samples {
            Status::Hold
        } else if !speed_ok {
            Status::Speed
        } else if outer >= OUTER_MAX {
            Status::Outer
        } else if near < NEAR_M {
            Status::Near
        } else if long && !staged {
            Status::WaitForBendOrDecel
        } else if !long && !direct {
            Status::RoadOrAcceleration
        } else {
            Status::Stabilizing
        };
        Some(Step {
            status,
            candidate,
            direction,
            start: latch.start,
            hold,
            long,
            speed,
            delta,
            angle,
            near,
            room,
            outer,
            yaw,
            prob,
        })
    }
}

/// numpy's median, except that any non-finite sample makes it NaN.
pub fn median(values: impl Iterator<Item = f64>) -> f64 {
    let mut values: Vec<f64> = values.collect();
    if values.iter().any(|value| !value.is_finite()) {
        return f64::NAN;
    }
    values.sort_by(f64::total_cmp);
    let n = values.len();
    match n {
        0 => f64::NAN,
        _ if n % 2 == 1 => values[n / 2],
        _ => (values[n / 2 - 1] + values[n / 2]) / 2.,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{helper::DesireHelper, types::Input};

    fn t(i: usize) -> f64 {
        1000. + i as f64 * 0.05
    }

    /// A valid right latch at 20 km/h with a road 1.4 m beyond the right line.
    fn frame(i: usize) -> Frame {
        Frame {
            t: t(i),
            model_valid: true,
            native: true,
            phase: State::Off,
            desire: 0,
            lines: [-1.6, 1.6],
            edges: [-5.2, 3.0],
            outer_probs: [0.05, 0.05],
            turn_probs: [0., 0.],
            heading: 0.,
            car: Some(Car {
                can_valid: true,
                drive: true,
                trailer: false,
                v_ego: 20. / 3.6,
                steering_angle_deg: 0.,
                blinker_lever: 2,
            }),
            control: Some(Control {
                valid: true,
                lat_active: true,
            }),
            lever: Some(Lever {
                direction: 2,
                position: 2,
            }),
        }
    }

    fn with_speed(mut f: Frame, kph: f64) -> Frame {
        if let Some(car) = f.car.as_mut() {
            car.v_ego = kph / 3.6;
        }
        f
    }

    fn steps(frames: impl IntoIterator<Item = Frame>) -> Vec<Option<Step>> {
        let mut detector = TurnIntent::default();
        frames.into_iter().map(|f| detector.update(&f)).collect()
    }

    fn candidates(frames: impl IntoIterator<Item = Frame>) -> Vec<usize> {
        let steps = steps(frames);
        (0..steps.len())
            .filter(|&i| steps[i].is_some_and(|step| step.candidate))
            .collect()
    }

    /// The first frame of a latch started at frame `start` that is 0.5 s old.
    fn held(start: usize) -> usize {
        (start..).find(|&i| t(i) - t(start) >= HOLD_S).unwrap()
    }

    #[test]
    fn a_direct_turn_is_decided_on_the_third_frame_and_only_once() {
        let steps = steps((0..60).map(frame));
        let decided = held(0) + 2;
        for (i, step) in steps.iter().enumerate() {
            let step = step.unwrap();
            assert_eq!(step.candidate, i == decided, "{i}");
            assert!(!step.long);
        }
        assert_eq!(steps[decided - 1].unwrap().status, Status::Stabilizing);
        assert_eq!(steps[59].unwrap().status, Status::Emitted);
    }

    #[test]
    fn a_staged_turn_needs_five_frames() {
        // Latched at 45 km/h: branch B, on the bend.
        let bend = |i| {
            let mut f = with_speed(frame(i), if i == 0 { 45. } else { 30. });
            f.heading = 13_f64.to_radians();
            f
        };
        assert_eq!(candidates((0..60).map(bend)), [held(0) + 4]);
        // The same latch without the bend, slowing below 22 km/h.
        let kph = |i: usize| if i == 0 { 45. } else { 30. - 0.3 * i as f64 };
        let slowing = (0..60).map(|i| with_speed(frame(i), kph(i)));
        let first = (0..)
            .find(|&i| 3.6 * (kph(i) / 3.6) <= 22. && t(i) - t(0) >= 1.2)
            .unwrap();
        assert_eq!(candidates(slowing), [first + 4]);
    }

    #[test]
    fn a_broken_condition_restarts_the_count() {
        let decided = held(0) + 2;
        let frames = (0..60).map(|i| {
            if i == decided - 1 {
                with_speed(frame(i), 40.)
            } else {
                frame(i)
            }
        });
        assert_eq!(candidates(frames), [decided + 2]);
    }

    #[test]
    fn a_stop_is_re_evaluated_without_repeating() {
        let frames = (0..200).map(|i| {
            let moving = (61..64).contains(&i) || (100..140).contains(&i) || i == 0;
            let mut f = with_speed(frame(i), if moving { 20. } else { 0. });
            if (20..=40).contains(&i) {
                f.control = Some(Control {
                    valid: true,
                    lat_active: false,
                });
            }
            f
        });
        let steps = steps(frames);
        assert_eq!(steps[30].unwrap().status, Status::Inactive);
        assert_eq!(steps[50].unwrap().status, Status::Speed);
        let decided: Vec<usize> = (0..200).filter(|&i| steps[i].unwrap().candidate).collect();
        assert_eq!(decided, [63]);
    }

    #[test]
    fn forty_degrees_toward_the_lever_blocks_the_rest_of_the_latch() {
        let frames = (0..80).map(|i| {
            let mut f = frame(i);
            if let Some(car) = f.car.as_mut() {
                car.steering_angle_deg = if i == 3 { -45. } else { 0. };
                if i == 40 {
                    car.blinker_lever = 0;
                }
            }
            f
        });
        let steps = steps(frames);
        assert_eq!(steps[30].unwrap().status, Status::Past40);
        // A new latch after the release may decide again.
        assert_eq!(
            (0..80)
                .filter(|&i| steps[i].is_some_and(|s| s.candidate))
                .collect::<Vec<_>>(),
            [held(41) + 2]
        );
    }

    #[test]
    fn a_model_gap_restarts_the_latch() {
        let decided = held(0) + 2;
        let time = |i| if i >= decided { t(i) + 0.2 } else { t(i) };
        let frames = (0..60).map(|i| Frame {
            t: time(i),
            ..frame(i)
        });
        let steps = steps(frames);
        assert_eq!(steps[decided].unwrap().start, time(decided));
        let restart = (decided..)
            .find(|&i| time(i) - time(decided) >= HOLD_S)
            .unwrap();
        assert_eq!(
            (0..60)
                .filter(|&i| steps[i].unwrap().candidate)
                .collect::<Vec<_>>(),
            [restart + 2]
        );
    }

    #[test]
    fn a_stale_ambiguous_or_one_touch_lever_does_not_latch() {
        let decided = held(0) + 2;
        for broken in [
            None,
            Some(Lever {
                direction: 3,
                position: 2,
            }),
            Some(Lever {
                direction: 2,
                position: 1,
            }),
        ] {
            let frames = (0..60).map(|i| {
                let mut f = frame(i);
                if i == decided - 1 {
                    f.lever = broken;
                }
                f
            });
            let steps = steps(frames);
            assert!(steps[decided - 1].is_none(), "{broken:?}");
            assert_eq!(steps[decided].unwrap().start, t(decided));
        }
        // One-touch first: the latch counts from the latched detent.
        let frames = (0..60).map(|i| {
            let mut f = frame(i);
            if i < 6 {
                f.lever = Some(Lever {
                    direction: 2,
                    position: 1,
                });
                f.car.as_mut().unwrap().blinker_lever = 1;
            }
            f
        });
        assert_eq!(candidates(frames), [held(6) + 2]);
    }

    #[test]
    fn a_missing_value_is_never_a_candidate() {
        // Room beyond 3.5 m: only the bend and the model's turn desire decide.
        let road = |i| {
            let mut f = frame(i);
            f.edges[1] = 9.;
            f.heading = 0.1;
            f.turn_probs[1] = 0.02;
            f
        };
        assert_eq!(candidates((0..60).map(road)), [held(0) + 2]);
        for variant in 0..4 {
            let frames = (0..60).map(|i| {
                let mut f = road(i);
                match variant {
                    0 => f.heading = f64::NAN,
                    1 => f.lines[1] = f64::NAN,
                    2 => f.outer_probs[1] = f64::INFINITY,
                    _ => f.car.as_mut().unwrap().v_ego = f64::NAN,
                }
                f
            });
            assert!(candidates(frames).is_empty(), "{variant}");
        }
    }

    /// `Left` on a road without a lane there, the turn likely and in the plan.
    const TURN: Left = Left {
        score: 0.9,
        plan_deg: 9.,
        lane: false,
        beside: false,
    };

    fn scored(n: usize, at: impl Fn(usize) -> (Frame, Left)) -> Vec<Option<Step>> {
        let mut detector = TurnIntent::default();
        (0..n)
            .map(|i| {
                let (mut f, left) = at(i);
                f.lever.as_mut().unwrap().direction = 1;
                detector.left = Some(left);
                detector.update(&f)
            })
            .collect()
    }

    /// The first frame that asks, and why the last one holds.
    fn first(n: usize, at: impl Fn(usize) -> (Frame, Left)) -> (Option<usize>, Status) {
        let steps = scored(n, at);
        (
            steps.iter().position(|s| s.is_some_and(|s| s.candidate)),
            steps[n - 1].unwrap().status,
        )
    }

    #[test]
    fn a_score_alone_decides_on_the_left() {
        // Nothing the rules look at: 45 km/h, no road edge near.
        let at = |score| move |i| (with_speed(frame(i), 45.), Left { score, ..TURN });
        assert_eq!(first(20, at(0.9)).0, Some(5));
        assert_eq!(first(20, at(0.69)), (None, Status::Unsure));
        assert_eq!(first(20, at(f64::NAN)), (None, Status::Unsure));
        // One frame below starts it over.
        let dip = |i| {
            let score = if i == 4 { 0.6 } else { 0.9 };
            (frame(i), Left { score, ..TURN })
        };
        assert_eq!(first(20, dip).0, Some(10));
        // Asked again until the desire says that it was taken, and once it is gone.
        let asked = scored(20, |i| {
            let desire = u8::from((8..15).contains(&i));
            (Frame { desire, ..frame(i) }, TURN)
        });
        let asked: Vec<bool> = asked.iter().map(|s| s.unwrap().candidate).collect();
        assert!((0..20).all(|i| asked[i] == (i >= 5 && !(8..15).contains(&i))));
        // The right lever does not look at it.
        let mut detector = TurnIntent::default();
        let right = (0..20).position(|i| {
            detector.left = Some(TURN);
            detector.update(&frame(i)).unwrap().candidate
        });
        assert_eq!(right, Some(held(0) + 2));
    }

    #[test]
    fn slow_it_waits_until_the_plan_or_the_wheel_goes_left() {
        let at = |kph: f64, i: usize, plan: f64, wheel: f64| {
            let mut f = with_speed(frame(i), kph);
            f.car.as_mut().unwrap().steering_angle_deg = if i < 30 { 0. } else { wheel };
            let plan_deg = if i < 30 { 0. } else { plan };
            (f, Left { plan_deg, ..TURN })
        };
        for kph in [10., 24.] {
            let slow = |i, plan, wheel| at(kph, i, plan, wheel);
            assert_eq!(first(40, |i| slow(i, 7., 5.)), (None, Status::Stabilizing));
            assert_eq!(first(40, |i| slow(i, 9., 0.)).0, Some(30));
            assert_eq!(first(40, |i| slow(i, 0., 7.)).0, Some(30));
            assert_eq!(first(40, |i| slow(i, 0., -30.)).0, None, "to the right");
        }
        assert_eq!(first(40, |i| at(26., i, 0., 0.)).0, Some(5));
        // At any speed it still waits its six frames then.
        let bent = |i| {
            let left = Left {
                plan_deg: 9.,
                ..TURN
            };
            (with_speed(frame(i), 30.), left)
        };
        assert_eq!(first(20, bent).0, Some(5));
    }

    #[test]
    fn it_does_not_ask_as_the_turn_ends() {
        // Sure only from frame 10 on, the wheel still at 20 deg to the left.
        let at = |peak: f64| {
            move |i| {
                let mut f = frame(i);
                f.car.as_mut().unwrap().steering_angle_deg = if i == 3 { peak } else { 20. };
                let score = if i < 10 { 0. } else { 0.9 };
                (f, Left { score, ..TURN })
            }
        };
        assert_eq!(first(40, at(39.)).0, Some(15));
        assert_eq!(first(40, at(40.)), (None, Status::Past40));
    }

    #[test]
    fn it_never_crosses_a_lane_with_a_car_in_it() {
        for (lane, phase, holds) in [
            (true, State::Off, true),
            (false, State::PreLaneChange, true),
            (false, State::Starting, true),
            (false, State::Off, false),
        ] {
            // The car is gone after frame `gone`.
            let at = |gone: usize| {
                move |i| {
                    let left = Left {
                        lane,
                        beside: i <= gone,
                        ..TURN
                    };
                    (Frame { phase, ..frame(i) }, left)
                }
            };
            let expected = if holds {
                (None, Status::CarBeside)
            } else {
                (Some(5), Status::Stabilizing)
            };
            assert_eq!(first(20, at(99)), expected, "{lane} {phase:?}");
            assert_eq!(first(40, at(10)).0, Some(if holds { 16 } else { 5 }));
        }
    }

    #[test]
    fn a_lane_change_gives_way_only_while_it_waits_or_has_just_begun() {
        // It waits to frame 9, runs to frame 109 and waits again.
        let at = |sure: usize| {
            move |i| {
                let phase = match i {
                    0..10 | 110.. => State::PreLaneChange,
                    10..90 => State::Starting,
                    _ => State::Finishing,
                };
                let score = if i < sure { 0. } else { 0.9 };
                (Frame { phase, ..frame(i) }, Left { score, ..TURN })
            }
        };
        assert_eq!(first(60, at(0)).0, Some(5));
        assert_eq!(first(60, at(20)).0, Some(25));
        assert_eq!(first(60, at(30)), (None, Status::LaneOrRecovery));
        assert_eq!(first(130, at(30)).0, Some(115));
    }

    #[test]
    fn a_score_asks_only_where_the_car_steers_and_can_still_turn() {
        type Change = fn(&mut Frame);
        let cases: [(Change, Status); 5] = [
            (
                |f| f.control.as_mut().unwrap().lat_active = false,
                Status::Inactive,
            ),
            (|f| f.car.as_mut().unwrap().v_ego = 51. / 3.6, Status::Speed),
            (|f| f.car.as_mut().unwrap().v_ego = 2. / 3.6, Status::Speed),
            (|f| f.car.as_mut().unwrap().v_ego = f64::NAN, Status::Speed),
            (
                |f| f.car.as_mut().unwrap().steering_angle_deg = 61.,
                Status::Steering,
            ),
        ];
        for (change, status) in cases {
            let at = |i| {
                let mut f = frame(i);
                change(&mut f);
                (f, TURN)
            };
            assert_eq!(first(20, at), (None, status));
        }
    }

    #[test]
    fn only_new_frames_with_a_known_wheel_confirm() {
        // Frames 3 on have the time of frame 3, run backwards or miss the wheel;
        // from frame 12 on all is well again.
        let at = |case: usize| {
            move |i: usize| {
                let mut f = frame(i);
                match case {
                    _ if !(3..12).contains(&i) => {}
                    0 => f.t = t(3),
                    1 => f.t = t(3) - (i - 3) as f64 * 0.001,
                    _ => f.car.as_mut().unwrap().steering_angle_deg = f64::NAN,
                }
                // No gap after the stopped clock.
                if case < 2 && i >= 12 {
                    f.t = t(i - 8);
                }
                (f, TURN)
            }
        };
        for case in 0..3 {
            assert_eq!(first(12, at(case)).0, None, "{case}");
            assert_eq!(first(30, at(case)).0, Some(17), "{case}");
        }
        assert_eq!(first(12, at(2)).1, Status::Steering);
        // The rules of the right lever, too.
        let stopped = (0..60).map(|i| Frame {
            t: t(i.min(held(0))),
            ..frame(i)
        });
        assert!(candidates(stopped).is_empty());
    }

    /// drivingd's loop on the right latch of `frame`: the detector reads what
    /// the helper published, its candidate goes to the next update. Lateral
    /// control is off on the frames `off` picks. Returns the candidate frames,
    /// every take and every published desire.
    fn handed_over(off: impl Fn(usize) -> bool) -> (Vec<usize>, Vec<(usize, Take)>, Vec<u8>) {
        let mut helper = DesireHelper::new(false, None);
        helper.config.latched_turn = 50. / 3.6;
        helper.config.lever_turn_intent = true;
        let mut detector = TurnIntent::default();
        let (mut candidates, mut takes, mut desires) = (Vec::new(), Vec::new(), Vec::new());
        for i in 0..80 {
            let mut input = Input::default();
            input.lateral_active = !off(i);
            input.indicator.now = t(i);
            input.car.v_ego = 20. / 3.6;
            input.car.blinker_lever = 2;
            input.car.right_blinker = true;
            input.car.turn_signal_driver_valid = true;
            input.car.turn_signal_driver_direction = 2;
            let config = helper.config.clone();
            helper
                .update(&input, move || config.clone(), |_| None)
                .unwrap();
            takes.extend(helper.turn_intent_take.map(|take| (i, take)));
            desires.push(helper.desire);
            let published = Frame {
                phase: helper.lane_change_state,
                desire: helper.desire,
                control: Some(Control {
                    valid: true,
                    lat_active: input.lateral_active,
                }),
                ..frame(i)
            };
            if detector
                .update(&published)
                .is_some_and(|step| step.candidate)
            {
                candidates.push(i);
                helper.turn_intent = Some((2, published.t));
            }
        }
        (candidates, takes, desires)
    }

    #[test]
    fn a_latch_hands_over_one_candidate_and_only_the_next_update_takes_it() {
        let decided = held(0) + 2;
        let (candidates, takes, desires) = handed_over(|_| false);
        assert_eq!(candidates, [decided]);
        assert_eq!(takes, [(decided + 1, Take::Applied)]);
        assert!(desires[..=decided].iter().all(|&desire| desire == 0));
        assert!(desires[decided + 1..].iter().all(|&desire| desire == 2));
        // Lateral control off on that next frame only: dropped, never applied later.
        let (candidates, takes, desires) = handed_over(|i| i == decided + 1);
        assert_eq!(candidates, [decided]);
        assert_eq!(takes, [(decided + 1, Take::Blocked)]);
        assert!(desires.iter().all(|&desire| desire == 0));
    }
}
