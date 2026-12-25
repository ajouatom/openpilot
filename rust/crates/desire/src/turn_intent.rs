//! Turn intent from a latched physical lever, decided once per latch.
//!
//! A detector beside `DesireHelper`: rules.py `timed` of
//! 06_dev/turn_intent_replay_20261218, stepped once per published model frame
//! (20 Hz). It reads that frame, the lane-change state and desire published
//! with it and the validated lever, and returns a candidate or the reason it
//! holds. drivingd hands a candidate to `DesireHelper`, whose next update makes
//! the latch the forced turn of `lever::LeverForcedTurn` when LeverTurnIntent
//! is on and the gesture's own gates allow it, or drops it (`Take`).
use crate::{helper::Gates, types::State};
use std::collections::VecDeque;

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
/// Left only. The model itself expects the turn, so pulling away does not hide it.
const TURN_PROB: f64 = 0.2;
/// Left only, from `Left`: with one of its signs of a turn this much room counts.
const TURN_ROOM_M: f64 = 6.5;
/// Above it the line beside the car is there, below LINE_GONE it has ended.
const LINE_SEEN: f64 = 0.25;
const LINE_GONE: f64 = 0.2;
/// The left road edge is this uncertain where a side road opens.
const OPEN_STD_M: f64 = 1.5;
/// It moves this much away over 45 m, or the model expects a turn this likely.
const OPEN_M: f64 = -5.;
const AHEAD_PROB: f64 = 0.03;
/// A stop of this latch counts this far, once pulled away.
const LAUNCH_M: f64 = 25.;
const LAUNCH_KPH: f64 = 12.;
/// Closing in on a white line this much within SHIFT_S is a lane change by hand.
const SHIFT_M: f64 = 0.25;
const SHIFT_S: f64 = 0.7;
/// Slowing beside the centre line.
const CENTRE_MAX_KPH: f64 = 50.;
/// A lane change that runs gives way only to a plainer junction, or to the
/// centre line reached this long ago.
const CHANGE_OPEN_M: f64 = -10.;
const CHANGE_AHEAD_PROB: f64 = 0.08;
const CHANGE_CENTRE_S: f64 = 0.5;
/// where the road edge bends to the left; into a queue it runs straight on.
const CHANGE_BEND_M: f64 = -3.;
/// Bold: with a lane beside it the car still turns, from the outer of two
/// turning lanes, when it slows this much with the lever held and is not steered
/// towards that lane. Not where the lanes go on or the road opens to the right.
const BESIDE_HOLD_S: f64 = 0.75;
const BESIDE_DELTA_KPH: f64 = -2.;
/// Below it the model follows a wrong request far more often.
const BESIDE_MIN_KPH: f64 = 25.;
const BESIDE_ROOM_M: std::ops::RangeInclusive<f64> = 3.0..=TURN_ROOM_M;
const BESIDE_NEAR_M: f64 = 1.25;
const BESIDE_SHIFT_M: f64 = 0.15;
const BESIDE_EDGE_M: f64 = 1.5;
/// A line this sure without slowing: the turning lane may only begin here.
const LINE_SURE: f64 = 0.5;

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

/// What lies left of the car, with the same model frame. It tells a lane to
/// change into from a turn. A missing number is NaN, never 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Left {
    /// carState.leftLaneLine of the car's own camera: tens 1 white, 2 yellow,
    /// 3 blue; anything else is unknown.
    pub line: i16,
    /// laneLineProbs[1].
    pub line_prob: f64,
    /// roadEdgeStds[0], metres.
    pub edge_std: f64,
    /// roadEdges[0].y 48 m ahead less that 3 m ahead (points 16 and 4).
    pub edge_far: f64,
    /// The larger turn-left value of meta.desirePrediction, 2 s and 8 s ahead.
    pub turn_ahead: f64,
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
    /// A lane to change into is in sight, or the car is steered into it.
    LaneBeside,
    /// Gaining or keeping speed in a marked lane.
    Early,
    WaitForBendOrDecel,
    RoadOrAcceleration,
    Stabilizing,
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
            Self::LaneBeside => "laneBeside",
            Self::Early => "early",
            Self::WaitForBendOrDecel => "waitForBendOrDecel",
            Self::RoadOrAcceleration => "roadOrAcceleration",
            Self::Stabilizing => "stabilizing",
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
    /// A lane change already runs, so the gesture gives no turn now; the
    /// candidate is dropped, never kept for a later Off.
    LaneChange,
    Blocked,
    NotVehicleReady,
    NotTurnAllowed,
    /// BlinkerLatchedTurn is 0 or the car is faster than it.
    LatchedTurnSpeed,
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
    /// or held 4 s, on the left 4 s of moving), else branch A.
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
    /// Set before `update`, which takes it. Without it the left side is judged
    /// by the frame alone.
    pub left: Option<Left>,
    previous: Option<f64>,
    /// Last frame that was inactive, invalid, in a lane change or with a desire.
    clear: f64,
    /// The same without the frames that only waited for a lane change.
    clear_of_change: f64,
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
    /// Seconds at MIN_KPH or more.
    moving: f64,
    /// Metres since the last stop of this latch, infinite without one.
    since_stop: f64,
    /// Since when the left line is yellow.
    yellow: Option<f64>,
    /// `near` over SHIFT_S.
    nears: VecDeque<(f64, f64)>,
    window: VecDeque<(f64, [f64; 9])>,
}

impl TurnIntent {
    /// Steps one published model frame; `None` while no lever is latched.
    pub fn update(&mut self, f: &Frame) -> Option<Step> {
        let now = f.t;
        let seen = self.left.take();
        let dt = self.previous.map_or(0., |previous| now - previous);
        if self.previous.is_none_or(|previous| now - previous > GAP_S) {
            self.speeds.clear();
            self.clear = now;
            self.clear_of_change = now;
            self.latch = None;
        }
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
        let undisturbed = f.desire == 0 && active && good;
        if f.phase != State::Off || !undisturbed {
            self.clear = now;
        }
        if !matches!(f.phase, State::Off | State::PreLaneChange) || !undisturbed {
            self.clear_of_change = now;
        }
        if self.latch.as_ref().map_or(0, |latch| latch.direction) != direction {
            self.latch = (direction != 0).then(|| Latch {
                direction,
                start: now,
                start_speed: speed,
                turned: false,
                lane: false,
                count: 0,
                emitted: false,
                moving: 0.,
                since_stop: f64::INFINITY,
                yellow: None,
                nears: VecDeque::new(),
                window: VecDeque::new(),
            });
        }
        let car = f.car?;
        let latch = self.latch.as_mut()?;
        let side = if direction == 2 { 1. } else { -1. };
        let angle = -side * car.steering_angle_deg;
        latch.turned |= angle >= TURNED_DEG;
        let hold = now - latch.start;
        if hold > 0. && speed >= MIN_KPH {
            latch.moving += dt;
        }
        latch.since_stop = if speed < 1. {
            0.
        } else {
            latch.since_stop + car.v_ego * dt
        };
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
        let left = direction == 1;
        let seen = seen.filter(|_| left);
        let line = seen.map_or(0, |seen| seen.line);
        let ahead = seen.map_or([f64::NAN; 4], |seen| {
            [
                seen.line_prob,
                seen.edge_std,
                seen.edge_far,
                seen.turn_ahead,
            ]
        });
        // np.degrees' own constant, so a threshold compares the same bits.
        let yaw = f.heading * (180. / std::f64::consts::PI) * side;
        latch
            .window
            .push_back((now, concat([near, room, outer, yaw, prob], ahead)));
        while latch
            .window
            .front()
            .is_some_and(|&(t, _)| t < now - WINDOW_S)
        {
            latch.window.pop_front();
        }
        let [near, room, outer, yaw, prob, line_prob, edge_std, edge_far, turn_ahead] =
            std::array::from_fn(|i| median(latch.window.iter().map(|(_, values)| values[i])));
        latch.lane |= matches!(f.phase, State::Starting | State::Finishing)
            || matches!(f.desire, 3 | 4)
            || near < 0.85;
        latch.nears.push_back((now, near));
        while latch.nears.front().is_some_and(|&(t, _)| t < now - SHIFT_S) {
            latch.nears.pop_front();
        }
        latch.yellow = matches!(line, 20..=29).then(|| latch.yellow.unwrap_or(now));
        // The centre line: no lane to change into.
        let centre = latch.yellow.is_some_and(|since| now - since >= WINDOW_S);
        let white = matches!(line, 10..=19 | 30..=39);
        // A lane to change into is in sight.
        let lane = white && line_prob > LINE_SEEN;
        // The marked lane ends and a road opens to the left.
        let opens = line_prob <= LINE_GONE
            && edge_std >= OPEN_STD_M
            && (turn_ahead >= AHEAD_PROB || edge_far <= OPEN_M);
        // Off from a stop into a junction without that line.
        let launch = latch.since_stop <= LAUNCH_M
            && speed >= LAUNCH_KPH
            && line_prob <= LINE_SEEN
            && edge_std >= OPEN_STD_M;
        // The driver changes into the turning lane or starts a change where the
        // junction begins: the turn takes over from the lane change.
        let over_change = left
            && matches!(f.phase, State::Starting | State::Finishing)
            && active
            && !latch.turned
            && angle.abs() < STEER_DEG
            && (MIN_KPH..=CENTRE_MAX_KPH).contains(&speed)
            && latch.window.len() >= WINDOW_MIN
            && (line_prob <= LINE_GONE
                && edge_std >= OPEN_STD_M
                && (turn_ahead >= CHANGE_AHEAD_PROB || edge_far <= CHANGE_OPEN_M)
                || latch
                    .yellow
                    .is_some_and(|since| now - since >= CHANGE_CENTRE_S)
                    && delta <= -2.
                    && edge_far <= CHANGE_BEND_M
                    && near >= NEAR_M);
        // Slowing for the junction in the outer of two turning lanes.
        let beside = lane
            && matches!(f.phase, State::Off | State::PreLaneChange)
            && f.desire == 0
            && active
            && !latch.turned
            && angle.abs() < STEER_DEG
            && (BESIDE_MIN_KPH..=CENTRE_MAX_KPH).contains(&speed)
            && latch.window.len() >= WINDOW_MIN
            && hold >= BESIDE_HOLD_S
            && delta <= BESIDE_DELTA_KPH
            && BESIDE_ROOM_M.contains(&room)
            && near >= BESIDE_NEAR_M
            && edge_far <= BESIDE_EDGE_M
            && latch
                .nears
                .iter()
                .all(|&(_, before)| before - near < BESIDE_SHIFT_M);
        // Being steered over the white line.
        let shifting = white
            && !opens
            && latch
                .nears
                .iter()
                .any(|&(_, before)| before - near >= SHIFT_M);
        // Not yet: gaining speed in a marked lane, or going on past a sure line.
        // The pulse would be gone by the turn.
        let early = !opens
            && (line_prob > LINE_SEEN && delta >= 1. || line_prob > LINE_SURE && delta > -2.);
        // Waiting at a light with the lever latched is not a long hold on the road.
        let held = if left { latch.moving } else { hold };
        let long = latch.lane || !(centre || opens) && (latch.start_speed > 40. || held >= 4.);
        let no_lane = !lane && (0. ..=ROOM_M).contains(&room);
        let room_ok =
            no_lane || !lane && (centre || opens || launch) && (0. ..=TURN_ROOM_M).contains(&room);
        // With no lane on the left, waiting for a lane change there is no lane change.
        let stable = now
            - if left && (no_lane || centre) {
                self.clear_of_change
            } else {
                self.clear
            };
        // The junction and the model agree: the lever need not prove itself longer.
        let (hold_min, stable_min) = if opens && prob >= TURN_PROB {
            (0.25, 0.25)
        } else {
            (HOLD_S, STABLE_S)
        };
        let samples = latch.window.len() >= WINDOW_MIN;
        let max_kph = if centre && delta <= -2. {
            CENTRE_MAX_KPH
        } else {
            MAX_KPH
        };
        let speed_ok = (MIN_KPH..=max_kph).contains(&speed);
        let base = active
            && f.phase == State::Off
            && f.desire == 0
            && !latch.turned
            && angle.abs() < STEER_DEG
            && stable >= stable_min
            && hold >= hold_min
            && speed_ok
            && (outer < OUTER_MAX || centre)
            && !shifting
            && !early
            && near >= NEAR_M
            && samples;
        // A: a road opens beside the lane or the path bends, not while pulling away slowly.
        let direct = (room_ok || (yaw >= 4. && prob >= 0.01 && !lane))
            && (delta < 3. || speed >= 15. || (left && prob >= TURN_PROB));
        // B: after a lane change, a fast start or a long hold, the bend or the slowing for it.
        let slow_approach = speed <= 22. && delta <= -1.5 && stable >= 1.2 && angle.abs() <= 15.;
        let staged = room_ok && (yaw >= 12. || slow_approach);
        let holds = over_change || beside || base && if long { staged } else { direct };
        latch.count = if holds {
            latch.count.saturating_add(1)
        } else {
            0
        };
        let needed = if long && !over_change && !beside {
            5
        } else {
            3
        };
        let candidate = !latch.emitted && latch.count >= needed;
        // Refused with a lane change it is not spent; taken, the desire says so.
        latch.emitted |= candidate && f.phase == State::Off || left && f.desire == direction;
        let status = if latch.emitted {
            Status::Emitted
        } else if !active {
            Status::Inactive
        } else if latch.turned {
            Status::Past40
        } else if stable < stable_min {
            Status::LaneOrRecovery
        } else if angle.abs() >= STEER_DEG {
            Status::Steering
        } else if hold < hold_min || !samples {
            Status::Hold
        } else if !speed_ok {
            Status::Speed
        } else if outer >= OUTER_MAX && !centre {
            Status::Outer
        } else if near < NEAR_M {
            Status::Near
        } else if shifting || lane && !room_ok {
            Status::LaneBeside
        } else if early {
            Status::Early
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

fn concat(a: [f64; 5], b: [f64; 4]) -> [f64; 9] {
    std::array::from_fn(|i| if i < 5 { a[i] } else { b[i - 5] })
}

/// numpy's median, except that any non-finite sample makes it NaN.
fn median(values: impl Iterator<Item = f64>) -> f64 {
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

    /// `f` on the left, with `room` metres between the left line and the road edge.
    fn left(mut f: Frame, room: f64) -> Frame {
        f.lever = Some(Lever {
            direction: 1,
            position: 2,
        });
        f.edges[0] = f.lines[0] - room;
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
    fn on_the_left_only_moving_seconds_make_a_long_hold() {
        // Latched for 6 s at a light, then off at 20 km/h.
        let stopped = |i| with_speed(frame(i), if i < 120 { 0. } else { 20. });
        assert_eq!(candidates((0..200).map(|i| left(stopped(i), 1.4))), [122]);
        assert!(candidates((0..200).map(stopped)).is_empty(), "right");
        // The same 6 s on the move, no road beside the lane until then.
        let moving = |i| left(frame(i), if i < 120 { 9. } else { 1.4 });
        assert!(candidates((0..200).map(moving)).is_empty());
    }

    #[test]
    fn a_waiting_lane_change_without_a_left_lane_costs_no_time() {
        // PreLaneChange until frame 30, then below lane-change speed.
        let waiting = |i, room| {
            let mut f = left(frame(i), room);
            if i < 30 {
                f.phase = State::PreLaneChange;
            }
            f.heading = -0.1;
            f.turn_probs[0] = 0.02;
            f
        };
        assert_eq!(candidates((0..90).map(|i| waiting(i, 1.4))), [32]);
        // A lane may be there: 0.4 s without the wait first, as on the right.
        let settled = (30..).find(|&i| t(i) - t(29) >= STABLE_S).unwrap();
        assert_eq!(candidates((0..90).map(|i| waiting(i, 5.))), [settled + 2]);
        let right = |i| {
            let mut f = frame(i);
            if i < 30 {
                f.phase = State::PreLaneChange;
            }
            f
        };
        assert_eq!(candidates((0..90).map(right)), [settled + 2]);
        // A lane change that runs still does.
        let running = |i| {
            let mut f = waiting(i, 1.4);
            if i < 30 {
                f.phase = State::Starting;
            }
            f
        };
        assert!(candidates((0..34).map(running)).is_empty());
    }

    #[test]
    fn pulling_away_waits_for_15_kph_unless_the_model_expects_the_left_turn() {
        // 4 km/h more every second.
        let kph = |i: usize| 0.2 * i as f64;
        let pulling = |i, prob| {
            let mut f = left(with_speed(frame(i), kph(i)), 1.4);
            f.turn_probs = [prob; 2];
            f
        };
        let at = |v: f64| (0..).find(|&i| 3.6 * (kph(i) / 3.6) >= v).unwrap() + 2;
        assert_eq!(candidates((0..200).map(|i| pulling(i, 0.3))), [at(8.)]);
        assert_eq!(candidates((0..200).map(|i| pulling(i, 0.1))), [at(15.)]);
        let right = |i| Frame {
            lever: frame(i).lever,
            ..pulling(i, 0.3)
        };
        assert!(candidates((0..60).map(right)).is_empty());
    }

    /// A marked road: white dashes, a sure line, the road edge straight ahead.
    const MARKED: Left = Left {
        line: 10,
        line_prob: 0.9,
        edge_std: 1.,
        edge_far: 0.,
        turn_ahead: 0.,
    };
    /// The line has ended, the left edge swings away.
    const JUNCTION: Left = Left {
        line: 2,
        line_prob: 0.05,
        edge_std: 3.,
        edge_far: -10.,
        turn_ahead: 0.,
    };

    fn seen(n: usize, at: impl Fn(usize) -> (Frame, Left)) -> Vec<Option<Step>> {
        let mut detector = TurnIntent::default();
        (0..n)
            .map(|i| {
                let (f, left) = at(i);
                detector.left = Some(left);
                detector.update(&f)
            })
            .collect()
    }

    fn decided(n: usize, at: impl Fn(usize) -> (Frame, Left)) -> Vec<usize> {
        let steps = seen(n, at);
        (0..n)
            .filter(|&i| steps[i].is_some_and(|step| step.candidate))
            .collect()
    }

    #[test]
    fn a_white_line_in_sight_is_a_lane_change_until_it_ends() {
        let at = |line_prob| {
            move |i| {
                (
                    left(frame(i), 1.4),
                    Left {
                        line_prob,
                        ..MARKED
                    },
                )
            }
        };
        assert_eq!(seen(60, at(0.9))[59].unwrap().status, Status::LaneBeside);
        assert!(decided(60, at(0.9)).is_empty());
        assert_eq!(decided(60, at(0.1)), [held(0) + 2]);
        // The right side does not look at it.
        assert_eq!(decided(60, |i| (frame(i), MARKED)), [held(0) + 2]);
    }

    #[test]
    fn a_yellow_line_needs_no_near_road_edge() {
        let at = |line, room| {
            move |i: usize| {
                let mut f = left(with_speed(frame(i), 34. - 0.15 * i as f64), room);
                f.outer_probs[0] = 0.6;
                (f, Left { line, ..MARKED })
            }
        };
        assert_eq!(decided(60, at(21, 5.)), [16]);
        assert!(decided(60, at(21, 7.)).is_empty());
        assert_eq!(decided(60, at(21, 1.4)), [16]);
        assert!(decided(60, at(11, 1.4)).is_empty());
        // Slowing beside it counts up to 50 km/h.
        let slowing = |i: usize| {
            (
                left(with_speed(frame(i), 44. - 0.15 * i as f64), 5.),
                Left { line: 21, ..MARKED },
            )
        };
        assert_eq!(decided(30, slowing), [16]);
        assert!(decided(30, |i| (
            left(with_speed(frame(i), 44.), 5.),
            Left { line: 21, ..MARKED }
        ))
        .is_empty());
        // Only once it stays yellow.
        let flicker = |i: usize| {
            let line = if i.is_multiple_of(5) { 10 } else { 21 };
            (
                left(with_speed(frame(i), 34. - 0.15 * i as f64), 5.),
                Left { line, ..MARKED },
            )
        };
        assert!(decided(60, flicker).is_empty());
    }

    #[test]
    fn a_junction_opening_to_the_left_counts() {
        let at = |seen| move |i| (left(frame(i), 5.), seen);
        assert_eq!(decided(60, at(JUNCTION)), [held(0) + 2]);
        // The model's look ahead stands in for the edge.
        let ahead = Left {
            edge_far: 0.,
            turn_ahead: 0.05,
            ..JUNCTION
        };
        assert_eq!(decided(60, at(ahead)), [held(0) + 2]);
        for closed in [
            Left {
                edge_far: 0.,
                ..JUNCTION
            },
            Left {
                edge_std: 1.,
                ..JUNCTION
            },
            Left {
                line_prob: 0.22,
                ..JUNCTION
            },
            Left {
                edge_std: f64::NAN,
                ..JUNCTION
            },
        ] {
            assert!(decided(60, at(closed)).is_empty(), "{closed:?}");
        }
        // With the model's own turn a quarter second of lever is enough.
        let sure = |i| {
            let mut f = left(frame(i), 5.);
            f.turn_probs[0] = 0.3;
            (f, JUNCTION)
        };
        let quarter = (0..).find(|&i| t(i) - t(0) >= 0.25).unwrap();
        assert_eq!(decided(60, sure), [quarter + 2]);
    }

    #[test]
    fn off_from_a_stop_the_missing_line_is_enough_for_25_m() {
        let plain = Left {
            edge_far: 0.,
            ..JUNCTION
        };
        // 1 s at a light, then 20 km/h: 0.28 m a frame.
        let at = |clear: usize| {
            move |i| {
                let mut f = left(with_speed(frame(i), if i < 20 { 0. } else { 20. }), 5.);
                if i < clear {
                    f.car.as_mut().unwrap().steering_angle_deg = 30.;
                }
                (f, plain)
            }
        };
        assert_eq!(decided(200, at(0)), [22]);
        assert!(decided(200, at(20 + 95)).is_empty());
        assert!(decided(200, |i| (left(frame(i), 5.), plain)).is_empty());
    }

    #[test]
    fn steering_over_a_white_line_is_no_turn() {
        // The line comes 1 cm nearer a frame, 0.14 m in 0.7 s, or 4 cm.
        let at = |step: f64| {
            move |i| {
                let mut f = left(frame(i), 1.4);
                f.lines[0] = -(2.2 - step * i as f64).max(1.2);
                f.edges[0] = f.lines[0] - 1.4;
                (
                    f,
                    Left {
                        line_prob: 0.1,
                        ..MARKED
                    },
                )
            }
        };
        assert_eq!(decided(30, at(0.01)), [held(0) + 2]);
        assert!(decided(30, at(0.04)).is_empty());
    }

    #[test]
    fn slowing_beside_a_lane_is_the_outer_turning_lane() {
        // 32 km/h, 3 km/h less every second, a lane change waiting.
        let outer = |i: usize| {
            let mut f = left(with_speed(frame(i), 32. - 0.15 * i as f64), 4.5);
            f.phase = State::PreLaneChange;
            f
        };
        let first = |at: &dyn Fn(usize) -> (Frame, Left)| decided(40, at).first().copied();
        let held = (0..).find(|&i| t(i) - t(0) >= BESIDE_HOLD_S).unwrap();
        assert_eq!(first(&|i| (outer(i), MARKED)), Some(held + 2));
        // Slow traffic, not slowing, more lanes, a road that opens to the right.
        let slow = |i: usize| with_speed(outer(i), 24. - 0.15 * i as f64);
        assert_eq!(first(&|i| (slow(i), MARKED)), None);
        assert_eq!(first(&|i| (with_speed(outer(i), 30.), MARKED)), None);
        assert_eq!(first(&|i| (left(outer(i), 8.), MARKED)), None);
        let right = Left {
            edge_far: 4.,
            ..MARKED
        };
        assert_eq!(first(&|i| (outer(i), right)), None);
        // Steered towards that lane, 1 cm a frame and then 2 cm.
        let towards = |i: usize, step: f64| {
            let mut f = outer(i);
            f.lines[0] = -(2.2 - step * i as f64);
            f.edges[0] = f.lines[0] - 4.5;
            f
        };
        assert!(first(&|i| (towards(i, 0.005), MARKED)).is_some());
        assert_eq!(first(&|i| (towards(i, 0.02), MARKED)), None);
        // On the right nothing changes.
        let mirrored = |i: usize| {
            let mut f = with_speed(frame(i), 32. - 0.15 * i as f64);
            f.phase = State::PreLaneChange;
            (f, MARKED)
        };
        assert_eq!(first(&mirrored), None);
    }

    #[test]
    fn a_running_lane_change_gives_way_to_a_plain_junction_only() {
        let changing = |i: usize| {
            let mut f = left(frame(i), 5.);
            if i >= 5 {
                (f.phase, f.desire) = (State::Starting, 3);
            }
            f
        };
        let ahead = Left {
            turn_ahead: 0.1,
            ..JUNCTION
        };
        let first = |at: &dyn Fn(usize) -> (Frame, Left)| decided(40, at).first().copied();
        assert_eq!(
            first(&|i| (changing(i), if i < 20 { MARKED } else { ahead })),
            Some(25)
        );
        assert_eq!(
            first(&|i| (
                changing(i),
                Left {
                    edge_far: -8.,
                    ..JUNCTION
                }
            )),
            None
        );
        // The centre line reached, and slowing.
        let slowing = |i: usize| with_speed(changing(i), 40. - 0.15 * i as f64);
        let reached = |i: usize| Left {
            line: if i < 10 { 10 } else { 21 },
            edge_far: -4.,
            ..MARKED
        };
        let straight = |i: usize| Left {
            edge_far: 0.,
            ..reached(i)
        };
        assert_eq!(first(&|i| (slowing(i), straight(i))), None);
        let after = (10..).find(|&i| t(i) - t(10) >= CHANGE_CENTRE_S).unwrap();
        assert_eq!(first(&|i| (slowing(i), reached(i))), Some(after + 2));
        assert_eq!(first(&|i| (changing(i), reached(i))), None);
        // Once the helper turns, it is not asked again.
        let taken = |i: usize| {
            let mut f = changing(i);
            if i >= 26 {
                (f.phase, f.desire) = (State::Off, 1);
            }
            (f, if i < 20 { MARKED } else { ahead })
        };
        assert_eq!(decided(80, taken), [25]);
    }

    #[test]
    fn gaining_speed_in_a_marked_lane_waits_for_the_junction() {
        let gaining = |i: usize| left(with_speed(frame(i), 16. + 0.1 * i as f64), 1.4);
        let yellow = Left { line: 21, ..MARKED };
        assert!(decided(60, |i| (gaining(i), yellow)).is_empty());
        let opening = |i| (gaining(i), if i < 40 { yellow } else { JUNCTION });
        assert_eq!(decided(60, opening).len(), 1);
        // Going on past a sure line waits too, slowing beside it does not.
        assert_eq!(
            seen(60, |i| (left(frame(i), 1.4), yellow))[59]
                .unwrap()
                .status,
            Status::Early
        );
        let slowing = |i: usize| left(with_speed(frame(i), 34. - 0.15 * i as f64), 1.4);
        assert_eq!(decided(60, |i| (slowing(i), yellow)), [16]);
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
