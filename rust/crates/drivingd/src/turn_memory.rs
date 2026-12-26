//! Keeps a physical turn request in native CD210's memory until the car has
//! turned. The model sees a request only as one pulse, which leaves its
//! memory after 100 policy runs (5 s); right turns that had only just begun
//! by then were steered back to the left (12-21 evening drive, three times).
//! A left turn that `turn_intent` asks for enters that memory as an old request:
//! a new one makes the model drop the turn it follows and plan a wider one.
//! Replayed on 42 turns it helped whenever it came and hurt none
//! (06_dev/left_turn_20261225/replay).
//! A lane change the driver refuses leaves the memory at once.
//! No new desire edge is sent to DesireHelper, the indicators or remote models.
//! `lane_move` tells it of a lane change by hand in the same way.
mod lane_move;

use crate::{bus::Inputs, indicator::yaw_rate};
use openpilot_cereal::{car_capnp::car_state::GearShifter, log_capnp::event};
use openpilot_control_policy::over_line::{self, OverLine};
use openpilot_desire::{helper::DesireHelper, types::State};
use openpilot_logging::{Fields, Value};
use openpilot_messaging::state::State as Topics;

const WINDOW: usize = 100;
const CHANNELS: usize = 8;
pub(super) const BYTES: usize = WINDOW * CHANNELS * 4;
/// Place in the queue before the graph shifts it by one: it lands in the oldest
/// of the 25 bins, where the model saw the pulse on the last run before it left.
const HOLD_AT: usize = 4;
/// The same for a request that enters old: 85 runs (4.3 s), then held like any
/// other. Replay of ten turns with the wheel at 20 to 60 deg: nine followed the
/// hand sooner and none later; entered new, five to nine fell behind it.
const OLD_AT: usize = 15;
/// A lane change by hand is told of as begun 1 s ago, which it has: replayed, the model
/// finishes it up to 1 s sooner than one begun now.
const BEGUN_AT: usize = WINDOW - 21;
/// `Desire::LaneChangeLeft`; right is the next one.
const LANE_CHANGE: u8 = 3;
/// The turn has begun: this much wheel, or this much planned heading 3.9 s
/// ahead, toward it for `START_RUNS` runs. Of the eight requests longer than
/// 5 s on the drives of 12-21 18:10 and 12-22 08:01 only the three that
/// reversed had it. Creeping with the wheel already turned also meets it.
const START_WHEEL_DEG: f64 = 10.;
const START_HEADING_DEG: f64 = 20.;
const START_RUNS: u8 = 5;
/// Faster than this a latched lever is more likely a lane change.
const MAX_SPEED: f64 = 25. / 3.6;
/// Heading change since the request after which the model keeps turning without
/// it. Closed-loop replay of the three reversals: let go with the wheel at
/// 49 deg or less it always turned back, after 20 deg of heading never.
const TURNED_DEG: f64 = 20.;
/// A lever left latched where there is no turn lets go here. Distance, not
/// time: slowing down for people crossing must not end the hold.
const MAX_HOLD_M: f64 = 25.;
/// The rule asks ahead of the turn: from there to 20 deg turned the car went
/// 24 m in the middle and 55 m at most (68 turns, 12-15 to 12-24).
const MAX_RULE_M: f64 = 60.;
/// Runs in a row (0.3 s) with stale or invalid inputs that a hold outlives and
/// an old request waits out.
const MAX_MISSED: u8 = 6;
const MAX_GAP: f64 = 0.35;
/// Runs in a row with torque against the turn; a hand resting on the turning
/// wheel shows single ones.
const AGAINST_RUNS: u8 = 5;

#[derive(Default)]
pub(super) struct TurnMemory {
    direction: u8,
    /// Policy runs since the pulse, that is its age in the queue plus one.
    ticks: usize,
    /// Planned heading 3.9 s ahead in the last published model, toward the turn.
    heading: f64,
    begun: u8,
    last_time: Option<f64>,
    /// An old request went in, so nothing else is in the queue: it can be
    /// cleared before it is held, too.
    entered: bool,
    /// An old request came on stale inputs: it enters with the first valid ones.
    waiting: bool,
    holding: bool,
    turned: f64,
    held_m: f64,
    against: u8,
    missed: u8,
    /// This latch's old request is used up: the car has turned or the driver
    /// refused. A stop at a light, where steering assist drops out, does not
    /// end it.
    spent: bool,
    lane: lane_move::LaneMove,
    line: OverLine,
    view: Option<lane_move::View>,
    /// The side whose lane change the model has been told of.
    lane_side: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Change {
    Unchanged,
    /// An old request, in place of this run's pulse.
    Enter(u8),
    /// A later edge of the same latch, or one that may not enter (now): no
    /// pulse at all.
    Skip,
    /// The same, and it clears what is still in there.
    Replace,
    Retain(u8),
    /// A lane change begun 1 s ago, and nothing else.
    Pulse(u8),
    Release,
}

impl Change {
    pub fn queue(self) -> Option<[u8; BYTES]> {
        // Nothing else can be in the queue while a turn is held: any other
        // desire within the last 100 runs would have ended it. An old request
        // replaces a lane change still in there. Release before the normal
        // graph shift, so a new real edge is preserved.
        let mut bytes = [0; BYTES];
        let (at, desire) = match self {
            Self::Unchanged | Self::Skip => return None,
            Self::Retain(side) => (HOLD_AT, side),
            Self::Enter(side) => (OLD_AT, side),
            Self::Pulse(desire) => (BEGUN_AT, desire),
            Self::Release | Self::Replace => return Some(bytes),
        };
        let start = (at * CHANNELS + usize::from(desire)) * 4;
        bytes[start..start + 4].copy_from_slice(&1_f32.to_ne_bytes());
        Some(bytes)
    }

    /// This run must not feed the edge's own, new pulse.
    pub fn drops_pulse(self) -> bool {
        matches!(self, Self::Enter(_) | Self::Skip | Self::Replace)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Intent {
    Turn,
    /// Stale or invalid inputs start no hold; a running one outlives a few.
    Unknown,
    Ended,
}

#[derive(Clone, Copy)]
pub(super) struct Frame {
    pub now: f64,
    pub desire: u8,
    /// This run feeds the pulse.
    pub edge: bool,
    /// The policy runs, so the graph shifts its queue.
    pub runs: bool,
    pub intent: Intent,
    /// The latch's turn came from `turn_intent` and enters old.
    pub by_rule: bool,
    /// A lane change that is still in the queue.
    pub refused: bool,
    pub against: bool,
    pub speed: f64,
    /// Degrees toward the turn.
    pub wheel: f64,
    /// rad/s, right positive.
    pub yaw_rate: Option<f64>,
    /// For a lane change by hand: None where something is asked of the model.
    pub car: Option<lane_move::Car>,
}

impl TurnMemory {
    fn cancel(&mut self) -> Change {
        let ours = self.entered || self.holding;
        *self = Self {
            spent: self.spent,
            lane: std::mem::take(&mut self.lane),
            line: std::mem::take(&mut self.line),
            view: self.view,
            lane_side: self.lane_side,
            ..Self::default()
        };
        if ours {
            Change::Release
        } else {
            Change::Unchanged
        }
    }

    fn sign(&self) -> f64 {
        if self.direction == 2 {
            1.
        } else {
            -1.
        }
    }

    pub fn holding(&self) -> bool {
        self.holding || self.lane_side.is_some()
    }

    pub fn before(&mut self, f: &Frame) -> Change {
        let turn = self.turn(f);
        let lane = self.lane(f);
        // They exclude each other: a lane change is only told of without a request.
        match (turn, lane) {
            (Change::Unchanged, Change::Unchanged) if f.refused => Change::Release,
            (Change::Unchanged, lane) => lane,
            (Change::Skip, Change::Release) => Change::Replace,
            _ => turn,
        }
    }

    fn lane(&mut self, f: &Frame) -> Change {
        let side = self.lane.update(f.now, f.car.as_ref(), self.view.as_ref());
        match (self.lane_side, side) {
            // A pulse on a dropped camera frame never reaches the model.
            (None, Some(side)) if f.runs => {
                self.lane_side = Some(side);
                Change::Pulse(LANE_CHANGE + side as u8)
            }
            (Some(told), now) if now != Some(told) => {
                self.lane_side = None;
                Change::Release
            }
            _ => Change::Unchanged,
        }
    }

    fn enter(&mut self, f: &Frame) -> Change {
        self.cancel();
        self.direction = f.desire;
        self.last_time = Some(f.now);
        self.ticks = WINDOW - OLD_AT + usize::from(f.runs);
        self.entered = true;
        Change::Enter(f.desire)
    }

    fn turn(&mut self, f: &Frame) -> Change {
        self.spent &= f.by_rule;
        if f.by_rule && f.edge {
            // `desire` is the last frame's, the lever this one's: it may be
            // released by now.
            if f.intent == Intent::Turn && !self.spent {
                return self.enter(f);
            }
            let cleanup = self.cancel();
            if f.intent == Intent::Unknown && !self.spent {
                self.waiting = true;
                self.direction = f.desire;
                self.last_time = Some(f.now);
                self.missed = u8::from(f.runs);
            }
            return match cleanup {
                Change::Release => Change::Replace,
                _ => Change::Skip,
            };
        }
        if !f.now.is_finite() || !(1..=2).contains(&f.desire) || f.intent == Intent::Ended {
            return self.cancel();
        }
        if f.edge {
            let cleanup = self.cancel();
            // A pulse on a dropped camera frame never reaches the model.
            if f.runs {
                self.direction = f.desire;
                self.last_time = Some(f.now);
                self.ticks = 1;
            }
            return cleanup;
        }
        let dt = self.last_time.map_or(f64::NAN, |t| f.now - t);
        if self.direction != f.desire || !(dt > 0. && dt <= MAX_GAP) {
            return self.cancel();
        }
        self.last_time = Some(f.now);
        self.turned += self.sign() * f.yaw_rate.unwrap_or(0.).to_degrees() * dt;
        if self.holding {
            self.held_m += f.speed.max(0.) * dt;
        }
        self.against = if f.against { self.against + 1 } else { 0 };
        if self.against >= AGAINST_RUNS {
            self.spent |= f.by_rule;
            return self.cancel();
        }
        if !f.runs {
            return Change::Unchanged;
        }
        self.ticks += 1;
        if f.intent == Intent::Unknown {
            self.missed += 1;
        } else {
            self.missed = 0;
            self.begun = if f.wheel >= START_WHEEL_DEG || self.heading >= START_HEADING_DEG {
                self.begun.saturating_add(1)
            } else {
                0
            };
        }
        if self.waiting {
            return match f.intent {
                Intent::Turn => self.enter(f),
                _ if self.missed > MAX_MISSED => self.cancel(),
                _ => Change::Unchanged,
            };
        }
        if self.ticks <= WINDOW {
            return Change::Unchanged;
        }
        // Only enter on the run that would lose the pulse. Never re-arm on the
        // same latch.
        let entry = f.by_rule || self.missed == 0 && self.begun >= START_RUNS;
        let max_m = if f.by_rule { MAX_RULE_M } else { MAX_HOLD_M };
        self.spent |= f.by_rule && self.turned >= TURNED_DEG;
        if self.turned >= TURNED_DEG
            || self.held_m >= max_m
            || (f.speed > MAX_SPEED && !f.by_rule)
            || self.missed > MAX_MISSED
            || !(self.holding || entry)
        {
            return self.cancel();
        }
        self.holding = true;
        Change::Retain(f.desire)
    }

    /// The published model, or None when it was not valid, and the car of that run.
    pub fn observe(&mut self, model: Option<event::Reader<'_>>, inputs: Option<&Inputs<'_>>) {
        let now = model.map_or(0., |m| m.get_log_mono_time() as f64 * 1e-9);
        let model = model.filter(|m| m.get_valid()).and_then(|m| {
            let event::ModelV2(data) = m.which().ok()? else {
                return None;
            };
            data.ok()
        });
        self.view = model
            .zip(inputs)
            .and_then(|(model, inputs)| view(now, model, inputs, &mut self.line));
        let heading = model.and_then(|m| {
            let z = m.get_orientation().ok()?.get_z().ok()?;
            Some(f64::from(z.try_get(20)?).to_degrees())
        });
        self.heading = heading.filter(|h| h.is_finite()).unwrap_or(0.) * self.sign();
    }

    /// `turnMemory` log event, written when a hold starts or ends.
    pub fn fields(&self, holding: bool) -> Fields {
        let direction = self
            .lane_side
            .map_or(self.direction, |side| LANE_CHANGE + side as u8);
        [
            ("holding", Value::Bool(holding)),
            ("direction", Value::Integer(direction.into())),
            ("runs", Value::Integer(self.ticks as i128)),
            ("turned_deg", Value::Float(self.turned)),
            ("held_m", Value::Float(self.held_m)),
        ]
        .into_iter()
        .map(|(name, value)| (name.to_owned(), value))
        .collect()
    }
}

fn view(
    now: f64,
    model: openpilot_cereal::log_capnp::model_data_v2::Reader<'_>,
    inputs: &Inputs<'_>,
    line: &mut OverLine,
) -> Option<lane_move::View> {
    let radar = Some(inputs.radar);
    let seen = over_line::Frame::read(now, model, inputs.car, inputs.control, radar)?;
    let over = line.update(&seen);
    let edges = model.get_road_edges().ok()?;
    if edges.len() < 2 {
        return None;
    }
    // Model y is right positive.
    let edge = |side: u32| Some(f64::from(edges.get(side).get_y().ok()?.try_get(0)?));
    let edge = [-edge(0)?, edge(1)?];
    edge.iter()
        .all(|y| y.is_finite())
        .then_some(lane_move::View {
            line: [-seen.lines[1][0], seen.lines[2][0]],
            edge,
            over,
            dashed: line.colour.map(|colour| colour == 10),
        })
}

/// `fresh`: the camera frame is recent and calibrated.
pub(super) fn frame(
    inputs: &Inputs<'_>,
    topics: &Topics,
    helper: &DesireHelper,
    now: f64,
    edge: bool,
    runs: bool,
    fresh: bool,
) -> Frame {
    let car = inputs.car;
    let side = helper.desire;
    let torque = car.get_steering_torque();
    let wheel = f64::from(car.get_steering_angle_deg());
    let speed = f64::from(car.get_v_ego());
    let known = fresh
        && car.get_can_valid()
        && !car.get_can_timeout()
        && speed.is_finite()
        && torque.is_finite()
        && wheel.is_finite()
        && ["carState", "carControl"].iter().all(|name| {
            topics.topic(name).is_ok_and(|t| {
                t.valid && t.alive && (0.0..=0.060).contains(&(now - t.log_mono_time as f64 * 1e-9))
            })
        });
    let move_car = known
        && side == 0
        && helper.lane_change_state == State::Off
        && car.get_gear_shifter() == Ok(GearShifter::Drive)
        && !car.get_vehicle_sensors_invalid()
        && !car.get_steer_fault_temporary()
        && !car.get_steer_fault_permanent()
        && car.get_lat_enabled()
        && inputs.control.get_lat_active()
        && !car.get_trailer_connected();
    let turn = helper.lever_turn
        && helper.gates.turn_allowed
        // Torque against a waiting lane change, before the turn.
        && (!helper.blinker_ignore || helper.turn_by_rule)
        && helper.lane_change_state == State::Off
        && car.get_turn_signal_driver_valid()
        && car.get_turn_signal_driver_direction() == side
        && car.get_blinker_lever() == 2
        && car.get_gear_shifter() == Ok(GearShifter::Drive)
        && !car.get_vehicle_sensors_invalid()
        && !car.get_steer_fault_temporary()
        && !car.get_steer_fault_permanent()
        && car.get_lat_enabled()
        && inputs.control.get_lat_active()
        && !car.get_trailer_connected();
    Frame {
        now,
        desire: side,
        edge,
        runs,
        intent: match (known, turn) {
            (false, _) => Intent::Unknown,
            (true, true) => Intent::Turn,
            (true, false) => Intent::Ended,
        },
        by_rule: helper.turn_by_rule,
        refused: helper.lane_change_refused,
        against: car.get_steering_pressed() && if side == 1 { torque < 0. } else { torque > 0. },
        speed,
        wheel: if side == 1 { wheel } else { -wheel },
        yaw_rate: yaw_rate(topics, now).ok().flatten(),
        car: move_car.then(|| lane_move::Car {
            speed,
            wheel,
            torque: torque.into(),
            // As for a lane change with the lever, also in the 2 s after the warning.
            beside: [
                car.get_left_blindspot()
                    || helper.left.side_object_detected
                    || helper.left.bsd_hold_counter > 0,
                car.get_right_blindspot()
                    || helper.right.side_object_detected
                    || helper.right.bsd_hold_counter > 0,
            ],
            lamp: [car.get_left_blinker(), car.get_right_blinker()],
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Error;
    use capnp::message::Builder;

    const RIGHT: Frame = Frame {
        now: 0.,
        desire: 2,
        edge: false,
        runs: true,
        intent: Intent::Turn,
        by_rule: false,
        refused: false,
        against: false,
        speed: 2.,
        wheel: 14.,
        yaw_rate: Some(0.),
        car: None,
    };

    /// A memory on a 20 Hz clock of its own.
    #[derive(Default)]
    struct Drive {
        m: TurnMemory,
        now: f64,
    }

    impl Drive {
        fn run(&mut self, n: usize, f: Frame) -> Change {
            let mut change = Change::Unchanged;
            for _ in 0..n {
                self.now += 0.05;
                let now = self.now;
                change = self.m.before(&Frame { now, ..f });
            }
            change
        }
    }

    /// The request and the 100 runs it stays in the model's memory by itself.
    fn waited(f: Frame) -> Drive {
        let mut m = Drive::default();
        assert_eq!(m.run(1, Frame { edge: true, ..f }), Change::Unchanged);
        assert_eq!(m.run(WINDOW - 1, f), Change::Unchanged);
        m
    }

    #[test]
    fn the_pulse_stays_in_the_oldest_bin_of_its_own_channel() {
        for side in [1, 2] {
            let f = Frame {
                desire: side,
                ..RIGHT
            };
            let q = waited(f).run(1, f).queue().unwrap();
            let cells: Vec<f32> = q
                .chunks_exact(4)
                .map(|b| f32::from_ne_bytes(b.try_into().unwrap()))
                .collect();
            assert_eq!(cells.iter().sum::<f32>(), 1.);
            assert_eq!(cells[HOLD_AT * CHANNELS + usize::from(side)], 1.);
            assert_eq!((HOLD_AT - 1) / 4, 0);
        }
        // No request, no hold.
        assert_eq!(Drive::default().run(200, RIGHT), Change::Unchanged);
    }

    #[test]
    fn an_old_request_enters_once_per_turn() {
        for side in [1, 2] {
            let hand = Frame {
                desire: side,
                by_rule: true,
                ..RIGHT
            };
            let edge = Frame { edge: true, ..hand };
            let fast = Frame {
                speed: 11.,
                yaw_rate: Some(0.),
                ..hand
            };
            let mut m = Drive::default();
            let change = m.run(1, edge);
            assert_eq!(change, Change::Enter(side));
            assert!(change.drops_pulse());
            let cells: Vec<f32> = change
                .queue()
                .unwrap()
                .chunks_exact(4)
                .map(|b| f32::from_ne_bytes(b.try_into().unwrap()))
                .collect();
            assert_eq!(cells.iter().sum::<f32>(), 1.);
            assert_eq!(cells[OLD_AT * CHANNELS + usize::from(side)], 1.);
            // Held on from the oldest bin, at any speed, until 20 deg are turned.
            assert_eq!(m.run(OLD_AT - 1, fast), Change::Unchanged);
            assert_eq!(m.run(20, fast), Change::Retain(side));
            let left = if side == 1 { -1. } else { 1. };
            let turning = Frame {
                yaw_rate: Some(left * 10.1_f64.to_radians()),
                ..hand
            };
            assert_eq!(m.run(39, turning), Change::Retain(side));
            assert_eq!(m.run(1, turning), Change::Release);
            assert_eq!(m.run(50, hand), Change::Unchanged);
            // Steering assist drops out in the turn and comes back.
            assert_eq!(m.run(20, Frame { desire: 0, ..hand }), Change::Unchanged);
            let again = m.run(1, edge);
            assert_eq!((again, again.queue()), (Change::Skip, None));
            assert!(again.drops_pulse());
            assert_eq!(m.run(150, hand), Change::Unchanged);
            // The next latch is a new one; a normal edge keeps its own pulse.
            assert_eq!(m.run(1, Frame { desire: 0, ..RIGHT }), Change::Unchanged);
            assert_eq!(m.run(1, edge), Change::Enter(side));
            let normal = m.run(
                1,
                Frame {
                    by_rule: false,
                    ..edge
                },
            );
            assert!(!normal.drops_pulse());
            // Torque against the turn or the lever ends it early.
            for (runs, f) in [
                (
                    5,
                    Frame {
                        against: true,
                        ..hand
                    },
                ),
                (
                    1,
                    Frame {
                        intent: Intent::Ended,
                        ..hand
                    },
                ),
            ] {
                // Held, or only just entered.
                for (before, held) in [(OLD_AT + 1, Change::Retain(side)), (1, Change::Unchanged)] {
                    let mut m = Drive::default();
                    m.run(1, edge);
                    assert_eq!(m.run(before, hand), held);
                    assert_eq!(m.run(runs, f), Change::Release);
                    assert_eq!(m.run(50, hand), Change::Unchanged);
                }
            }
        }
    }

    #[test]
    fn a_turn_asked_for_ahead_enters_old_and_waits_for_the_turn() {
        // 36 km/h straight on, long before the turn.
        let ahead = Frame {
            desire: 1,
            by_rule: true,
            speed: 10.,
            wheel: 0.,
            ..RIGHT
        };
        let edge = Frame {
            edge: true,
            ..ahead
        };
        let entered = || {
            let mut m = Drive::default();
            assert_eq!(m.run(1, edge), Change::Enter(1));
            assert_eq!(m.run(OLD_AT, ahead), Change::Retain(1));
            m
        };
        // Nowhere to turn: 60 m, 0.5 m a run.
        let mut m = entered();
        assert_eq!(m.run(118, ahead), Change::Retain(1));
        assert_eq!(m.run(3, ahead), Change::Release);
        // A stop at a light drops the desire; the request comes back.
        let mut m = entered();
        assert_eq!(m.run(1, Frame { desire: 0, ..ahead }), Change::Release);
        assert_eq!(m.run(1, edge), Change::Enter(1));
        assert_eq!(m.run(OLD_AT, ahead), Change::Retain(1));
        // Turned, or refused by the driver: not again in this latch.
        let turning = Frame {
            yaw_rate: Some(-10.1_f64.to_radians()),
            ..ahead
        };
        let against = Frame {
            against: true,
            ..ahead
        };
        for (runs, f) in [(40, turning), (5, against)] {
            let mut m = entered();
            assert_eq!(m.run(runs, f), Change::Release);
            assert_eq!(m.run(50, ahead), Change::Unchanged);
            assert_eq!(m.run(1, Frame { desire: 0, ..ahead }), Change::Unchanged);
            assert_eq!(m.run(1, edge), Change::Skip);
            // The next latch is a new one.
            assert_eq!(m.run(1, Frame { desire: 0, ..RIGHT }), Change::Unchanged);
            assert_eq!(m.run(1, edge), Change::Enter(1));
        }
        // Released by the lever at once.
        let ended = Frame {
            intent: Intent::Ended,
            ..ahead
        };
        assert_eq!(entered().run(1, ended), Change::Release);
    }

    /// The desire is the last frame's, the lever and the sensors are this one's.
    #[test]
    fn an_old_request_enters_only_on_a_lever_still_latched() {
        let hand = Frame {
            desire: 1,
            by_rule: true,
            ..RIGHT
        };
        let edge = Frame { edge: true, ..hand };
        let as_seen = |intent, f| Frame { intent, ..f };
        let (unknown, ended) = (Intent::Unknown, Intent::Ended);
        for runs in [true, false] {
            let edge = Frame { runs, ..edge };
            // The queue keeps an entry over a dropped camera frame.
            assert_eq!(Drive::default().run(1, edge), Change::Enter(1));
            // Released meanwhile: neither the request nor its own pulse, now or later.
            let mut m = Drive::default();
            let change = m.run(1, as_seen(ended, edge));
            assert_eq!((change, change.drops_pulse()), (Change::Skip, true));
            assert_eq!(m.run(150, hand), Change::Unchanged);
            // Stale: it waits as long as a hold outlives, then enters once.
            let mut m = Drive::default();
            let waits = usize::from(MAX_MISSED) - usize::from(runs);
            let change = m.run(1, as_seen(unknown, edge));
            assert_eq!((change, change.drops_pulse()), (Change::Skip, true));
            assert_eq!(m.run(waits, as_seen(unknown, hand)), Change::Unchanged);
            assert_eq!(m.run(1, hand), Change::Enter(1));
            assert_eq!(m.run(OLD_AT - 1, hand), Change::Unchanged);
            assert_eq!(m.run(1, hand), Change::Retain(1));
            // One more, or anything that ends a request, and it never does.
            let gone = [
                (waits + 1, as_seen(unknown, hand)),
                (1, as_seen(ended, hand)),
                (1, Frame { desire: 0, ..hand }),
                (
                    5,
                    Frame {
                        against: true,
                        ..as_seen(unknown, hand)
                    },
                ),
            ];
            for (n, f) in gone {
                let mut m = Drive::default();
                m.run(1, as_seen(unknown, edge));
                assert_eq!(m.run(n, f), Change::Unchanged);
                assert_eq!(m.run(150, hand), Change::Unchanged);
            }
        }
        // What is still in the queue goes with it.
        for intent in [unknown, ended] {
            let mut m = Drive::default();
            m.run(1, edge);
            assert_eq!(m.run(1, as_seen(intent, edge)), Change::Replace);
        }
    }

    #[test]
    fn a_refused_lane_change_leaves_an_empty_queue_and_a_turn_stays() {
        let refused = |f: Frame| Frame { refused: true, ..f };
        let idle = Frame { desire: 0, ..RIGHT };
        let mut m = Drive::default();
        assert_eq!(m.run(1, idle), Change::Unchanged);
        let change = m.run(1, refused(idle));
        assert_eq!(
            (change, change.queue()),
            (Change::Release, Some([0; BYTES]))
        );
        assert!(!change.drops_pulse(), "a new request in this run goes in");
        assert_eq!(m.run(1, idle), Change::Unchanged);
        assert_eq!(waited(RIGHT).run(1, refused(RIGHT)), Change::Retain(2));
        let edge = Frame {
            by_rule: true,
            edge: true,
            ..RIGHT
        };
        assert_eq!(Drive::default().run(1, refused(edge)), Change::Enter(2));
    }

    /// 12-21 18:22: 7 km/h beside a bus, then under 5 km/h with the wheel at
    /// 10 deg. The first version let go there and the car steered left.
    #[test]
    fn neither_time_nor_a_crawl_nor_a_straight_wheel_ends_the_hold_before_the_turn() {
        let mut m = waited(RIGHT);
        assert_eq!(m.run(73, RIGHT), Change::Retain(2));
        let crawl = Frame {
            speed: 1.2,
            wheel: 3.,
            ..RIGHT
        };
        assert_eq!(m.run(100, crawl), Change::Retain(2));
        // About 10 deg/s to the right: gone once 20 deg are done, not before.
        let turning = Frame {
            yaw_rate: Some(10.1_f64.to_radians()),
            ..RIGHT
        };
        assert_eq!(m.run(39, turning), Change::Retain(2));
        assert_eq!(m.run(1, turning), Change::Release);
        assert_eq!(m.run(50, RIGHT), Change::Unchanged);
    }

    #[test]
    fn a_lever_left_latched_without_a_turn_lets_go_by_distance_or_speed() {
        let f = Frame {
            desire: 1,
            speed: 5.05,
            ..RIGHT
        };
        let mut m = waited(f);
        // 0.2525 m a run, counted from the second held run on.
        assert_eq!(m.run(100, f), Change::Retain(1));
        assert_eq!(m.run(1, f), Change::Release);
        let mut m = waited(f);
        assert_eq!(m.run(1, f), Change::Retain(1));
        assert_eq!(m.run(1, Frame { speed: 7., ..f }), Change::Release);
    }

    #[test]
    fn a_hold_needs_a_turn_that_has_begun() {
        let held = |mut m: Drive, f| m.run(1, f) == Change::Retain(2);
        assert!(held(waited(RIGHT), RIGHT));
        // 12-22 08:10: 7 deg of wheel and a straight plan. No hold.
        let straight = Frame { wheel: 7., ..RIGHT };
        assert!(!held(waited(straight), straight));
        // The planned heading alone is enough, but not on its last runs only.
        for (runs, expected) in [(START_RUNS - 1, false), (START_RUNS, true)] {
            let mut m = Drive::default();
            m.run(
                1,
                Frame {
                    edge: true,
                    ..straight
                },
            );
            m.run(WINDOW - usize::from(runs), straight);
            m.m.heading = 21.;
            m.run(usize::from(runs) - 1, straight);
            assert_eq!(held(m, straight), expected);
        }
        // Turned early in the request and straight again since: not begun.
        let mut m = Drive::default();
        m.run(
            1,
            Frame {
                edge: true,
                ..RIGHT
            },
        );
        m.run(50, RIGHT);
        m.run(WINDOW - 51, straight);
        assert!(!held(m, straight));
        let mut done = waited(RIGHT);
        done.m.turned = 25.;
        assert!(!held(done, RIGHT));
        assert!(!held(waited(RIGHT), Frame { speed: 7., ..RIGHT }));
        assert!(!held(
            waited(RIGHT),
            Frame {
                intent: Intent::Unknown,
                ..RIGHT
            }
        ));
    }

    #[test]
    fn a_left_turn_is_done_after_twenty_degrees_to_the_left() {
        let yaw = |right_deg: f64| Frame {
            desire: 1,
            yaw_rate: Some(right_deg.to_radians()),
            ..RIGHT
        };
        let mut m = waited(yaw(0.));
        assert_eq!(m.run(1, yaw(0.)), Change::Retain(1));
        assert_eq!(m.run(20, yaw(10.1)), Change::Retain(1));
        assert_eq!(m.run(59, yaw(-10.1)), Change::Retain(1));
        assert_eq!(m.run(1, yaw(-10.1)), Change::Release);
    }

    /// The driver takes the lane on the right.
    fn moving() -> (Drive, Frame) {
        let car = Some(lane_move::Car {
            speed: 12.,
            wheel: -3.,
            torque: -300.,
            ..Default::default()
        });
        let f = Frame {
            desire: 0,
            intent: Intent::Ended,
            car,
            ..RIGHT
        };
        let mut m = Drive::default();
        m.m.view = Some(lane_move::View {
            line: [1.6, 1.4],
            edge: [9., 6.],
            over: [0.; 2],
            dashed: [true; 2],
        });
        (m, f)
    }

    fn nearer(m: &mut Drive, f: Frame) -> Change {
        let view = m.m.view.as_mut().unwrap();
        view.line = [view.line[0] + 0.025, view.line[1] - 0.025];
        view.over[1] = if view.line[1] < 1. { 0.99 } else { 0. };
        m.run(1, f)
    }

    #[test]
    fn the_model_is_told_once_of_a_lane_change_by_hand_and_forgets_it_after_the_line() {
        let (mut m, f) = moving();
        let changes: Vec<_> = (0..40).map(|_| nearer(&mut m, f)).collect();
        let told = changes
            .iter()
            .position(|c| *c != Change::Unchanged)
            .unwrap();
        assert_eq!(changes[told], Change::Pulse(4));
        assert_eq!(
            changes.iter().filter(|c| **c != Change::Unchanged).count(),
            1
        );
        assert!(m.m.holding());
        assert_eq!(m.m.fields(true)["direction"], Value::Integer(4));
        let q = changes[told].queue().unwrap();
        let at = q.chunks_exact(4).position(|b| b == 1_f32.to_ne_bytes());
        assert_eq!(at, Some(BEGUN_AT * CHANNELS + 4));
        // The model draws the lines of the new lane.
        m.m.view.as_mut().unwrap().line = [0.4, 2.6];
        assert_eq!(m.run(30, f), Change::Unchanged);
        assert_eq!(m.run(1, f), Change::Release);
        assert!(!m.m.holding());
    }

    #[test]
    fn a_request_takes_the_queue_over_from_a_lane_change_by_hand() {
        let (mut m, f) = moving();
        while nearer(&mut m, f) == Change::Unchanged {}
        // As `frame` has it: nothing by hand while something is asked for.
        let edge = Frame {
            edge: true,
            ..RIGHT
        };
        assert_eq!(m.run(1, edge), Change::Release);
        assert_eq!((m.m.direction, m.m.ticks), (2, 1));
        assert_eq!(m.run(WINDOW - 1, RIGHT), Change::Unchanged);
        assert_eq!(m.run(1, RIGHT), Change::Retain(2));
        // So does a turn that enters old, and a later edge of its latch.
        let hand = Frame {
            by_rule: true,
            ..edge
        };
        for (entered, change) in [(false, Change::Enter(2)), (true, Change::Replace)] {
            let (mut m, f) = moving();
            // Asked for by the same latch before the lane change.
            let f = Frame { by_rule: true, ..f };
            m.m.spent = entered;
            while nearer(&mut m, f) == Change::Unchanged {}
            assert_eq!(m.run(1, hand), change);
            assert!(change.drops_pulse());
            let left = if entered { 0 } else { 1 };
            let queue = change.queue().unwrap();
            assert_eq!(
                queue.chunks_exact(4).filter(|b| **b != [0; 4]).count(),
                left
            );
            assert_eq!(m.m.lane_side, None);
        }
        // A pulse waits for a run that reaches the model.
        let (mut m, f) = moving();
        let dropped = Frame { runs: false, ..f };
        for _ in 0..30 {
            assert_eq!(nearer(&mut m, dropped), Change::Unchanged);
        }
        assert_eq!(nearer(&mut m, f), Change::Pulse(4));
    }

    fn message(build: impl FnOnce(event::Builder<'_>)) -> Vec<u8> {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder<'_>>();
        root.set_log_mono_time(10_000_000_000);
        root.set_valid(true);
        build(root);
        capnp::serialize::write_message_to_words(&message)
    }

    /// The car publishes wheel and torque left positive, locationd the yaw
    /// rate right positive.
    #[test]
    fn published_signs_point_toward_the_turn() -> Result<(), Error> {
        for (side, left) in [(1, 1_f32), (2, -1.)] {
            for against in [false, true] {
                let car = message(|root| {
                    let mut car = root.init_car_state();
                    car.set_can_valid(true);
                    car.set_gear_shifter(GearShifter::Drive);
                    car.set_v_ego(2.);
                    car.set_lat_enabled(true);
                    car.set_blinker_lever(2);
                    car.set_turn_signal_driver_valid(true);
                    car.set_turn_signal_driver_direction(side);
                    car.set_steering_angle_deg(left * 30.);
                    car.set_steering_pressed(true);
                    car.set_steering_torque(if against { -300. } else { 300. } * left);
                    car.set_left_blindspot(side == 1);
                    car.set_right_blinker(side == 1);
                });
                let control = message(|root| {
                    let mut control = root.init_car_control();
                    control.set_lat_active(true);
                    control.init_actuators().set_steering_angle_deg(left * 12.);
                });
                let pose = message(|root| {
                    let mut pose = root.init_live_pose();
                    pose.set_inputs_o_k(true);
                    pose.set_sensors_o_k(true);
                    pose.set_posenet_o_k(true);
                    let mut angular = pose.init_angular_velocity_device();
                    angular.set_valid(true);
                    angular.set_z(left * -0.25);
                });
                let mut topics = Topics::new(crate::bus::TOPICS, Default::default())?;
                topics.update(10.01, &[car, control, pose])?;
                let inputs = Inputs::read(&topics)?;
                let mut helper = DesireHelper::default();
                helper.desire = side;
                helper.lever_turn = true;
                helper.gates.turn_allowed = true;
                helper.right.side_object_detected = side == 2;
                let at = |helper: &DesireHelper, now| {
                    frame(&inputs, &topics, helper, now, false, true, true)
                };
                let f = at(&helper, 10.02);
                assert_eq!((f.intent, f.against, f.wheel), (Intent::Turn, against, 30.));
                assert_eq!(f.yaw_rate, Some(if side == 2 { 0.25 } else { -0.25 }));
                assert_eq!(at(&helper, 10.07).intent, Intent::Unknown);
                assert!(!f.refused);
                helper.lane_change_refused = true;
                assert!(at(&helper, 10.02).refused);
                helper.lever_turn = false;
                assert_eq!(at(&helper, 10.02).intent, Intent::Ended);
                assert_eq!(f.car, None);
                helper.desire = 0;
                let car = at(&helper, 10.02).car.unwrap();
                let expected = lane_move::Car {
                    speed: 2.,
                    wheel: f64::from(left) * 30.,
                    torque: f64::from(if against { -300. * left } else { 300. * left }),
                    beside: [side == 1, side == 2],
                    lamp: [false, side == 1],
                };
                assert_eq!(car, expected);
                helper.right.side_object_detected = false;
                (helper.left.bsd_hold_counter, helper.right.bsd_hold_counter) = (1, 1);
                assert_eq!(at(&helper, 10.02).car.unwrap().beside, [true; 2]);
                assert_eq!(at(&helper, 10.07).car, None);
                helper.lane_change_state = State::Starting;
                assert_eq!(at(&helper, 10.02).car, None);
            }
        }
        Ok(())
    }

    #[test]
    fn the_planned_heading_is_read_3_9_s_ahead_and_toward_the_turn() -> Result<(), Error> {
        for (side, right) in [(1, -1_f32), (2, 1.)] {
            let mut z = [0_f32; 33];
            z[20] = right * 21_f32.to_radians();
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder<'_>>();
            root.set_valid(true);
            root.init_model_v2().init_orientation().set_z(&z[..])?;
            let mut m = TurnMemory {
                direction: side,
                ..Default::default()
            };
            m.observe(Some(message.get_root_as_reader()?), None);
            assert!((m.heading - 21.).abs() < 0.01);
            m.direction = 3 - side;
            m.observe(Some(message.get_root_as_reader()?), None);
            assert!((m.heading + 21.).abs() < 0.01);
            message.get_root::<event::Builder<'_>>()?.set_valid(false);
            m.observe(Some(message.get_root_as_reader()?), None);
            assert_eq!(m.heading.abs(), 0.);
        }
        Ok(())
    }

    #[test]
    fn the_lines_and_the_score_are_read_from_the_published_model() -> Result<(), Error> {
        let car = message(|root| {
            let mut car = root.init_car_state();
            car.set_v_ego(20.);
            car.set_left_lane_line(10);
            car.set_right_lane_line(21);
        });
        let mut topics = Topics::new(crate::bus::TOPICS, Default::default())?;
        topics.update(10.01, &[car])?;
        let inputs = Inputs::read(&topics)?;
        let model = |left: f32| {
            message(|root| {
                let mut model = root.init_model_v2();
                let (mut lines, mut n) = (model.reborrow().init_lane_lines(4), 0);
                for y in [left - 3.4, left, left + 3.4, left + 6.8] {
                    let mut line = lines.reborrow().get(n).init_y(33);
                    (0..33).for_each(|i| line.set(i, y));
                    n += 1;
                }
                model
                    .set_lane_line_probs(&[0.1_f32, 0.2, 0.3, 0.4][..])
                    .unwrap();
                model
                    .reborrow()
                    .init_orientation()
                    .set_z(&[0_f32; 33][..])
                    .unwrap();
                let mut meta = model.reborrow().init_meta();
                meta.set_desire_state(&[0_f32; 8][..]).unwrap();
                let mut edges = model.reborrow().init_road_edges(2);
                edges.reborrow().get(0).set_y(&[-6_f32][..]).unwrap();
                edges.get(1).set_y(&[5_f32][..]).unwrap();
            })
        };
        let mut m = TurnMemory::default();
        let mut observe = |left: f32| {
            let words = model(left);
            let reader = capnp::serialize::read_message(&words[..], Default::default())?;
            m.observe(Some(reader.get_root()?), Some(&inputs));
            Ok::<_, Error>(m.view)
        };
        let close = |a: f64, b: f64| (a - b).abs() < 1e-5;
        let seen = observe(-1.8)?.unwrap();
        assert!(close(seen.line[0], 1.8) && close(seen.line[1], 1.6));
        assert_eq!((seen.edge, seen.over), ([6., 5.], [0.; 2]));
        assert_eq!(seen.dashed, [true, false]);
        assert!(observe(-0.7)?.unwrap().over[0] > 0.);
        m.observe(None, Some(&inputs));
        assert_eq!(m.view, None);
        Ok(())
    }

    #[test]
    fn short_faults_do_not_drop_a_running_hold() {
        let mut m = waited(RIGHT);
        let unknown = Frame {
            intent: Intent::Unknown,
            ..RIGHT
        };
        for f in [
            RIGHT,
            Frame {
                against: true,
                ..RIGHT
            },
            unknown,
        ] {
            assert_eq!(m.run(4, f), Change::Retain(2));
            assert_eq!(m.run(1, RIGHT), Change::Retain(2));
        }
        // A dropped camera frame: no policy run, no shift, no write.
        assert_eq!(
            m.run(
                1,
                Frame {
                    runs: false,
                    ..RIGHT
                }
            ),
            Change::Unchanged
        );
        m.m.observe(None, None);
        assert_eq!(m.run(1, RIGHT), Change::Retain(2));
        assert_eq!(m.run(6, unknown), Change::Retain(2));
        assert_eq!(m.run(1, unknown), Change::Release);
    }

    #[test]
    fn the_driver_ends_the_hold() {
        for (runs, f) in [
            (
                5,
                Frame {
                    against: true,
                    ..RIGHT
                },
            ),
            (
                1,
                Frame {
                    intent: Intent::Ended,
                    ..RIGHT
                },
            ),
            (1, Frame { desire: 0, ..RIGHT }),
        ] {
            let mut m = waited(RIGHT);
            assert_eq!(m.run(1, RIGHT), Change::Retain(2));
            assert_eq!(m.run(runs, f), Change::Release);
        }
        let mut m = waited(RIGHT);
        assert_eq!(m.run(1, RIGHT), Change::Retain(2));
        let late = m.now + 0.4;
        assert_eq!(m.m.before(&Frame { now: late, ..RIGHT }), Change::Release);
    }

    #[test]
    fn a_dropped_frame_is_not_counted_and_a_pulse_on_it_is_lost() {
        let mut m = Drive::default();
        m.run(
            1,
            Frame {
                edge: true,
                runs: false,
                ..RIGHT
            },
        );
        assert_eq!(m.m.ticks, 0);
        m.run(
            1,
            Frame {
                edge: true,
                ..RIGHT
            },
        );
        m.run(10, RIGHT);
        m.run(
            1,
            Frame {
                runs: false,
                ..RIGHT
            },
        );
        assert_eq!(m.m.ticks, 11);
    }

    #[test]
    fn a_new_request_the_other_way_starts_its_own_five_seconds() {
        let mut m = waited(RIGHT);
        assert_eq!(m.run(1, RIGHT), Change::Retain(2));
        let left = Frame {
            desire: 1,
            edge: true,
            ..RIGHT
        };
        assert_eq!(m.run(1, left), Change::Release);
        assert_eq!((m.m.direction, m.m.ticks), (1, 1));
        assert_eq!(m.run(1, Frame { desire: 3, ..RIGHT }), Change::Unchanged);
        assert_eq!(m.m.direction, 0);
    }
}
