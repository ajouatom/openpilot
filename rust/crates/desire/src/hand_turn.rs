//! A left turn the driver has begun by hand, with the left lever latched.
//! `turn_intent` decides before the turn and gives up once the wheel is at
//! 25 deg; the model then plans straight on for up to 0.9 s while the driver
//! turns alone (06_dev/left_turn_20261225/hand).
//!
//! Below 30 km/h the driver also moves over a lane by hand with the lever
//! latched, with up to 73 deg of wheel and the same torque. Those moves had a
//! lane on the left or a car just ahead, or were already at the line, and the
//! model planned on straight. So a request comes early where nothing speaks
//! for a lane move, and otherwise once the model plans the turn as well.
//!
//! The request must not enter the model as a new one: it would drop the turn
//! it is following and plan a fresh, wider one. `turn_memory` enters it old.
use crate::turn_intent::{Frame, Status, Step, GAP_S};
use std::collections::VecDeque;

/// `Desire::LaneChangeLeft`: a lane change that runs gives way to the turn.
const LANE_CHANGE_LEFT: u8 = 3;
const MIN_KPH: f64 = 3.;
/// BlinkerLatchedTurn may set less.
const MAX_KPH: f64 = 50.;
/// The steer begins.
const MIN_DEG: f64 = 15.;
/// openpilot steers no farther.
const MAX_DEG: f64 = 175.;
/// The driver turns this much more than openpilot asks: on a bend that
/// openpilot steers itself a hand on the wheel is no turn.
const BEYOND_COMMAND_DEG: f64 = 10.;

/// Early: the wheel moves this fast over `RATE_FRAMES`, up to this angle.
const RATE_DPS: f64 = 40.;
const RATE_FRAMES: usize = 4;
const EARLY_MAX_DEG: f64 = 100.;
/// Closer to the left line the car is moving over.
const NEAR_M: f64 = 1.15;
/// No lane on the left over the `WINDOW_S` before the wheel passed
/// `MIN_DEG`, as the steer itself hides its line, and no car ahead to go
/// round from then on.
const WINDOW_S: f64 = 2.;
const STRAIGHT_MIN: usize = 20;
/// A longer steer is not a turn that begins.
const STEER_MAX_S: f64 = 10.;
const OUTER_MAX: f64 = 0.3;
/// Every lane move round a car had it within 10 m.
const LEAD_M: f64 = 12.;

/// Late: the model's own heading 3.9 s ahead.
const PLAN_DEG: f64 = 20.;

/// What the driver and the road ahead add to a `Frame`; NaN when missing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hand {
    pub pressed: bool,
    /// Left positive.
    pub torque: f64,
    /// carControl's steering angle request, left positive.
    pub command_deg: f64,
    /// Infinite without a car ahead.
    pub lead_m: f64,
    /// The model's heading 3.9 s ahead, degrees, left positive.
    pub plan_deg: f64,
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    t: f64,
    angle: f64,
    outer: f64,
    lead: f64,
}

#[derive(Debug, Default)]
pub struct HandTurn {
    window: VecDeque<Sample>,
    /// Last frame with the wheel below `MIN_DEG`.
    straight: f64,
    /// Asked in this latch, until the lever is read out of the detent.
    asked: bool,
}

impl HandTurn {
    /// Steps one published model frame after `TurnIntent::update`, which gives
    /// `step` for a verified latched lever. True on the latch's one request.
    pub fn update(&mut self, f: &Frame, step: Option<Step>, hand: Option<Hand>) -> bool {
        let angle = f.car.map_or(f64::NAN, |car| car.steering_angle_deg);
        if self
            .window
            .back()
            .is_some_and(|last| !(0. ..=GAP_S).contains(&(f.t - last.t)))
        {
            self.window.clear();
        }
        if self.window.is_empty() || angle < MIN_DEG {
            self.straight = f.t;
        }
        self.window.push_back(Sample {
            t: f.t,
            angle,
            outer: f.outer_probs[0],
            lead: hand.map_or(f64::NAN, |hand| hand.lead_m),
        });
        let from = (self.straight - WINDOW_S).max(f.t - STEER_MAX_S);
        while self.window.front().is_some_and(|s| s.t < from) {
            self.window.pop_front();
        }
        if f.car.is_some_and(|car| car.blinker_lever != 2) {
            self.asked = false;
        }
        let by_hand = step.zip(hand).filter(|(step, hand)| {
            step.direction == 1
                && step.status != Status::Emitted
                && f.control.is_some_and(|control| control.lat_active)
                && matches!(f.desire, 0 | LANE_CHANGE_LEFT)
                && (MIN_KPH..=MAX_KPH).contains(&step.speed)
                && hand.pressed
                && hand.torque > 0.
                && (MIN_DEG..=MAX_DEG).contains(&angle)
                && angle - hand.command_deg >= BEYOND_COMMAND_DEG
        });
        // This frame's distance: `Step::near`, a 0.3 s median, still read 1.36 m
        // with the car on the line (58/10+9).
        let early = by_hand.is_some()
            && angle <= EARLY_MAX_DEG
            && self.quick()
            && -f.lines[0] >= NEAR_M
            && self.clear();
        let late = by_hand.is_some_and(|(_, hand)| hand.plan_deg >= PLAN_DEG);
        let ask = !self.asked && (early || late);
        self.asked |= ask;
        ask
    }

    /// The wheel still turns left, fast.
    fn quick(&self) -> bool {
        let back = |frames: usize| self.window.iter().rev().nth(frames);
        let (Some(now), Some(last), Some(first)) = (back(0), back(1), back(RATE_FRAMES)) else {
            return false;
        };
        now.angle >= last.angle && now.angle - first.angle >= RATE_DPS * (now.t - first.t)
    }

    fn clear(&self) -> bool {
        let straight = || self.window.iter().filter(|s| s.angle < MIN_DEG);
        let no_lane = straight().filter(|s| s.outer < OUTER_MAX).count();
        straight().count() >= STRAIGHT_MIN
            && 2 * no_lane > straight().count()
            && self.window.iter().all(|s| s.lead > LEAD_M)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        helper::DesireHelper,
        turn_intent::{Car, Control, Lever, Take, TurnIntent},
        types::{Input, State},
    };

    fn t(i: usize) -> f64 {
        1000. + i as f64 * 0.05
    }

    /// 40 frames straight on, then the hand turns 4 deg a frame.
    const START: usize = 40;

    fn wheel(i: usize) -> f64 {
        4. * i.saturating_sub(START) as f64
    }

    /// The first frame at 15 deg or more.
    const ASKED: usize = START + 4;

    /// The left lever latched at 20 km/h with a wide opening on the left, which
    /// `TurnIntent` refuses.
    fn frame(i: usize) -> (Frame, Hand) {
        let frame = Frame {
            t: t(i),
            model_valid: true,
            native: true,
            phase: State::Off,
            desire: 0,
            lines: [-1.6, 1.6],
            edges: [-6.6, 3.],
            outer_probs: [0.05; 2],
            turn_probs: [0.; 2],
            heading: 0.,
            car: Some(Car {
                can_valid: true,
                drive: true,
                trailer: false,
                v_ego: 20. / 3.6,
                steering_angle_deg: wheel(i),
                blinker_lever: 2,
            }),
            control: Some(Control {
                valid: true,
                lat_active: true,
            }),
            lever: Some(Lever {
                direction: 1,
                position: 2,
            }),
        };
        let hand = Hand {
            pressed: wheel(i) > 0.,
            torque: 450.,
            command_deg: 0.,
            lead_m: f64::INFINITY,
            plan_deg: 0.,
        };
        (frame, hand)
    }

    fn asked(change: impl Fn(usize, &mut Frame, &mut Hand)) -> Vec<usize> {
        let (mut intent, mut detector) = (TurnIntent::default(), HandTurn::default());
        (0..140)
            .filter(|&i| {
                let (mut f, mut hand) = frame(i);
                change(i, &mut f, &mut hand);
                let step = intent.update(&f);
                detector.update(&f, step, Some(hand))
            })
            .collect()
    }

    #[test]
    fn a_left_turn_begun_by_hand_asks_once_per_latch() {
        assert_eq!(asked(|_, _, _| {}), [ASKED]);
        // The lever comes 0.1 s before that, and a waiting lane change is no obstacle.
        assert_eq!(
            asked(|i, f, _| {
                f.phase = State::PreLaneChange;
                if i < ASKED - 2 {
                    f.lever = None;
                    f.car.as_mut().unwrap().blinker_lever = 0;
                }
            }),
            [ASKED]
        );
        // The wheel goes back and round again with the lever still latched,
        // even over a stretch of stale carState.
        let twice = |i: usize, f: &mut Frame| {
            let car = f.car.as_mut().unwrap();
            car.steering_angle_deg = wheel(if i < 70 { i } else { i - 50 });
        };
        assert_eq!(asked(|i, f, _| twice(i, f)), [ASKED]);
        assert_eq!(
            asked(|i, f, _| {
                twice(i, f);
                if (68..70).contains(&i) {
                    (f.car, f.lever) = (None, None);
                }
            }),
            [ASKED]
        );
        // A new latch may ask again.
        assert_eq!(
            asked(|i, f, _| {
                twice(i, f);
                if i == 70 {
                    f.car.as_mut().unwrap().blinker_lever = 0;
                }
            }),
            [ASKED, ASKED + 50]
        );
    }

    type Change = fn(usize, &mut Frame, &mut Hand);

    /// Nothing asks here, not even with the turn in the model's own plan.
    #[test]
    fn a_hand_that_does_not_begin_a_left_turn_asks_nothing() {
        let cases: [(&str, Change); 18] = [
            ("lever off", |_, f, _| {
                f.car.as_mut().unwrap().blinker_lever = 0
            }),
            ("one-touch", |_, f, _| {
                f.car.as_mut().unwrap().blinker_lever = 1;
                f.lever.as_mut().unwrap().position = 1;
            }),
            ("unverified lever", |_, f, _| f.lever = None),
            ("right lever", |_, f, _| {
                f.lever.as_mut().unwrap().direction = 2
            }),
            ("right turn", |i, f, h| {
                f.lever.as_mut().unwrap().direction = 2;
                f.car.as_mut().unwrap().steering_angle_deg = -wheel(i);
                h.torque = -450.;
            }),
            ("torque to the right", |_, _, h| h.torque = -450.),
            ("no hand", |_, _, h| h.pressed = false),
            ("not in D", |_, f, _| f.car.as_mut().unwrap().drive = false),
            ("trailer", |_, f, _| f.car.as_mut().unwrap().trailer = true),
            ("no steering assist", |_, f, _| {
                f.control.as_mut().unwrap().lat_active = false
            }),
            ("a change to the right", |_, f, _| {
                (f.phase, f.desire) = (State::Starting, 4)
            }),
            ("a desire already", |_, f, _| f.desire = 1),
            ("too fast", |_, f, _| {
                f.car.as_mut().unwrap().v_ego = 51. / 3.6
            }),
            ("standing", |_, f, _| f.car.as_mut().unwrap().v_ego = 0.),
            ("a lane move of 14 deg", |i, f, _| {
                f.car.as_mut().unwrap().steering_angle_deg = wheel(i).min(14.)
            }),
            ("openpilot turns too", |i, _, h| {
                h.command_deg = wheel(i) - 9.
            }),
            ("no command", |_, _, h| h.command_deg = f64::NAN),
            ("no wheel", |_, f, _| {
                f.car.as_mut().unwrap().steering_angle_deg = f64::NAN
            }),
        ];
        for (name, change) in cases {
            for plan in [0., 40.] {
                let asked = asked(|i, f, h| {
                    h.plan_deg = plan;
                    change(i, f, h)
                });
                assert!(asked.is_empty(), "{name}, plan {plan}");
            }
        }
        // The rule before the turn has asked in this latch: 3 m of road.
        assert!(asked(|_, f, _| f.edges[0] = -4.6).is_empty());
    }

    /// What a lane move by hand looks like holds the early request back, and
    /// the model's plan of the turn overrules it.
    #[test]
    fn a_possible_lane_move_waits_for_the_model_to_plan_the_turn() {
        let cases: [(&str, Change); 9] = [
            ("a slow hand", |i, f, _| {
                f.car.as_mut().unwrap().steering_angle_deg = wheel(i) * 0.45
            }),
            ("a wheel coming back", |i, f, _| {
                f.car.as_mut().unwrap().steering_angle_deg = match wheel(i) {
                    w if w < 12. => w,
                    w => 200. - w,
                };
            }),
            ("at the left line", |_, f, _| f.lines[0] = -1.),
            ("onto the left line with the steer", |i, f, _| {
                if i >= ASKED {
                    f.lines[0] = -0.6
                }
            }),
            ("no line", |_, f, _| f.lines[0] = f64::NAN),
            ("a lane on the left", |i, f, _| {
                // The steer itself hides the outer line (70/2+52).
                f.outer_probs[0] = if wheel(i) > 0. { 0.02 } else { 0.35 }
            }),
            ("a car ahead", |i, _, h| {
                // Out of the radar's sight once the car swings out.
                if wheel(i) < 12. {
                    h.lead_m = 11.
                }
            }),
            ("no radar", |_, _, h| h.lead_m = f64::NAN),
            ("a model gap", |i, f, _| {
                if i >= ASKED - 1 {
                    f.t += 0.2
                }
            }),
        ];
        for (name, change) in cases {
            assert!(asked(change).is_empty(), "{name}");
            for (plan, times) in [(19., 0), (21., 1), (f64::NAN, 0)] {
                let asked = asked(|i, f, h| {
                    h.plan_deg = plan;
                    change(i, f, h)
                });
                assert_eq!(asked.len(), times, "{name}, plan {plan}");
            }
        }
    }

    /// drivingd's loop with the real helper at 32 km/h, where a latch alone
    /// changes lanes as soon as the left side opens.
    fn drive(hand_on: bool, opens: usize) -> Vec<(State, u8, Option<Take>)> {
        let mut helper = DesireHelper::new(false, None);
        helper.config.latched_turn = 50. / 3.6;
        helper.config.lever_turn_intent = true;
        let (mut intent, mut detector) = (TurnIntent::default(), HandTurn::default());
        (0..90)
            .map(|i| {
                let (mut f, hand) = frame(i);
                let mut input = Input::default();
                input.indicator.now = f.t;
                input.lane_change_prob = 1.;
                if i < opens {
                    for y in [
                        &mut input.model.lane_lines[0],
                        &mut input.model.road_edges[0],
                    ] {
                        y.fill(-2.);
                    }
                    input.model.lane_line_probs[0] = 0.;
                }
                let car = &mut input.car;
                car.v_ego = 32. / 3.6;
                (car.blinker_lever, car.left_blinker) = (2, true);
                (
                    car.turn_signal_driver_valid,
                    car.turn_signal_driver_direction,
                ) = (true, 1);
                car.steering_angle_deg = wheel(i);
                (car.steering_pressed, car.steering_torque) = (hand.pressed, hand.torque);
                let config = helper.config.clone();
                helper
                    .update(&input, move || config.clone(), |_| None)
                    .unwrap();
                (f.phase, f.desire) = (helper.lane_change_state, helper.desire);
                f.car.as_mut().unwrap().v_ego = input.car.v_ego;
                let step = intent.update(&f);
                if detector.update(&f, step, Some(hand)) && hand_on {
                    helper.turn_intent = Some((1, f.t));
                    helper.hand_turn = true;
                }
                assert_eq!(helper.turn_by_hand, helper.lever_turn);
                (
                    helper.lane_change_state,
                    helper.desire,
                    helper.turn_intent_take,
                )
            })
            .collect()
    }

    #[test]
    fn a_waiting_or_running_lane_change_becomes_the_turn() {
        // The left side opens after the request, or long before the steer.
        for (opens, before) in [
            (ASKED + 1, (State::PreLaneChange, 0)),
            (START - 10, (State::Starting, 3)),
        ] {
            let states = drive(true, opens);
            assert!(states[START..=ASKED].iter().all(|s| (s.0, s.1) == before));
            assert_eq!(states[ASKED + 1], (State::Off, 1, Some(Take::Applied)));
            assert!(states[ASKED + 2..]
                .iter()
                .all(|s| *s == (State::Off, 1, None)));
        }
        // Without the request that change runs on.
        let states = drive(false, START - 10);
        assert!(states[START..]
            .iter()
            .all(|s| s.0 != State::Off && s.1 == 3));
    }
}
