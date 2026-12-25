//! The turn-intent detector (`openpilot_desire::turn_intent`) stepped on
//! every published modelV2. A candidate goes to `DesireHelper::turn_intent`;
//! the next frame's update takes it or says why not (`Take`). `turnIntent`
//! log events show both, beside DesireHelper's own verdicts for that frame,
//! when the latch, hold reason or candidate changes and on every take.
//!
//! `hand_turn` follows on the same frame: a left turn begun by hand that the
//! detector gave up on takes the same way, logged with `hand`.
//!
//! On IONIQ 5 PE with native CD210 the separate turnIntentShadow event
//! summarizes a latch after it ends. It never feeds a candidate to the helper.
mod shadow;

use crate::Error;
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{event, jetlink_frame_status, x_y_z_t_data},
};
use openpilot_desire::{
    hand_turn::{Hand, HandTurn},
    helper::DesireHelper,
    turn_intent::{
        Car, Control, Frame, Left, Lever, Status, Step, Take, TurnIntent, CAR_MAX_AGE_S, GAP_S,
    },
};
use openpilot_logging::{log_site, producer::Logger, record::Record, Fields, Value};
use openpilot_messaging::state::State as Topics;

/// A radarState older than this counts as missing: four of its periods.
const RADAR_MAX_AGE_S: f64 = 0.2;

#[derive(Default)]
pub struct TurnIntentLog {
    detector: TurnIntent,
    hand: Option<HandTurn>,
    /// `turn_memory` can enter a request as an old one.
    known: bool,
    shadow: Option<shadow::Observer>,
    /// Direction, status and start of the last logged frame.
    last: Option<(u8, Status, u64)>,
}

impl TurnIntentLog {
    /// The comparison was trained only on this vehicle's native camera data.
    pub fn for_car(fingerprint: &str, model_id: &str) -> Self {
        let known =
            fingerprint == "HYUNDAI_IONIQ_5_PE" && model_id == crate::internal_model::CD210.id;
        Self {
            known,
            hand: known.then(HandTurn::default),
            shadow: known.then(shadow::Observer::default),
            ..Self::default()
        }
    }

    fn observe_shadow(
        &mut self,
        logger: &mut Logger,
        sample: Option<shadow::Sample>,
        embedding: Option<&[f32]>,
    ) {
        if let Some(report) = self
            .shadow
            .as_mut()
            .and_then(|s| s.update(sample, embedding))
        {
            if let Ok(record) =
                Record::event("turnIntentShadow", Vec::new(), shadow_fields(&report))
            {
                let _ = logger.emit(log_site!(), record);
            }
        }
    }

    /// Steps the detector on the modelV2 just published and hands a candidate
    /// to `helper`. `read` is when this frame's carState and carControl were
    /// taken from the SubMaster. A failure is dropped: observability must not
    /// interrupt the model loop.
    pub fn observe(
        &mut self,
        logger: &mut Logger,
        model: event::Reader<'_>,
        topics: &Topics,
        read: f64,
        helper: &mut DesireHelper,
        embedding: Option<&[f32]>,
    ) {
        // What this frame's update did with the previous frame's candidate.
        let take = helper.turn_intent_take;
        let Ok((frame, car)) = frame(model, topics, read, helper) else {
            self.observe_shadow(logger, None, None);
            return;
        };
        let seen = left(model, car).ok();
        self.detector.left = seen;
        let step = self.detector.update(&frame);
        if let Some(step) = step.filter(|step| step.candidate) {
            helper.turn_intent = Some((step.direction, frame.t));
            helper.rule_turn = self.known && step.direction == 1;
        }
        let by_hand = self
            .hand
            .as_mut()
            .is_some_and(|detector| detector.update(&frame, step, hand(model, topics, read).ok()));
        if by_hand {
            helper.turn_intent = Some((1, frame.t));
            helper.hand_turn = true;
        }
        let state = step.map(|step| (step.direction, step.status, step.start.to_bits()));
        // A candidate always turns the status to Emitted; a restart moves the start.
        if state != self.last || take.is_some() || by_hand {
            self.last = state;
            let mut fields = fields(&frame, step, helper, car, take);
            if let Some(seen) = seen.filter(|_| step.is_some_and(|step| step.direction == 1)) {
                fields.extend(
                    [
                        ("left_line", Value::Integer(seen.line.into())),
                        ("line_prob", Value::Float(seen.line_prob)),
                        ("edge_std", Value::Float(seen.edge_std)),
                        ("edge_far", Value::Float(seen.edge_far)),
                        ("turn_ahead", Value::Float(seen.turn_ahead)),
                    ]
                    .map(|(name, value)| (name.to_owned(), value)),
                );
            }
            if by_hand {
                fields.insert("hand".to_owned(), Value::Bool(true));
            }
            if let Ok(record) = Record::event("turnIntent", Vec::new(), fields) {
                let _ = logger.emit(log_site!(), record);
            }
        }
        if self.shadow.is_some() {
            // External inference never contributes vehicle-only votes either.
            // Require a native inference independently of the jetlink source tag.
            let sample = embedding
                .and(step)
                .and_then(|s| shadow_sample(model, &frame, s, car, helper));
            self.observe_shadow(logger, sample, embedding);
        }
    }
}

/// The extra observer only receives copies. There is no mutable helper, vehicle
/// command, parameter store, model input or control publisher on this path.
fn shadow_sample(
    model: event::Reader<'_>,
    f: &Frame,
    step: Step,
    car: car_state::Reader<'_>,
    helper: &DesireHelper,
) -> Option<shadow::Sample> {
    use openpilot_desire::types::State;
    if !helper.config.lever_turn_intent
        || car.get_can_timeout()
        || car.get_vehicle_sensors_invalid()
    {
        return None;
    }
    let event::ModelV2(data) = model.which().ok()? else {
        return None;
    };
    let data = data.ok()?;
    let z = data.get_orientation().ok()?.get_z().ok()?;
    let sign = if step.direction == 1 { 1. } else { -1. };

    Some(shadow::Sample {
        t: f.t,
        step,
        torque: sign * f64::from(car.get_steering_torque()),
        pressed: car.get_steering_pressed(),
        brake: car.get_brake_pressed(),
        gas: car.get_gas_pressed(),
        far: -sign * at(z, 20).to_degrees(),
        active: f.control.is_some_and(|c| c.lat_active),
        waiting: f.phase == State::PreLaneChange,
        changing: matches!(f.phase, State::Starting | State::Finishing),
        desire: f.desire,
        ignored: helper.blinker_ignore,
        allowed: helper.gates.turn_allowed,
        limit_kph: 3.6 * helper.config.latched_turn,
    })
}

/// One bounded summary per uninterrupted latch. The candidate times refer to
/// model publication, not to execution of a maneuver or to log delivery.
fn shadow_fields(r: &shadow::Report) -> Fields {
    let optional = |t: Option<f64>| t.map_or(Value::Null, Value::Float);
    let score = |m: shadow::Mark| optional(m.time.map(|_| m.score));
    let reason = |m: shadow::Mark| m.time.map_or(Value::Null, |_| Value::Text(m.reason.into()));
    [
        ("schema", Value::Integer(1)),
        ("revision", Value::Text(shadow::REVISION.into())),
        (
            "camera_revision",
            Value::Text(shadow::VISION_REVISION.into()),
        ),
        (
            "direction",
            Value::Text(if r.direction == 1 { "left" } else { "right" }.into()),
        ),
        ("start", Value::Float(r.start)),
        ("last", Value::Float(r.t)),
        ("score_frames", Value::Integer(r.eligibility.into())),
        ("original_at", optional(r.original)),
        ("peak_at", optional(r.peak.time)),
        ("peak_score", score(r.peak)),
        ("peak_gate", reason(r.peak)),
        ("signal_at", optional(r.signal.time)),
        ("signal_score", score(r.signal)),
        ("signal_gate", reason(r.signal)),
        ("intent_at", optional(r.intent.time)),
        ("intent_score", score(r.intent)),
        ("intent_check", reason(r.intent)),
        ("intent_checked_at", optional(r.intent.checked)),
        ("peak_support", optional(r.max_support)),
        ("support_at", optional(r.support.time)),
        ("support_score", score(r.support)),
        ("support_check", reason(r.support)),
        ("support_checked_at", optional(r.support.checked)),
        (
            "support_branch",
            r.support
                .time
                .map_or(Value::Null, |_| Value::Text(r.branch.into())),
        ),
        ("camera_frames", Value::Integer(r.camera_frames.into())),
        ("camera_peak", optional(r.camera_peak)),
        (
            "camera_branch",
            r.vision
                .time
                .map_or(Value::Null, |_| Value::Text(r.vision_branch.into())),
        ),
        ("camera_at", optional(r.vision.time)),
        ("camera_score", score(r.vision)),
        ("camera_check", reason(r.vision)),
        ("camera_checked_at", optional(r.vision.checked)),
        ("last_status", Value::Text(r.end.into())),
    ]
    .into_iter()
    .map(|(k, v)| (k.to_owned(), v))
    .collect()
}

/// rules.py's 60 ms carState/carControl merge, timed at drivingd's own read:
/// the model frame is published about 50 ms after it.
fn fresh(read: f64, stamp: u64) -> bool {
    stamp != 0 && (0. ..=CAR_MAX_AGE_S).contains(&(read - stamp as f64 * 1e-9))
}

fn at(values: capnp::primitive_list::Reader<'_, f32>, index: u32) -> f64 {
    values.try_get(index).map_or(f64::NAN, f64::from)
}

/// `y[0]` of a lane line or road edge; NaN when it is missing.
fn first_y(line: Option<x_y_z_t_data::Reader<'_>>) -> f64 {
    line.and_then(|line| line.get_y().ok())
        .map_or(f64::NAN, |y| at(y, 0))
}

fn frame<'a>(
    model: event::Reader<'_>,
    topics: &'a Topics,
    read: f64,
    helper: &DesireHelper,
) -> Result<(Frame, car_state::Reader<'a>), Error> {
    let event::ModelV2(data) = model.which()? else {
        return Err(Error::Contract("model output event"));
    };
    let data = data?;
    let (car_topic, control_topic) = (topics.topic("carState")?, topics.topic("carControl")?);
    let (event::CarState(car), event::CarControl(control)) =
        (car_topic.event()?.which()?, control_topic.event()?.which()?)
    else {
        return Err(Error::Contract("expected carState and carControl"));
    };
    let (car, control) = (car?, control?);
    let (lines, edges) = (data.get_lane_lines()?, data.get_road_edges()?);
    let probs = data.get_lane_line_probs()?;
    let desires = data.get_meta()?.get_desire_state()?;
    let car_fresh = fresh(read, car_topic.log_mono_time);
    let frame = Frame {
        t: model.get_log_mono_time() as f64 * 1e-9,
        model_valid: model.get_valid(),
        native: matches!(
            data.get_jetlink()?.get_source(),
            Ok(jetlink_frame_status::Source::Native)
        ),
        phase: helper.lane_change_state,
        desire: helper.desire,
        lines: [first_y(lines.try_get(1)), first_y(lines.try_get(2))],
        edges: [first_y(edges.try_get(0)), first_y(edges.try_get(1))],
        outer_probs: [at(probs, 0), at(probs, 3)],
        turn_probs: [at(desires, 1), at(desires, 2)],
        heading: at(data.get_orientation()?.get_z()?, 16),
        car: car_fresh.then(|| Car {
            can_valid: car.get_can_valid(),
            drive: car.get_gear_shifter() == Ok(car_state::GearShifter::Drive),
            trailer: car.get_trailer_connected(),
            v_ego: car.get_v_ego().into(),
            steering_angle_deg: car.get_steering_angle_deg().into(),
            blinker_lever: car.get_blinker_lever(),
        }),
        control: fresh(read, control_topic.log_mono_time).then(|| Control {
            valid: control_topic.valid,
            lat_active: control.get_lat_active(),
        }),
        // The Kick's CRC-checked 0x3C1 direction (fresh within 0.35 s when
        // card read it); carState has no lever frame time for the 320 ms bound.
        lever: (car_fresh && car.get_turn_signal_driver_valid()).then(|| Lever {
            direction: car.get_turn_signal_driver_direction(),
            position: car.get_blinker_lever(),
        }),
    };
    Ok((frame, car))
}

/// What lies left of the car, with this frame's model and carState.
fn left(model: event::Reader<'_>, car: car_state::Reader<'_>) -> Result<Left, Error> {
    let event::ModelV2(data) = model.which()? else {
        return Err(Error::Contract("model output event"));
    };
    let data = data?;
    let edge = data
        .get_road_edges()?
        .try_get(0)
        .ok_or(Error::Contract("left road edge"))?
        .get_y()?;
    let ahead = data.get_meta()?.get_desire_prediction()?;
    Ok(Left {
        line: car.get_left_lane_line(),
        line_prob: at(data.get_lane_line_probs()?, 1),
        edge_std: at(data.get_road_edge_stds()?, 0),
        edge_far: at(edge, 16) - at(edge, 4),
        // Turn left, 2 s and 8 s ahead: rows 0 and 3 of eight desires.
        turn_ahead: at(ahead, 1).max(at(ahead, 25)),
    })
}

fn hand(model: event::Reader<'_>, topics: &Topics, read: f64) -> Result<Hand, Error> {
    let event::ModelV2(data) = model.which()? else {
        return Err(Error::Contract("model output event"));
    };
    let event::CarState(car) = topics.topic("carState")?.event()?.which()? else {
        return Err(Error::Contract("expected carState"));
    };
    let event::CarControl(control) = topics.topic("carControl")?.event()?.which()? else {
        return Err(Error::Contract("expected carControl"));
    };
    let radar = topics.topic("radarState")?;
    let age = read - radar.log_mono_time as f64 * 1e-9;
    let event::RadarState(leads) = radar.event()?.which()? else {
        return Err(Error::Contract("expected radarState"));
    };
    let (car, lead) = (car?, leads?.get_lead_one()?);
    Ok(Hand {
        pressed: car.get_steering_pressed(),
        torque: car.get_steering_torque().into(),
        command_deg: control?.get_actuators()?.get_steering_angle_deg().into(),
        lead_m: if !radar.valid || !(0. ..=RADAR_MAX_AGE_S).contains(&age) {
            f64::NAN
        } else if lead.get_status() {
            lead.get_d_rel().into()
        } else {
            f64::INFINITY
        },
        plan_deg: -at(data?.get_orientation()?.get_z()?, 20).to_degrees(),
    })
}

fn fields(
    frame: &Frame,
    step: Option<Step>,
    helper: &DesireHelper,
    car: car_state::Reader<'_>,
    take: Option<Take>,
) -> Fields {
    let direction = match step.map_or(0, |step| step.direction) {
        1 => "left",
        2 => "right",
        _ => "none",
    };
    let gates = helper.gates;
    let mut fields: Fields = [
        ("t", Value::Float(frame.t)),
        ("direction", Value::Text(direction.into())),
        (
            "status",
            Value::Text(step.map_or("none", |step| step.status.name()).into()),
        ),
        ("phase", Value::Text(format!("{:?}", frame.phase))),
        ("desire", Value::Integer(frame.desire.into())),
        // DesireHelper's verdicts on this frame, logged and never changed.
        ("blocked", Value::Bool(gates.blocked)),
        ("vehicle_ready", Value::Bool(gates.vehicle_ready)),
        ("turn_allowed", Value::Bool(gates.turn_allowed)),
        ("blinker_ignore", Value::Bool(helper.blinker_ignore)),
        ("steering_pressed", Value::Bool(car.get_steering_pressed())),
        // Context only, never the turn answer.
        ("cruise_cancel", Value::Bool(car.get_cruise_cancel_state())),
    ]
    .into_iter()
    .map(|(name, value)| (name.to_owned(), value))
    .collect();
    let extra = match step {
        Some(step) => vec![
            ("candidate", Value::Bool(step.candidate)),
            (
                "branch",
                Value::Text(if step.long { "B" } else { "A" }.into()),
            ),
            ("start", Value::Float(step.start)),
            ("hold", Value::Float(step.hold)),
            ("speed", Value::Float(step.speed)),
            ("dv", Value::Float(step.delta)),
            ("angle", Value::Float(step.angle)),
            ("near", Value::Float(step.near)),
            ("room", Value::Float(step.room)),
            ("outer", Value::Float(step.outer)),
            ("yaw", Value::Float(step.yaw)),
            ("prob", Value::Float(step.prob)),
        ],
        // Why nothing is latched: the validated lever as read, if any.
        None => vec![
            (
                "lever",
                frame
                    .lever
                    .map_or(Value::Null, |lever| Value::Integer(lever.direction.into())),
            ),
            (
                "blinker_lever",
                Value::Integer(car.get_blinker_lever().into()),
            ),
        ],
    };
    fields.extend(
        extra
            .into_iter()
            .map(|(name, value)| (name.to_owned(), value)),
    );
    // On the frame after a candidate: whether this update applied it, or why not.
    if let Some(take) = take {
        fields.extend([
            ("applied".to_owned(), Value::Bool(take == Take::Applied)),
            ("take".to_owned(), Value::Text(take.name().into())),
        ]);
    }
    fields
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::message::Builder;

    fn topics(lever_valid: bool) -> Result<Topics, Error> {
        let mut car = Builder::new_default();
        let mut root = car.init_root::<event::Builder<'_>>();
        root.set_log_mono_time(10_000_000_000);
        root.set_valid(true);
        let mut cs = root.init_car_state();
        cs.set_can_valid(true);
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        cs.set_v_ego(5.);
        cs.set_blinker_lever(2);
        cs.set_turn_signal_driver_valid(lever_valid);
        cs.set_turn_signal_driver_direction(2);
        let mut control = Builder::new_default();
        let mut root = control.init_root::<event::Builder<'_>>();
        root.set_log_mono_time(10_005_000_000);
        root.set_valid(true);
        root.init_car_control().set_lat_active(true);
        let mut state = Topics::new(&["carState", "carControl"], Default::default())?;
        state.update(
            10.01,
            &[
                capnp::serialize::write_message_to_words(&car),
                capnp::serialize::write_message_to_words(&control),
            ],
        )?;
        Ok(state)
    }

    #[test]
    fn the_hand_reads_torque_command_and_a_fresh_lead() -> Result<(), Error> {
        let mut heading = [0_f32; 33];
        heading[20] = -25_f32.to_radians();
        let mut message = Builder::new_default();
        message
            .init_root::<event::Builder<'_>>()
            .init_model_v2()
            .init_orientation()
            .set_z(&heading[..])?;
        let model = message.get_root_as_reader::<event::Reader<'_>>()?;
        let mut car = Builder::new_default();
        let mut cs = car.init_root::<event::Builder<'_>>().init_car_state();
        cs.set_steering_pressed(true);
        cs.set_steering_torque(420.);
        let mut control = Builder::new_default();
        control
            .init_root::<event::Builder<'_>>()
            .init_car_control()
            .init_actuators()
            .set_steering_angle_deg(-8.);
        for (lead, valid, read, expected) in [
            (true, true, 10.1, Some(14.)),
            (false, true, 10.1, Some(f64::INFINITY)),
            (true, true, 10.3, None),
            (true, false, 10.1, None),
        ] {
            let mut radar = Builder::new_default();
            let mut root = radar.init_root::<event::Builder<'_>>();
            root.set_log_mono_time(10_000_000_000);
            root.set_valid(valid);
            let mut one = root.init_radar_state().init_lead_one();
            one.set_status(lead);
            one.set_d_rel(14.);
            let mut state = Topics::new(
                &["carState", "carControl", "radarState"],
                Default::default(),
            )?;
            state.update(
                10.01,
                &[&car, &control, &radar].map(capnp::serialize::write_message_to_words),
            )?;
            let got = hand(model, &state, read)?;
            assert!((got.plan_deg - 25.).abs() < 1e-4);
            assert_eq!(
                (got.pressed, got.torque, got.command_deg),
                (true, 420., -8.)
            );
            assert_eq!(Some(got.lead_m).filter(|lead| !lead.is_nan()), expected);
        }
        // Without radarState there is no hand input, so nothing is asked.
        assert!(hand(model, &topics(true)?, 10.03).is_err());
        Ok(())
    }

    #[test]
    fn the_frame_reads_the_published_model_and_fresh_car_inputs() -> Result<(), Error> {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder<'_>>();
        root.set_log_mono_time(10_050_000_000);
        root.set_valid(true);
        let mut model = root.init_model_v2();
        let mut lanes = model.reborrow().init_lane_lines(4);
        for i in 0..4 {
            lanes.reborrow().get(i).set_y(&[i as f32 - 1.5][..])?;
        }
        let mut edges = model.reborrow().init_road_edges(2);
        edges.reborrow().get(0).set_y(&[-4_f32][..])?;
        edges.get(1).set_y(&[3_f32][..])?;
        model
            .reborrow()
            .set_lane_line_probs(&[0.1, 0.9, 0.9, 0.2][..])?;
        let heading: Vec<f32> = (0..33).map(|i| i as f32 * 0.01).collect();
        model.reborrow().init_orientation().set_z(&heading[..])?;
        model
            .reborrow()
            .init_meta()
            .set_desire_state(&[0., 0.3, 0.6, 0., 0., 0., 0., 0.][..])?;
        model.init_jetlink();
        let (mut edge, mut ahead) = ([0_f32; 33], [0_f32; 32]);
        (edge[4], edge[16], ahead[1], ahead[25]) = (-4., -12., 0.02, 0.05);
        let mut second = Builder::new_default();
        let mut seen = second.init_root::<event::Builder<'_>>().init_model_v2();
        seen.reborrow().init_road_edges(2).get(0).set_y(&edge[..])?;
        seen.reborrow().set_road_edge_stds(&[2_f32, 1.][..])?;
        seen.reborrow()
            .set_lane_line_probs(&[0.1_f32, 0.9, 0.8, 0.2][..])?;
        seen.init_meta().set_desire_prediction(&ahead[..])?;
        let mut white = Builder::new_default();
        let mut cs = white.init_root::<car_state::Builder<'_>>();
        cs.set_left_lane_line(21);
        assert_eq!(
            left(second.get_root_as_reader()?, cs.into_reader())?,
            Left {
                line: 21,
                line_prob: 0.9_f32.into(),
                edge_std: 2.,
                edge_far: -8.,
                turn_ahead: 0.05_f32.into(),
            }
        );
        let helper = DesireHelper::default();
        let reader = message.get_root_as_reader::<event::Reader<'_>>()?;
        let fresh_topics = topics(true)?;
        let (current, car_reader) = frame(reader, &fresh_topics, 10.03, &helper)?;
        assert!((current.t - 10.05).abs() < 1e-9);
        assert_eq!((current.lines, current.edges), ([-0.5, 0.5], [-4., 3.]));
        assert_eq!(current.outer_probs, [0.1_f32, 0.2].map(f64::from));
        assert_eq!(current.turn_probs, [0.3_f32, 0.6].map(f64::from));
        assert_eq!(current.heading, f64::from(heading[16]));
        assert!(current.native && current.model_valid);
        assert_eq!(
            current.car.map(|car| (car.drive, car.blinker_lever)),
            Some((true, 2))
        );
        assert_eq!(
            current.control.map(|control| control.lat_active),
            Some(true)
        );
        assert_eq!(
            current.lever,
            Some(Lever {
                direction: 2,
                position: 2
            })
        );
        // Shadow observation never writes a candidate into the real helper.
        assert!(TurnIntentLog::default().shadow.is_none());
        assert!(TurnIntentLog::for_car("other", "cd210").shadow.is_none());
        assert!(TurnIntentLog::for_car("HYUNDAI_IONIQ_5_PE", "cd210")
            .shadow
            .is_some());
        assert!(TurnIntentLog::for_car("HYUNDAI_IONIQ_5_PE", "cheddar")
            .shadow
            .is_none());
        for (car, model, on) in [
            ("HYUNDAI_IONIQ_5_PE", "cd210", true),
            ("HYUNDAI_IONIQ_5_PE", "cheddar", false),
            ("other", "cd210", false),
        ] {
            assert_eq!(TurnIntentLog::for_car(car, model).hand.is_some(), on);
        }
        let mut comparison = DesireHelper::default();
        let mut detector = TurnIntent::default();
        let s = detector.update(&current).expect("latched physical lever");
        comparison.config.lever_turn_intent = false;
        assert!(shadow_sample(reader, &current, s, car_reader, &comparison).is_none());
        comparison.config.lever_turn_intent = true;
        let right = shadow_sample(reader, &current, s, car_reader, &comparison)
            .expect("available for this sensor frame");
        assert_eq!(right.far, f64::from(heading[20]).to_degrees());
        assert_eq!(comparison.turn_intent, None);
        assert_eq!(comparison.desire, 0);

        // carState 70 ms old when read: car, lever and the 65 ms carControl are missing.
        let (stale, _) = frame(reader, &fresh_topics, 10.07, &helper)?;
        assert_eq!((stale.car, stale.control, stale.lever), (None, None, None));
        // Without the Kick's verified lever there is no direction.
        let (unverified, _) = frame(reader, &topics(false)?, 10.03, &helper)?;
        assert!(unverified.car.is_some() && unverified.lever.is_none());
        Ok(())
    }
}
