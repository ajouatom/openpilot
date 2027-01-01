//! The turn-intent detector (`openpilot_desire::turn_intent`) stepped on
//! every published modelV2. A candidate goes to `DesireHelper::turn_intent`;
//! the next frame's update takes it or says why not (`Take`). `turnIntent`
//! log events show both, beside DesireHelper's own verdicts for that frame,
//! when the latch, hold reason or candidate changes and on every take.
//!
//! On IONIQ 5 PE a learned score (`score`) decides on the left where native
//! CD210 answers the frame, the rules where an eGPU does. The separate
//! turnIntentShadow event summarizes a latch after it ends. That one never
//! feeds a candidate to the helper.
mod score;
mod shadow;

use crate::Error;
use openpilot_cereal::{
    car_capnp::car_state,
    log_capnp::{event, jetlink_frame_status, x_y_z_t_data},
};
use openpilot_desire::{
    helper::DesireHelper,
    turn_intent::{
        Car, Control, Frame, Left, Lever, Status, Step, Take, TurnIntent, CAR_MAX_AGE_S, GAP_S,
    },
};
use openpilot_logging::{log_site, producer::Logger, record::Record, Fields, Value};
use openpilot_messaging::state::State as Topics;

/// A radarState older than this counts as missing: four of its periods.
const RADAR_MAX_AGE_S: f64 = 0.2;
/// Above it the left line is in sight.
const LINE_SEEN: f64 = 0.25;
/// Nothing is asked on the left.
const UNKNOWN: Left = Left {
    score: f64::NAN,
    plan_deg: f64::NAN,
    lane: true,
    beside: true,
};

#[derive(Default)]
pub struct TurnIntentLog {
    detector: TurnIntent,
    /// Only where it was learned; `turn_memory` can enter a request as an old
    /// one there too.
    score: Option<score::Score>,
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
            score: known.then(score::Score::default),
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
    /// interrupt the model loop. `embedding` is there only for a frame that the
    /// native model answered.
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
        let seen = self.score.as_mut().and_then(|score| {
            if embedding.is_none() {
                score.skip(frame.t, frame.car.map_or(f64::NAN, |car| car.v_ego));
                return None;
            }
            Some(left(score, model, topics, read, &frame, car, helper).unwrap_or(UNKNOWN))
        });
        self.detector.left = seen;
        let step = self.detector.update(&frame);
        if let Some(step) = step.filter(|step| step.candidate) {
            // Also without a score for this frame: a car beside stops this car's left turn.
            hand_over(helper, step.direction, frame.t, self.score.is_some());
        }
        let state = step.map(|step| (step.direction, step.status, step.start.to_bits()));
        // The next frame's take logs a candidate; a restart moves the start.
        if state != self.last || take.is_some() {
            self.last = state;
            let mut fields = fields(&frame, step, helper, car, take);
            if let Some(seen) = seen.filter(|_| step.is_some_and(|step| step.direction == 1)) {
                fields.extend(
                    [
                        ("score", Value::Float(seen.score)),
                        ("plan", Value::Float(seen.plan_deg)),
                        ("lane", Value::Bool(seen.lane)),
                        ("beside", Value::Bool(seen.beside)),
                    ]
                    .map(|(name, value)| (name.to_owned(), value)),
                );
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

/// A left turn that the score asks for enters the model's memory old (`turn_memory`).
fn hand_over(helper: &mut DesireHelper, direction: u8, t: f64, scored: bool) {
    helper.turn_intent = Some((direction, t));
    helper.rule_turn = scored && direction == 1;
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

/// The left side at this frame.
fn left(
    score: &mut score::Score,
    model: event::Reader<'_>,
    topics: &Topics,
    read: f64,
    frame: &Frame,
    car: car_state::Reader<'_>,
    helper: &DesireHelper,
) -> Result<Left, Error> {
    let event::ModelV2(data) = model.which()? else {
        return Err(Error::Contract("model output event"));
    };
    let data = data?;
    let (line, side) = (car.get_left_lane_line(), &helper.left);
    // The line ends before a junction, the car in the blind spot stays.
    let blind = side.bsd_hold_counter > 0;
    Ok(Left {
        score: score.update(
            frame.t,
            frame.car.map_or(f64::NAN, |car| car.v_ego),
            line,
            lead(topics, read)?,
            score::values(data)?,
        ),
        plan_deg: -at(data.get_orientation()?.get_z()?, 20).to_degrees(),
        lane: blind || !matches!(line, 20..=29) && at(data.get_lane_line_probs()?, 1) > LINE_SEEN,
        beside: blind || side.side_object_detected,
    })
}

/// Metres to the car ahead: infinite without one, NaN when radard is late.
fn lead(topics: &Topics, read: f64) -> Result<f64, Error> {
    let radar = topics.topic("radarState")?;
    let age = read - radar.log_mono_time as f64 * 1e-9;
    let event::RadarState(leads) = radar.event()?.which()? else {
        return Err(Error::Contract("expected radarState"));
    };
    let lead = leads?.get_lead_one()?;
    Ok(if !radar.valid || !(0. ..=RADAR_MAX_AGE_S).contains(&age) {
        f64::NAN
    } else if lead.get_status() {
        lead.get_d_rel().into()
    } else {
        f64::INFINITY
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
        topics_at(10_000_000_000, lever_valid, 2)
    }

    fn topics_at(ns: u64, lever_valid: bool, direction: u8) -> Result<Topics, Error> {
        let mut car = Builder::new_default();
        let mut root = car.init_root::<event::Builder<'_>>();
        root.set_log_mono_time(ns);
        root.set_valid(true);
        let mut cs = root.init_car_state();
        cs.set_can_valid(true);
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        cs.set_v_ego(5.);
        cs.set_blinker_lever(2);
        cs.set_turn_signal_driver_valid(lever_valid);
        cs.set_turn_signal_driver_direction(direction);
        let mut control = Builder::new_default();
        let mut root = control.init_root::<event::Builder<'_>>();
        root.set_log_mono_time(ns + 5_000_000);
        root.set_valid(true);
        root.init_car_control().set_lat_active(true);
        let mut state = Topics::new(&["carState", "carControl"], Default::default())?;
        state.update(
            ns as f64 * 1e-9 + 0.01,
            &[
                capnp::serialize::write_message_to_words(&car),
                capnp::serialize::write_message_to_words(&control),
            ],
        )?;
        Ok(state)
    }

    #[test]
    fn the_left_side_reads_the_model_a_fresh_lead_and_the_car_beside() -> Result<(), Error> {
        let mut message = Builder::new_default();
        let mut model = message.init_root::<event::Builder<'_>>().init_model_v2();
        let mut lines = model.reborrow().init_lane_lines(4);
        lines.reborrow().get(1).set_y(&[-1.7_f32][..])?;
        lines.get(2).set_y(&[1.8_f32][..])?;
        let ramp: Vec<f32> = (0..33).map(|i| i as f32).collect();
        let edge: Vec<f32> = ramp.iter().map(|i| -3. - i).collect();
        let mut edges = model.reborrow().init_road_edges(2);
        edges.reborrow().get(0).set_y(&edge[..])?;
        edges.get(1).set_y(&[6_f32][..])?;
        let mut probs = [0.1_f32, 0.9, 0.8, 0.2];
        model
            .reborrow()
            .set_lane_line_stds(&[0.5_f32, 0.6, 0.7, 0.8][..])?;
        let heading: Vec<f32> = ramp.iter().map(|i| (-i).to_radians()).collect();
        model.reborrow().init_orientation().set_z(&heading[..])?;
        model.reborrow().init_position().set_x(&ramp[..])?;
        let mut meta = model.reborrow().init_meta();
        meta.set_desire_state(&[0_f32, 0.3, 0., 0., 0., 0., 0., 0.][..])?;
        meta.set_desire_prediction(&ramp[..32])?;
        for seen in [true, false] {
            probs[1] = if seen { 0.9 } else { 0.2 };
            message
                .get_root::<event::Builder<'_>>()?
                .which()
                .map(|which| match which {
                    event::ModelV2(data) => {
                        data.and_then(|mut m| m.set_lane_line_probs(&probs[..]))
                    }
                    _ => unreachable!(),
                })??;
            let reader = message.get_root_as_reader::<event::Reader<'_>>()?;
            let event::ModelV2(data) = reader.which()? else {
                unreachable!()
            };
            let values = score::values(data?)?;
            let expected = [
                9., 17., 25., 3., 0.3, 1.3, 4.2, 24., 0.1, 0.8, 0.6, 1.7, 16., 20.,
            ];
            for (value, expected) in values.iter().zip(expected) {
                assert!((value - expected).abs() < 1e-5, "{values:?}");
            }
            for (line, lane) in [(10, true), (21, false), (0, true)] {
                for (status, valid, read, lead_m) in [
                    (true, true, 10.1, 14.),
                    (false, true, 10.1, f64::INFINITY),
                    (true, true, 10.3, f64::NAN),
                    (true, false, 10.1, f64::NAN),
                ] {
                    let mut radar = Builder::new_default();
                    let mut root = radar.init_root::<event::Builder<'_>>();
                    root.set_log_mono_time(10_000_000_000);
                    root.set_valid(valid);
                    let mut one = root.init_radar_state().init_lead_one();
                    one.set_status(status);
                    one.set_d_rel(14.);
                    let mut state = Topics::new(&["radarState"], Default::default())?;
                    state.update(10.01, &[capnp::serialize::write_message_to_words(&radar)])?;
                    assert_eq!(lead(&state, read)?.to_bits(), lead_m.to_bits());
                    let mut car = Builder::new_default();
                    let mut cs = car.init_root::<car_state::Builder<'_>>();
                    cs.set_left_lane_line(line);
                    let mut helper = DesireHelper::default();
                    // The blind spot counts without a line, the radar only over one.
                    helper.left.bsd_hold_counter = u32::from(status && valid);
                    helper.left.side_object_detected = status;
                    let frame = Frame {
                        t: 10.05,
                        model_valid: true,
                        native: true,
                        phase: helper.lane_change_state,
                        desire: 0,
                        lines: [-1.7, 1.8],
                        edges: [-3., 6.],
                        outer_probs: [0.1, 0.2],
                        turn_probs: [0.3, 0.],
                        heading: 0.,
                        car: Some(Car {
                            can_valid: true,
                            drive: true,
                            trailer: false,
                            v_ego: 8.,
                            steering_angle_deg: 0.,
                            blinker_lever: 2,
                        }),
                        control: None,
                        lever: None,
                    };
                    let left = left(
                        &mut score::Score::default(),
                        reader,
                        &state,
                        read,
                        &frame,
                        cs.into_reader(),
                        &helper,
                    )?;
                    assert_eq!(left.score.is_nan(), lead_m.is_nan());
                    assert!((left.plan_deg - 20.).abs() < 1e-4);
                    assert_eq!(left.lane, status && valid || lane && seen);
                    assert_eq!(left.beside, status);
                }
            }
        }
        // Without radarState nothing is asked on the left.
        assert!(lead(&topics(true)?, 10.03).is_err());
        Ok(())
    }

    /// An eGPU drives, CD210 waits: its weights say nothing about the other model's outputs.
    #[test]
    fn on_a_frame_of_another_model_the_rules_decide_on_the_left() -> Result<(), Error> {
        let dir = tempfile::tempdir()?;
        let endpoint = format!("ipc://{}", dir.path().join("log").display());
        let mut logger = openpilot_logging::producer::Factory::new(endpoint)?.logger();
        let native = [0.; 512];
        for (embedding, asked) in [(Some(&native[..]), None), (None, Some((1, true)))] {
            let mut log = TurnIntentLog::for_car("HYUNDAI_IONIQ_5_PE", "cd210");
            let mut helper = DesireHelper::default();
            for frame in 0..30 {
                let ns = 10_000_000_000 + frame * 50_000_000;
                let mut message = Builder::new_default();
                let mut root = message.init_root::<event::Builder<'_>>();
                root.set_log_mono_time(ns + 50_000_000);
                root.set_valid(true);
                let mut model = root.init_model_v2();
                let mut lines = model.reborrow().init_lane_lines(4);
                lines.reborrow().get(1).set_y(&[-1.7_f32][..])?;
                lines.get(2).set_y(&[1.8_f32][..])?;
                let mut edges = model.reborrow().init_road_edges(2);
                edges.reborrow().get(0).set_y(&[-3_f32][..])?;
                edges.get(1).set_y(&[6_f32][..])?;
                model
                    .reborrow()
                    .set_lane_line_probs(&[0.1, 0.9, 0.9, 0.2][..])?;
                model
                    .reborrow()
                    .init_orientation()
                    .set_z(&[0_f32; 33][..])?;
                model.init_meta().set_desire_state(&[0_f32; 8][..])?;
                log.observe(
                    &mut logger,
                    message.get_root_as_reader()?,
                    &topics_at(ns, true, 1)?,
                    ns as f64 * 1e-9 + 0.02,
                    &mut helper,
                    embedding,
                );
            }
            let got = helper.turn_intent.map(|(side, _)| (side, helper.rule_turn));
            assert_eq!(got, asked);
        }
        Ok(())
    }

    #[test]
    fn only_a_left_turn_the_score_asks_for_enters_the_memory_old() {
        for (direction, scored, old) in [(1, true, true), (1, false, false), (2, true, false)] {
            let mut helper = DesireHelper::default();
            helper.rule_turn = !old;
            hand_over(&mut helper, direction, 7., scored);
            assert_eq!(helper.turn_intent, Some((direction, 7.)));
            assert_eq!(helper.rule_turn, old);
        }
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
            assert_eq!(TurnIntentLog::for_car(car, model).score.is_some(), on);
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
