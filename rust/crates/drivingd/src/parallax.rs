//! Parallax beside the driving model (carrot-wip `modeld/parallax`), and the
//! steering read-out of Springbock NOO v8. The original runs the head on the
//! Jetson; here the phone returns the camera features and the head runs on
//! the comma, while the frame thread waits for the phone's next answer.
mod microphone;
use crate::{parameters, Error};
use microphone::Microphone;
use openpilot_cereal::{
    car_capnp::car_state::{self, GearShifter},
    log_capnp::{event, model_data_v2},
};
use openpilot_jetlink::{
    noo_v8::Row,
    parallax_wire::{self, HostAction, HostScene, MotionSample},
};
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options as SubscriberOptions, State, Topic},
};
use openpilot_modeld::{geometry, prediction::DrivingPrediction};
use openpilot_parallax::{
    context::{Context, Forecast, Motion, HIDDEN},
    head::HORIZONS,
    lane::{LaneAssist, Lanes},
    noo::{Readout, Route},
    side::Sampler,
    Action, NAME,
};
use openpilot_params::Params;
use std::time::{Duration, Instant};

/// Same inference budget as carrot-wip policy.py. A late answer cannot
/// supply a request, even when the stock driving model is still timely.
const FRAME_BUDGET_S: f64 = 0.05;
/// `parallax_vision` of Springbock's row.
const VISION: std::ops::Range<usize> = 18452..22040;

/// One camera pair, as the loop received it.
#[derive(Clone, Copy)]
pub struct Frame {
    pub id: u32,
    pub eof: u64,
    pub sof: u64,
    pub extra_sof: u64,
    /// The extra camera is the wide one, the calibration is done and no
    /// frame was dropped.
    pub calibrated: bool,
    pub right_hand_drive: bool,
}

enum Prediction {
    Local(Forecast, Action, f64),
    Host(HostAction, Option<HostScene>),
}

/// What this frame's action takes from Parallax and the NOO.
#[derive(Default)]
pub struct Answer {
    prediction: Option<Prediction>,
    /// The curvature that replaces the model's: the NOO's in a right turn.
    pub noo_curvature: Option<f64>,
    /// The same with Parallax's own curvature in it.
    steering: Option<f64>,
    route: bool,
    wide: f32,
    noo_action: f32,
    stock_action: f32,
}

/// Carrot Cruise: disabled, longitudinal, longitudinal and steering, or automatic.
fn mode(params: &Params) -> u8 {
    match parameters::integer(params, "CarrotCruiseMode") {
        Ok(1) => 1,
        Ok(2) => 2,
        Ok(3) => 3,
        _ => 0,
    }
}
fn fresh(topic: &Topic, now: f64, limit: f64) -> bool {
    topic.valid && topic.alive && (0. ..limit).contains(&(now - topic.receive_time))
}
/// `policy.motion_speed`: a filter's residue at a standstill is no motion.
fn motion_speed(car: car_state::Reader) -> f64 {
    let speed = f64::from(car.get_v_ego());
    if (-0.002..0.).contains(&speed) && car.get_standstill() && car.get_v_ego_raw() == 0. {
        return 0.;
    }
    speed
}
/// `policy.engaged`: Carrot Cruise is on and the driver uses no pedal.
fn steers(mode: u8, section: u8) -> bool {
    mode == 2 || (mode == 3 && matches!(section, 1 | 3))
}
fn wire_mode(car: car_state::Reader, mode: u8) -> u8 {
    if mode == 3 {
        if matches!(car.get_parallax_auto_state(), 4 | 5) {
            1
        } else {
            2
        }
    } else {
        mode
    }
}
fn engaged(car: car_state::Reader, mode: u8) -> bool {
    let selected = match mode {
        1 | 2 => car.get_carrot_cruise() > 0,
        3 => matches!(car.get_parallax_auto_state(), 1 | 3..=5),
        _ => false,
    };
    selected
        && !(car.get_gas_pressed() || car.get_brake_pressed() || car.get_soft_hold_active() > 0)
}

pub struct Parallax {
    /// Local Parallax head for phone-side v3 graphs; `None` when Jetson runs the head.
    context: Option<Context>,
    mic: Option<Microphone>,
    sampler: Option<([usize; 2], Sampler)>,
    /// `controlsState`, read only while this model is connected.
    controls: SubMaster,
    alone: Readout,
    both: Readout,
    lane: LaneAssist,
    /// `ParallaxLaneAssist`, read with the mode once a second.
    lane_on: bool,
    mode: u8,
    mode_at: f64,
    /// This frame, when the head may read it.
    sample: Option<(Frame, Motion)>,
    /// Camera rows that did not come in a row.
    missed: u32,
    forecast: Option<Forecast>,
    received: f64,
    spent: Duration,
}

impl Parallax {
    pub fn new() -> Result<Self, Error> {
        Self::with_context(Some(
            Context::new().map_err(|_| Error::Contract("Parallax weights"))?,
        ))
    }
    /// Host-side Parallax (Jetson v2): comma samples side strips/audio and runs NOO readout.
    pub fn new_host() -> Result<Self, Error> {
        Self::with_context(None)
    }
    fn with_context(context: Option<Context>) -> Result<Self, Error> {
        Ok(Self {
            context,
            mic: None,
            sampler: None,
            controls: SubMaster::for_runtime(&["controlsState"], SubscriberOptions::default())?,
            alone: Readout::default(),
            both: Readout::default(),
            lane: LaneAssist::default(),
            lane_on: true,
            mode: 0,
            mode_at: f64::NEG_INFINITY,
            sample: None,
            missed: 0,
            forecast: None,
            received: 0.,
            spent: Duration::ZERO,
        })
    }
    /// The peer's model starts from an empty history.
    pub fn reset(&mut self) {
        if let Some(context) = &mut self.context {
            context.reset();
        }
        if let Some(mic) = &mut self.mic {
            mic.reset();
        }
        self.alone = Readout::default();
        self.both = Readout::default();
        self.missed = 0;
    }

    /// `policy.valid_input`, before the frame goes to the phone. Returns the
    /// speed for the NOO's corrections, None when the frame cannot be used.
    pub fn observe(
        &mut self,
        state: &State,
        car: car_state::Reader,
        params: &Params,
        frame: Frame,
        now: f64,
    ) -> Result<Option<f64>, Error> {
        if now - self.mode_at >= 1. {
            let next = mode(params);
            if (self.mode == 0) != (next == 0) {
                self.mic = if next == 0 { None } else { Microphone::open() };
                if let Some(context) = &mut self.context {
                    context.audio = None;
                }
            }
            (self.mode, self.mode_at) = (next, now);
            // On unless the driver switched it off.
            self.lane_on = !matches!(
                params.get("ParallaxLaneAssist").ok().flatten().as_deref(),
                Some(b"0")
            );
        }
        self.controls.update(Duration::ZERO)?;
        // SubMaster stamps packets during update. The inference start can
        // precede both receive times, so take the age only after draining.
        let now = crate::clock::monotonic();
        let topic = self.controls.state.topic("controlsState")?;
        let curvature = match topic.event()?.which()? {
            event::ControlsState(controls) => f64::from(controls?.get_curvature()),
            _ => f64::NAN,
        };
        let speed = motion_speed(car);
        let calibration = state.topic("liveCalibration")?;
        self.received = topic
            .receive_time
            .min(state.topic("carState")?.receive_time);
        let usable = frame.calibrated
            && car.get_gear_shifter() == Ok(GearShifter::Drive)
            && calibration.valid
            && calibration.alive
            && fresh(state.topic("carState")?, now, 0.15)
            && fresh(topic, now, 0.15)
            && (0. ..0.15).contains(&(now - frame.eof as f64 * 1e-9))
            && frame.sof.abs_diff(frame.extra_sof) <= 10_000_000
            && speed.is_finite()
            && speed >= 0.
            && curvature.is_finite();
        self.sample = usable.then(|| {
            let motion = Motion {
                speed,
                curvature,
                left_blinker: car.get_left_blinker(),
                right_blinker: car.get_right_blinker(),
                left_blindspot: car.get_left_blindspot(),
                right_blindspot: car.get_right_blindspot(),
                right_hand_drive: frame.right_hand_drive,
            };
            (frame, motion)
        });
        Ok(self.sample.map(|_| speed))
    }

    /// Encodes motion, side strips, audio and optional NOO v8 route/command
    /// for a Jetson-hosted Parallax v2 frame (`parallax_wire.py` + `noo_v8.py`).
    pub fn prepare_host_wire(
        &mut self,
        wire_mode_kind: parallax_wire::Mode,
        car: car_state::Reader,
        wide: Option<Wide>,
        navigation: &[f32; openpilot_modeld::navigation::NAVIGATION_LEN],
        live_route_id: u64,
    ) -> Result<Vec<f32>, Error> {
        let started = Instant::now();
        let mut wire = vec![0.0f32; wire_mode_kind.wire_floats()];
        if self.mode != 0 {
            if let Some((frame, motion)) = self.sample {
                let req_mode = if engaged(car, self.mode) {
                    wire_mode(car, self.mode)
                } else {
                    0
                };
                let strips = wide.and_then(|wide| self.strips(&wide));
                let audio = self.mic.as_mut().and_then(Microphone::read);
                let audio_ref = audio.as_ref().map(|f| (f.mel(), f.valid()));
                let sample = MotionSample {
                    mode: req_mode,
                    speed: motion.speed as f32,
                    curvature: motion.curvature as f32,
                    left_blinker: motion.left_blinker,
                    right_blinker: motion.right_blinker,
                    left_blindspot: motion.left_blindspot,
                    right_blindspot: motion.right_blindspot,
                    frame_id: frame.id,
                    eof: frame.eof,
                };
                parallax_wire::encode_motion(&mut wire, &sample, strips.as_deref(), audio_ref)?;
            } else if let Some(mic) = &mut self.mic {
                mic.discard();
            }
        } else if let Some(mic) = &mut self.mic {
            mic.discard();
        }
        if wire_mode_kind.is_noo_v8() {
            if let Some((_, motion)) = self.sample {
                parallax_wire::encode_noo(
                    &mut wire,
                    Some(motion.speed as f32),
                    live_route_id,
                    navigation,
                )?;
            } else {
                parallax_wire::encode_noo(
                    &mut wire,
                    None,
                    0,
                    &[0.0; openpilot_modeld::navigation::NAVIGATION_LEN],
                )?;
            }
        }
        self.spent = started.elapsed();
        Ok(wire)
    }

    /// The head's frame, after the phone got its own: first the camera row
    /// of the frame before (`row`), then this frame. `wanted`: the phone's
    /// model drives, so a forecast can be used.
    pub fn step(
        &mut self,
        row: Option<Row>,
        wide: Option<Wide>,
        wanted: bool,
    ) -> Result<(), Error> {
        let Some(context) = &mut self.context else {
            return Ok(());
        };
        let started = Instant::now();
        self.forecast = None;
        context.audio = self.mic.as_mut().and_then(Microphone::read);
        if let Some(pending) = context.pending() {
            match row.filter(|row| u64::from(row.frame) == pending) {
                Some(row) => {
                    self.missed = 0;
                    let rows = row.values.get(HIDDEN).zip(row.values.get(VISION));
                    let (hidden, vision) = rows.ok_or(Error::Contract("Parallax row"))?;
                    // A bad row restarts the history; the model's own check
                    // of the same row decides about the frame.
                    let _ = context.finish(hidden, vision);
                }
                None => {
                    self.missed += 1;
                    if self.missed > 2 {
                        context.reset();
                    } else {
                        context.finish_missing();
                    }
                }
            }
        }
        if self.mode == 0 {
            context.reset();
        } else if let Some((frame, motion)) = self.sample {
            let strips = wide.and_then(|wide| self.strips(&wide));
            let context = self.context.as_mut().expect("local Parallax context");
            if let Some(strips) = strips {
                context.add_strips(frame.id.into(), strips);
            }
            self.forecast = context
                .begin(frame.id.into(), frame.eof, motion, wanted && self.mode != 0)
                .ok()
                .flatten();
        } else {
            context.reset();
        }
        self.spent = started.elapsed();
        Ok(())
    }

    fn strips(&mut self, wide: &Wide) -> Option<Vec<u8>> {
        let size = [wide.width, wide.height];
        if self
            .sampler
            .as_ref()
            .is_none_or(|(known, _)| *known != size)
        {
            // The comma's wide cameras (`calibration::cameras`).
            let focal = match size {
                [1928, 1208] => 567.,
                [1344, 760] => 425.25,
                _ => return None,
            };
            let centre = [wide.width as f64 / 2., wide.height as f64 / 2.];
            self.sampler = Some((size, Sampler::new(focal, centre)));
        }
        let (_, sampler) = self.sampler.as_mut()?;
        sampler.calibrate(wide.rpy);
        sampler.extract(wide.luma, wide.stride, wide.width, wide.height)
    }

    /// The NOO's steering read-out on the row the peer's model just drove
    /// with, and Parallax's forecast for the frame.
    pub fn answer(
        &mut self,
        row: &Row,
        noo: bool,
        car: car_state::Reader,
        route: &Route,
    ) -> Result<Answer, Error> {
        let mut answer = Answer {
            route: route.active().is_some(),
            wide: row.wide,
            noo_action: row.values.get(2062).copied().unwrap_or_default(),
            stock_action: row.stock_action,
            ..Answer::default()
        };
        let Some((frame, motion)) = &self.sample else {
            (self.alone, self.both) = Default::default();
            return Ok(answer);
        };
        if self.context.is_none() {
            let (host_action, host_scene) = parallax_wire::parse_reply(&row.values)?;
            if noo {
                let own = host_action
                    .filter(|action| action.actual_mode == 2)
                    .map(|action| f64::from(action.curvature));
                let select = |readout: &mut Readout, own| {
                    readout.select(
                        frame.id.into(),
                        frame.eof,
                        motion.speed,
                        motion.curvature,
                        &row.values,
                        own,
                        route.active(),
                    )
                };
                answer.noo_curvature = select(&mut self.alone, None);
                answer.steering = select(&mut self.both, own);
            }
            let expected = wire_mode(car, self.mode);
            answer.prediction = host_action
                .filter(|action| self.mode != 0 && action.actual_mode == expected)
                .map(|action| Prediction::Host(action, host_scene));
            return Ok(answer);
        }
        let forecast = self
            .forecast
            .take()
            .map(|forecast| {
                let action = Action::new(&forecast.output.values, motion.speed);
                (forecast, action, motion.speed)
            })
            .filter(|(_, action, _)| action.curvature.is_finite());
        if noo {
            // Parallax's curvature enters the read-out only where it steers.
            let steers =
                steers(self.mode, car.get_parallax_auto_state()) && engaged(car, self.mode);
            let own = forecast
                .as_ref()
                .filter(|_| steers)
                .map(|(_, action, _)| f64::from(action.curvature));
            let select = |readout: &mut Readout, own| {
                readout.select(
                    frame.id.into(),
                    frame.eof,
                    motion.speed,
                    motion.curvature,
                    &row.values,
                    own,
                    route.active(),
                )
            };
            answer.noo_curvature = select(&mut self.alone, None);
            answer.steering = select(&mut self.both, own);
        }
        answer.prediction = forecast.map(|(f, a, s)| Prediction::Local(f, a, s));
        Ok(answer)
    }

    /// `policy.publish` and the highway lane assist: writes the request the
    /// controls may use, and the log of everything the head answered.
    /// `steering`: openpilot steers and no lane change is under way.
    #[expect(clippy::too_many_arguments, reason = "one frame's state, read once")]
    pub fn publish(
        &mut self,
        mut model: model_data_v2::Builder,
        answer: &Answer,
        prediction: &DrivingPrediction,
        car: car_state::Reader,
        steering: bool,
        model_curvature: f64,
        started: f64,
        now: f64,
    ) -> Result<(), Error> {
        let section = if self.mode == 3 {
            car.get_parallax_auto_state()
        } else {
            0
        };
        let request = answer.prediction.as_ref().filter(|_| {
            self.mode != 0
                && self.sample.is_some_and(|(frame, _)| {
                    (0. ..0.15).contains(&(now - frame.eof as f64 * 1e-9))
                })
                && (0. ..0.15).contains(&(now - self.received))
                && engaged(car, self.mode)
                && (0. ..FRAME_BUDGET_S).contains(&(now - started))
        });
        let assist = steering
            && steers(self.mode, section)
            && request.is_some()
            && !car.get_steering_pressed();
        let lines = geometry::DISTANCE;
        let line = |at: usize| -> Vec<f64> {
            (0..lines.len())
                .map(|i| f64::from(prediction.lanes.mean[at * 66 + 2 * i]))
                .collect()
        };
        let (left, right) = (line(1), line(2));
        let correction = self.lane.update(
            model.reborrow().into_reader().get_frame_id(),
            f64::from(car.get_v_ego()),
            car.get_left_blinker() || car.get_right_blinker(),
            assist.then(|| Lanes {
                x: &lines,
                left: &left,
                right: &right,
                probability: f64::from(prediction.lane_prob[3].max(prediction.lane_prob[5])),
            }),
            self.lane_on,
        );
        if let Some(pred) = request {
            let (accel, own_curvature, should_stop) = match pred {
                Prediction::Local(_, own, _) => (own.acceleration, own.curvature, own.should_stop),
                Prediction::Host(own, _) => (own.acceleration, own.curvature, own.should_stop),
            };
            let mut action = model.reborrow().get_action()?;
            action.set_parallax_mode(self.mode);
            action.set_parallax_acceleration(accel);
            action.set_parallax_section(section);
            action.set_parallax_should_stop(should_stop && !matches!(section, 4 | 5));
            if steers(self.mode, section) {
                let curvature = answer.steering.unwrap_or_else(|| f64::from(own_curvature));
                action.set_parallax_curvature((curvature + correction) as f32);
            }
        }
        let mut out = model.init_parallax();
        out.set_model_curvature(model_curvature as f32);
        out.set_noo_route(answer.route);
        out.set_noo_wide(answer.wide);
        out.set_noo_action(answer.noo_action);
        out.set_stock_action(answer.stock_action);
        out.set_noo_active(answer.noo_curvature.is_some());
        out.set_noo_curvature(answer.noo_curvature.unwrap_or_default() as f32);
        out.set_execution_ms((self.spent.as_secs_f64() * 1e3) as f32);
        match &answer.prediction {
            None => return Ok(()),
            Some(Prediction::Host(own, scene)) => {
                if let Some(scene) = scene.as_ref().filter(|_| request.is_some()) {
                    let mut display = out.reborrow().init_scene();
                    display.set_x(&scene.x[..])?;
                    display.set_lane_lines_y(&scene.lane_y[..])?;
                    display.set_lane_line_stds(&scene.lane_std[..])?;
                    display.set_lane_line_probs(&scene.lane_prob[..])?;
                    display.set_road_edges_y(&scene.edge_y[..])?;
                    display.set_road_edge_stds(&scene.edge_std[..])?;
                    let mut leads = display.init_leads(3);
                    for (i, &prob) in scene.lead_prob.iter().enumerate() {
                        let mut lead = leads.reborrow().get(i as u32);
                        lead.set_prob(prob);
                        lead.set_t(&[0., 2., 4., 6., 8., 10.][..])?;
                        let base = i * 24;
                        let axis = |k: usize| -> [f32; 6] {
                            std::array::from_fn(|j| scene.lead[base + j * 4 + k])
                        };
                        lead.set_x(&axis(0)[..])?;
                        lead.set_y(&axis(1)[..])?;
                        lead.set_v(&axis(2)[..])?;
                        lead.set_a(&axis(3)[..])?;
                    }
                }
                out.set_head(parallax_wire::HEAD_NAME);
                out.set_acceleration(own.acceleration);
                out.set_curvature(own.curvature);
                out.set_should_stop(own.should_stop);
                return Ok(());
            }
            Some(Prediction::Local(forecast, own, speed)) => {
                if let Some(scene) = forecast.output.scene.as_ref().filter(|_| request.is_some()) {
                    let mut display = out.reborrow().init_scene();
                    display.set_x(&[0., 6.75, 18.75, 36.75, 60.75][..])?;
                    display.set_lane_lines_y(&scene.lane[..20])?;
                    display.set_lane_line_stds(&scene.lane[20..40])?;
                    display.set_lane_line_probs(&scene.probability[..])?;
                    display.set_road_edges_y(&scene.lane[40..50])?;
                    display.set_road_edge_stds(&scene.lane[50..])?;
                    let mut leads = display.init_leads(3);
                    for (i, values) in scene.leads.iter().enumerate() {
                        let mut lead = leads.reborrow().get(i as u32);
                        lead.set_prob(values[0]);
                        lead.set_t(&[0., 2., 4., 6., 8., 10.][..])?;
                        let axis = |k: usize, offset: f32| -> [f32; 6] {
                            std::array::from_fn(|j| values[1 + j * 4 + k] + offset)
                        };
                        lead.set_x(&axis(0, 0.)[..])?;
                        lead.set_y(&axis(1, 0.)[..])?;
                        lead.set_v(&axis(2, *speed as f32)[..])?;
                        lead.set_a(&axis(3, 0.)[..])?;
                    }
                }
                out.set_head(NAME);
                out.set_source_frame_id(forecast.source_frame as u32);
                out.set_acceleration(own.acceleration);
                out.set_curvature(own.curvature);
                out.set_should_stop(own.should_stop);
                let plan = forecast.output.plan(*speed as f32);
                let column = |c: usize| -> [f32; HORIZONS] { std::array::from_fn(|i| plan[i][c]) };
                out.set_t(&column(0)[..])?;
                out.set_x(&column(1)[..])?;
                out.set_y(&column(2)[..])?;
                out.set_v(&column(3)[..])?;
                out.set_a(&column(4)[..])?;
                out.set_heading(&column(5)[..])?;
                let lamp =
                    |side: usize| -> [f32; 6] { forecast.output.blinkers.map(|both| both[side]) };
                out.set_left_blinker(&lamp(0)[..])?;
                out.set_right_blinker(&lamp(1)[..])?;
                return Ok(());
            }
        }
    }
}

/// The wide camera's brightness, for the side view.
pub struct Wide<'a> {
    pub luma: &'a [u8],
    pub stride: usize,
    pub width: usize,
    pub height: usize,
    /// The calibration the model's warp uses.
    pub rpy: [f64; 3],
}
