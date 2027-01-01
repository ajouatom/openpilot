//! carrot's Jetson Parallax on the modeld side (`parallax/policy.py`,
//! `sensors.py`, `scene.py`): what a frame sends to the Jetson policy, and
//! when its answer may stand beside the model's own action. A missing answer
//! always leaves that action as it was.
mod lane_assist;
mod side;
mod sound;

pub use side::Luma;

use crate::{parameters, Error};
use lane_assist::LaneAssist;
use openpilot_cereal::{
    car_capnp::car_state::{self, GearShifter},
    log_capnp::{event, model_data_v2},
};
use openpilot_jetlink::parallax::{
    Input, Motion, NooFrame, NooMap, Profile, ReadyForecast, Reply, HEAD, READY, SCENE,
};
use openpilot_mapsd::output as map;
use openpilot_messaging::{
    runtime::SubMaster,
    state::{Options, State, Topic},
};
use openpilot_modeld::{camera::FrameMeta, prediction::DrivingPrediction};
use openpilot_msgq::Subscriber;
use openpilot_params::Params;
use std::{path::Path, time::Duration};

/// Results later than this after the inference started are dropped.
const FRAME_BUDGET_S: f64 = 0.050;

// CarState.parallaxAutoState sections (card's `parallax_auto`).
const SECTION: u8 = 1;
const CROSSING: u8 = 3;
const CURVE: u8 = 4;
const STOPPED_LEAD: u8 = 5;
fn decel_only(section: u8) -> bool {
    matches!(section, CURVE | STOPPED_LEAD)
}

/// One camera pair and the messages read with it.
pub struct Frame<'a> {
    pub state: &'a State,
    pub car: car_state::Reader<'a>,
    pub main: FrameMeta,
    pub extra: FrameMeta,
    /// Both cameras, a finished calibration and no dropped frame.
    pub calibrated: bool,
}

fn fresh(topic: &Topic, now: f64) -> bool {
    topic.valid && topic.alive && (0. ..0.15).contains(&(now - topic.receive_time))
}

/// Filter residue at a standstill is not motion; reverse never is.
fn motion_speed(car: car_state::Reader<'_>) -> f64 {
    let speed = f64::from(car.get_v_ego());
    if (-0.002..0.).contains(&speed) && car.get_standstill() && car.get_v_ego_raw() == 0. {
        return 0.;
    }
    speed
}

fn engaged(car: car_state::Reader<'_>, mode: i32) -> bool {
    let selected = if mode == 3 {
        matches!(
            car.get_parallax_auto_state(),
            SECTION | CROSSING | CURVE | STOPPED_LEAD
        )
    } else {
        car.get_carrot_cruise() > 0
    };
    selected
        && !(car.get_gas_pressed() || car.get_brake_pressed() || car.get_soft_hold_active() != 0)
}

/// Mode 3 asks for speed only in its slow-down sections, else for steering too.
fn wire_mode(car: car_state::Reader<'_>, mode: i32) -> u8 {
    match mode {
        3 if decel_only(car.get_parallax_auto_state()) => 1,
        3 => 2,
        _ => mode as u8,
    }
}

/// The candidate for `modelV2.action` and what the logs and the screen show.
#[derive(Clone, Debug, Default)]
pub struct Overlay {
    mode: u8,
    section: u8,
    acceleration: f32,
    curvature: f32,
    should_stop: bool,
    head_curvature: f32,
    lane_assist: bool,
    /// The NOO v8 readout's own-model curvature, used as the stock action.
    pub base: Option<f64>,
    noo: Option<NooTrace>,
    scene: Option<Box<[f32; SCENE]>>,
}
#[derive(Clone, Debug)]
struct NooTrace {
    before: f32,
    active: bool,
    ready: Option<ReadyForecast>,
}
impl Overlay {
    /// `modelV2.nooReadout.present`
    pub fn has_noo(&self) -> bool {
        self.noo.is_some()
    }
    fn steers(&self) -> bool {
        self.mode == 2 || (self.mode == 3 && matches!(self.section, SECTION | CROSSING))
    }
    /// `stock_before` is the desired curvature before `base` replaced it.
    pub fn write(
        &self,
        mut model: model_data_v2::Builder<'_>,
        stock_before: f32,
    ) -> Result<(), Error> {
        let mut action = model.reborrow().get_action()?;
        action.set_parallax_mode(self.mode);
        action.set_parallax_section(self.section);
        action.set_parallax_acceleration(self.acceleration);
        action.set_parallax_curvature(self.curvature);
        action.set_parallax_should_stop(self.should_stop);
        action.set_head_curvature(self.head_curvature);
        action.set_lane_assist_on(self.lane_assist);
        let stock_after = action.get_desired_curvature();
        if let Some(noo) = &self.noo {
            let mut trace = model.reborrow().init_noo_readout();
            trace.set_present(true);
            trace.set_base_before(stock_before);
            trace.set_base_after(stock_after);
            trace.set_base_active(self.base.is_some());
            trace.set_parallax_before(noo.before);
            trace.set_parallax_after(self.head_curvature);
            trace.set_parallax_active(noo.active);
            if let Some(ready) = noo.ready {
                let mut forecast = trace.init_ready_forecast();
                forecast.set_present(true);
                forecast.set_source_frame(ready.source_frame);
                forecast.set_source_eof(ready.source_eof);
                forecast.set_accel(ready.accel);
                forecast.set_speed3(ready.speed3);
                forecast.set_speed5(ready.speed5);
            }
        }
        if self.mode != 0 {
            model.set_parallax_head(HEAD);
            if let Some(scene) = &self.scene {
                write_scene(model.init_parallax_scene(), scene)?;
            }
        }
        Ok(())
    }
}

/// The policy's own lane lines, road edges and leads, for the screen only.
fn usable_scene(values: &[f32; SCENE]) -> bool {
    let probability = |range: std::ops::Range<usize>| {
        values[range].iter().all(|value| (0. ..=1.).contains(value))
    };
    values.iter().all(|value| value.is_finite())
        && values[..5].windows(2).all(|x| x[1] > x[0])
        && values[25..45]
            .iter()
            .chain(&values[59..69])
            .all(|&std| std >= 0.)
        && probability(45..49)
        && probability(69..72)
}
fn write_scene(
    mut scene: model_data_v2::parallax_scene::Builder<'_>,
    values: &[f32; SCENE],
) -> Result<(), Error> {
    scene.set_x(&values[..5])?;
    scene.set_lane_lines_y(&values[5..25])?;
    scene.set_lane_line_stds(&values[25..45])?;
    scene.set_lane_line_probs(&values[45..49])?;
    scene.set_road_edges_y(&values[49..59])?;
    scene.set_road_edge_stds(&values[59..69])?;
    let mut leads = scene.init_leads(3);
    for (i, states) in values[72..].chunks_exact(24).enumerate() {
        let mut lead = leads.reborrow().get(i as u32);
        // Six times of x, y, v, a.
        let column = |at: usize| -> [f32; 6] { std::array::from_fn(|t| states[t * 4 + at]) };
        lead.set_prob(values[69 + i]);
        lead.set_t(&[0., 2., 4., 6., 8., 10.])?;
        lead.set_x(&column(0))?;
        lead.set_y(&column(1))?;
        lead.set_v(&column(2))?;
        lead.set_a(&column(3))?;
    }
    Ok(())
}

/// Read only while a Parallax graph is connected.
struct Link {
    controls: SubMaster,
    /// rawAudioData and selfdriveState, every message.
    sound: Option<(Subscriber, Subscriber, sound::Sound)>,
}
impl Link {
    fn open() -> Result<Self, Error> {
        let sound = if std::env::var("CARROT_PARALLAX_AUDIO").is_ok_and(|value| value != "1") {
            None
        } else {
            let open = |name| Subscriber::for_runtime(name, false, 256_000);
            Some((
                open("rawAudioData")?,
                open("selfdriveState")?,
                sound::Sound::new()?,
            ))
        };
        Ok(Self {
            controls: SubMaster::for_runtime(&["controlsState"], Options::default())?,
            sound,
        })
    }
    fn curvature(&self, now: f64) -> Option<f64> {
        let topic = self.controls.state.topic("controlsState").ok()?;
        let event::ControlsState(state) = topic.event().ok()?.which().ok()? else {
            return None;
        };
        let curvature = f64::from(state.ok()?.get_curvature());
        (fresh(topic, now) && curvature.is_finite()).then_some(curvature)
    }
    /// Adds this frame's sound; without `active` it is thrown away.
    fn hear(&mut self, active: bool, now_ns: u64) -> Option<(Box<sound::Mel>, [bool; 16])> {
        let (microphone, alerts, sound) = self.sound.as_mut()?;
        let mut listen = || -> Result<_, Error> {
            let options = capnp::message::ReaderOptions::new();
            while let Some(bytes) = alerts.receive(Duration::ZERO)? {
                let message = capnp::serialize::read_message(bytes.as_slice(), options)?;
                let event = message.get_root::<event::Reader>()?;
                if let event::SelfdriveState(state) = event.which()? {
                    let alert = match state?.get_alert_sound() {
                        Ok(alert) => alert as u16,
                        Err(capnp::NotInSchema(raw)) => raw,
                    };
                    sound.alert(event.get_log_mono_time(), alert);
                }
            }
            while let Some(bytes) = microphone.receive(Duration::ZERO)? {
                if !active {
                    continue;
                }
                let message = capnp::serialize::read_message(bytes.as_slice(), options)?;
                let event = message.get_root::<event::Reader>()?;
                if let event::RawAudioData(audio) = event.which()? {
                    sound.audio(event.get_log_mono_time(), audio?.get_data()?)?;
                }
            }
            Ok(if active {
                Some(sound.features(now_ns)?)
            } else {
                None
            })
        };
        match listen() {
            Ok(Some(features)) => Some(features),
            // An error costs 1.6 s of sound; the policy runs without it.
            Ok(None) | Err(_) => {
                sound.reset();
                None
            }
        }
    }
}

#[derive(Default)]
pub struct Parallax {
    link: Option<Link>,
    retry_at: f64,
    /// CarrotCruiseMode of this frame.
    mode: i32,
    strips: side::Strips,
    lanes: LaneAssist,
    lane_assist: bool,
    lane_assist_read: f64,
}

impl Parallax {
    /// Mode 3 in its gray standby.
    fn waits(&self, car: car_state::Reader<'_>) -> bool {
        self.mode == 3 && car.get_parallax_auto_state() == READY
    }

    fn valid(&self, frame: &Frame<'_>, now: f64) -> Option<f64> {
        let car = frame.car;
        let topic = |name| frame.state.topic(name).ok();
        let calibration = topic("liveCalibration")?;
        let speed = motion_speed(car);
        let usable = frame.calibrated
            && car.get_gear_shifter() == Ok(GearShifter::Drive)
            && calibration.valid
            && calibration.alive
            && fresh(topic("carState")?, now)
            && (0. ..0.15).contains(&(now - frame.main.timestamp_eof as f64 * 1e-9))
            && frame.main.timestamp_sof.abs_diff(frame.extra.timestamp_sof) <= 10_000_000
            && speed.is_finite()
            && speed >= 0.;
        usable.then(|| self.link.as_ref()?.curvature(now)).flatten()
    }

    /// This frame's values for the connected graph; nothing for other graphs.
    /// `command_at`: when the maneuver command was received, if there is one.
    pub fn prepare(
        &mut self,
        profile: Option<Profile>,
        params: &Params,
        frame: &Frame<'_>,
        wide: (Luma<'_>, [f64; 3], [f32; 3]),
        command_at: Option<f64>,
        now: f64,
    ) -> Input {
        let Some(profile) = profile else {
            if self.link.is_some() {
                *self = Self::default();
            }
            return Input::default();
        };
        if self.link.is_none() && now >= self.retry_at {
            self.link = Link::open()
                .map_err(|error| eprintln!("Parallax inputs unavailable: {error}"))
                .ok();
            self.retry_at = now + 5.;
        }
        if let Some(link) = &mut self.link {
            if let Err(error) = link.controls.update(Duration::ZERO) {
                eprintln!("Parallax inputs lost: {error}");
                self.link = None;
            }
        }
        // The update stamps a message later than the clock read for this frame.
        let controls = self.link.as_ref().map(|link| &link.controls.state);
        let received = controls.and_then(|state| state.topic("controlsState").ok());
        let now = received.map_or(now, |topic| now.max(topic.receive_time));
        self.mode = parameters::integer(params, "CarrotCruiseMode").unwrap_or(0);
        let curvature = self.valid(frame, now);
        let car = frame.car;
        let sample = curvature
            .filter(|_| (1..=3).contains(&self.mode))
            .map(|curvature| {
                Motion {
                    // Without a request the frame only keeps the history going.
                    mode: if engaged(car, self.mode) {
                        wire_mode(car, self.mode)
                    } else if self.waits(car) {
                        READY
                    } else {
                        0
                    },
                    speed: motion_speed(car),
                    curvature,
                    blinkers: [car.get_left_blinker(), car.get_right_blinker()],
                    blindspots: [car.get_left_blindspot(), car.get_right_blindspot()],
                    frame: frame.main.frame_id,
                    timestamp_eof: frame.main.timestamp_eof,
                }
                .sample()
            });
        let now_ns = (now * 1e9) as u64;
        let heard = self
            .link
            .as_mut()
            .and_then(|link| link.hear(sample.is_some(), now_ns));
        let sample = sample.map(|mut sample| {
            use openpilot_jetlink::parallax::{add_side, add_sound};
            let (luma, camera, rpy) = wide;
            add_side(&mut sample, &self.strips.extract(luma, camera, rpy));
            if let Some((mel, ok)) = heard {
                add_sound(&mut sample, &mel, &ok);
            }
            sample
        });
        let noo = curvature
            .filter(|_| profile == Profile::NooV8)
            .map(|curvature| NooFrame {
                frame: frame.main.frame_id,
                timestamp_eof: frame.main.timestamp_eof,
                speed: motion_speed(car),
                curvature,
                map: command_at.and_then(|at| route_map(Path::new(map::PATH), at, now_ns)),
            });
        Input { sample, noo }
    }

    /// `policy.publish`, the NOO v8 readout and the lane centering. `reply`
    /// belongs to the prediction of this frame.
    pub fn overlay(
        &mut self,
        params: &Params,
        frame: &Frame<'_>,
        reply: Option<Box<Reply>>,
        prediction: &DrivingPrediction,
        lane_change: bool,
        [started, now]: [f64; 2],
    ) -> Overlay {
        let car = frame.car;
        let mut overlay = Overlay::default();
        if let Some(reply) = &reply {
            let wire = wire_mode(car, self.mode);
            let usable = (0. ..FRAME_BUDGET_S).contains(&(now - started))
                && (1..=3).contains(&self.mode)
                && self.valid(frame, now).is_some();
            if usable
                && engaged(car, self.mode)
                && reply.mode == f32::from(wire)
                && (-3.5..=2.).contains(&reply.acceleration)
                && reply.curvature.is_finite()
                && (reply.stop == 0. || reply.stop == 1.)
                && (wire == 2 || reply.curvature == 0.)
            {
                overlay.mode = self.mode as u8;
                overlay.acceleration = reply.acceleration;
                overlay.curvature = reply.curvature;
                overlay.should_stop = reply.stop == 1. && !(self.mode == 3 && wire == 1);
                if self.mode == 3 {
                    overlay.section = car.get_parallax_auto_state();
                }
                overlay.scene = usable_scene(&reply.scene).then(|| Box::new(reply.scene));
            }
            if let Some(noo) = &reply.noo {
                overlay.base = noo.base;
                let steering = noo.steering.filter(|_| matches!(overlay.mode, 2 | 3));
                overlay.noo = Some(NooTrace {
                    before: overlay.curvature,
                    active: steering.is_some(),
                    ready: (usable && self.waits(car))
                        .then(|| reply.ready(frame.main.frame_id, frame.main.timestamp_eof))
                        .flatten(),
                });
                if let Some(steering) = steering {
                    overlay.curvature = steering as f32;
                }
            }
        }
        overlay.head_curvature = overlay.curvature;
        if now - self.lane_assist_read >= 1. {
            self.lane_assist_read = now;
            // A missing value is the registry default, on.
            self.lane_assist = params
                .get("ParallaxLaneAssist")
                .map_or(true, |value| value.is_none_or(|value| value == b"1"));
        }
        overlay.lane_assist = self.lane_assist;
        let lateral = || {
            let topic = frame.state.topic("carControl").ok()?;
            let event::CarControl(control) = topic.event().ok()?.which().ok()? else {
                return None;
            };
            let age = now - topic.log_mono_time as f64 * 1e-9;
            let current = topic.valid && topic.alive && (0. ..0.15).contains(&age);
            Some(current && control.ok()?.get_lat_active())
        };
        overlay.curvature += self.lanes.update(&lane_assist::Sample {
            frame: frame.main.frame_id,
            speed: f64::from(car.get_v_ego()),
            blinker: car.get_left_blinker() || car.get_right_blinker(),
            allowed: overlay.steers()
                && lateral() == Some(true)
                && car.get_can_valid()
                && !car.get_steering_pressed()
                && !lane_change,
            prediction,
            enabled: self.lane_assist,
        }) as f32;
        overlay
    }
}

/// The route map while mapsd keeps it fresh and the maneuver command lives.
fn route_map(path: &Path, command_at: f64, now_ns: u64) -> Option<NooMap> {
    let map = map::read(path)?;
    let expires_ns =
        (map.rendered_ns.saturating_add(500_000_000)).min(((command_at + 2.) * 1e9) as u64);
    (map.valid && map.rendered_ns != 0 && map.rendered_ns <= now_ns && now_ns < expires_ns)
        .then_some(NooMap {
            route: map.route_id,
            image: map.image,
            expires_ns,
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_jetlink::noo_readout::Corrections;
    use openpilot_modeld::parse::RawOutputs;

    const NOW: f64 = 20.;

    fn send(state: &mut State, now: f64, fill: impl FnOnce(event::Builder<'_>)) {
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder>();
        event.set_valid(true);
        event.set_log_mono_time((now * 1e9) as u64);
        fill(event);
        let bytes = capnp::serialize::write_message_to_words(&message);
        state.update(now, &[bytes]).unwrap();
    }
    fn state(car: impl FnOnce(car_state::Builder<'_>)) -> State {
        let names = ["carState", "liveCalibration", "carControl"];
        let mut state = State::new(&names, Options::default()).unwrap();
        send(&mut state, NOW, |event| {
            let _ = event.init_live_calibration();
        });
        send(&mut state, NOW, |event| {
            event.init_car_control().set_lat_active(true);
        });
        send(&mut state, NOW, |event| {
            let mut cs = event.init_car_state();
            cs.set_gear_shifter(GearShifter::Drive);
            cs.set_v_ego(13.);
            cs.set_carrot_cruise(1);
            cs.set_can_valid(true);
            car(cs);
        });
        state
    }
    fn linked(mode: i32) -> Parallax {
        let mut controls = SubMaster::detached(&["controlsState"], Options::default()).unwrap();
        send(&mut controls.state, NOW, |event| {
            event.init_controls_state().set_curvature(0.001);
        });
        Parallax {
            link: Some(Link {
                controls,
                sound: None,
            }),
            mode,
            ..Parallax::default()
        }
    }
    fn params(mode: i32) -> (tempfile::TempDir, Params) {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(root.path(), "d").unwrap();
        params
            .put("CarrotCruiseMode", mode.to_string().as_bytes())
            .unwrap();
        (root, params)
    }
    fn meta(frame_id: u32) -> FrameMeta {
        FrameMeta {
            frame_id,
            timestamp_sof: 19_960_000_000,
            timestamp_eof: 19_980_000_000,
        }
    }
    fn frame(state: &State) -> Frame<'_> {
        let event::CarState(car) = state
            .topic("carState")
            .unwrap()
            .event()
            .unwrap()
            .which()
            .unwrap()
        else {
            panic!("carState")
        };
        Frame {
            state,
            car: car.unwrap(),
            main: meta(7),
            extra: meta(7),
            calibrated: true,
        }
    }
    fn prediction() -> DrivingPrediction {
        let slices = [
            ("lane_lines", [0, 528]),
            ("lane_lines_prob", [528, 536]),
            ("road_edges", [536, 800]),
            ("meta", [800, 855]),
            ("desire_pred", [855, 887]),
            ("pose", [887, 899]),
            ("wide_from_device_euler", [899, 905]),
            ("road_transform", [905, 917]),
            ("plan", [917, 1907]),
            ("lead", [1907, 2051]),
            ("lead_prob", [2051, 2054]),
            ("desire_state", [2054, 2062]),
        ]
        .into_iter()
        .map(|(name, range)| (name.to_owned(), range))
        .collect();
        let values = vec![0.; 2062];
        DrivingPrediction::parse(&RawOutputs::new(&values, &slices).unwrap()).unwrap()
    }
    fn reply(mode: f32) -> Box<Reply> {
        let mut scene = [0.; SCENE];
        for (i, x) in scene[..5].iter_mut().enumerate() {
            *x = i as f32 * 10.;
        }
        Box::new(Reply {
            mode,
            acceleration: -0.5,
            curvature: if mode == 2. { 0.002 } else { 0. },
            stop: 1.,
            scene,
            noo: None,
        })
    }
    fn prepare(parallax: &mut Parallax, mode: i32, frame: &Frame<'_>) -> Input {
        let image = [100; 64 * 64];
        // SAFETY: the image outlives the call.
        let luma = unsafe { Luma::from_mapping(image.as_ptr(), 64, 64, 64) };
        let (_root, params) = params(mode);
        let wide = (luma, [1344., 760., 425.25], [0.; 3]);
        parallax.prepare(Some(Profile::Standard), &params, frame, wide, None, NOW)
    }
    fn overlay(mode: i32, frame: &Frame<'_>, reply: Box<Reply>, now: [f64; 2]) -> Overlay {
        let (_root, params) = params(mode);
        linked(mode).overlay(&params, frame, Some(reply), &prediction(), false, now)
    }

    #[test]
    fn each_mode_asks_for_its_own_part_and_keeps_history_otherwise() {
        type Car = fn(car_state::Builder<'_>);
        let cases: [(i32, Car, Option<f32>); 13] = [
            (0, |_| {}, None),
            (1, |_| {}, Some(1.)),
            (2, |_| {}, Some(2.)),
            (4, |_| {}, None),
            // Not selected or a pedal held: history only.
            (2, |mut cs| cs.set_carrot_cruise(0), Some(0.)),
            (2, |mut cs| cs.set_gas_pressed(true), Some(0.)),
            (2, |mut cs| cs.set_soft_hold_active(1), Some(0.)),
            (3, |_| {}, Some(0.)),
            (3, |mut cs| cs.set_parallax_auto_state(CROSSING), Some(2.)),
            (3, |mut cs| cs.set_parallax_auto_state(CURVE), Some(1.)),
            (3, |mut cs| cs.set_parallax_auto_state(READY), Some(6.)),
            (3, |mut cs| cs.set_parallax_auto_state(2), Some(0.)),
            (2, |mut cs| cs.set_gear_shifter(GearShifter::Reverse), None),
        ];
        for (i, (mode, car, expected)) in cases.into_iter().enumerate() {
            let state = state(car);
            let input = prepare(&mut linked(0), mode, &frame(&state));
            assert_eq!(input.sample.map(|sample| sample[0]), expected, "case {i}");
        }
    }

    #[test]
    fn a_stale_or_mismatched_input_restarts_the_history() {
        let good = state(|_| {});
        let asks = |frame: &Frame<'_>, parallax: &mut Parallax| {
            prepare(parallax, 2, frame).sample.is_some()
        };
        assert!(asks(&frame(&good), &mut linked(2)));
        // controlsState is received after the clock was read for this frame.
        let mut next = linked(2);
        send(
            &mut next.link.as_mut().unwrap().controls.state,
            NOW + 0.01,
            |event| {
                event.init_controls_state().set_curvature(0.001);
            },
        );
        assert!(asks(&frame(&good), &mut next));
        let mut skewed = frame(&good);
        skewed.extra.timestamp_sof += 11_000_000;
        assert!(!asks(&skewed, &mut linked(2)));
        let mut late = frame(&good);
        late.main.timestamp_eof -= 200_000_000;
        assert!(!asks(&late, &mut linked(2)));
        let mut uncalibrated = frame(&good);
        uncalibrated.calibrated = false;
        assert!(!asks(&uncalibrated, &mut linked(2)));
        for (speed, raw, expected) in [(-0.001, 0., true), (-0.001, 0.1, false), (-1., 0., false)] {
            let state = state(|mut cs| {
                cs.set_v_ego(speed);
                cs.set_v_ego_raw(raw);
                cs.set_standstill(true);
            });
            assert_eq!(
                asks(&frame(&state), &mut linked(2)),
                expected,
                "{speed} {raw}"
            );
        }
        // No Parallax graph: nothing is read or kept.
        let mut idle = linked(2);
        let (_root, params) = params(2);
        let luma = unsafe { Luma::from_mapping([0u8; 4].as_ptr(), 0, 0, 0) };
        let wide = (luma, [0.; 3], [0.; 3]);
        let input = idle.prepare(None, &params, &frame(&good), wide, None, NOW);
        assert!(input.sample.is_none() && input.noo.is_none() && idle.link.is_none());
    }

    #[test]
    fn only_a_matching_answer_in_time_becomes_a_candidate() {
        let good = state(|_| {});
        let intime = [NOW - 0.03, NOW];
        let ok = overlay(2, &frame(&good), reply(2.), intime);
        assert_eq!((ok.mode, ok.acceleration, ok.curvature), (2, -0.5, 0.002));
        assert!(ok.should_stop && ok.scene.is_some());
        let mode = |frame: &Frame<'_>, reply, now| overlay(2, frame, reply, now).mode;
        assert_eq!(mode(&frame(&good), reply(1.), intime), 0);
        assert_eq!(mode(&frame(&good), reply(2.), [NOW - 0.051, NOW]), 0);
        for (acceleration, curvature, stop) in [
            (-3.6, 0., 0.),
            (2.1, 0., 0.),
            (f32::NAN, 0., 0.),
            (0., f32::NAN, 0.),
            (0., 0., 0.5),
        ] {
            let bad = Box::new(Reply {
                acceleration,
                curvature,
                stop,
                ..*reply(2.)
            });
            assert_eq!(mode(&frame(&good), bad, intime), 0);
        }
        let mut curved = reply(1.);
        curved.curvature = 0.001;
        assert_eq!(overlay(1, &frame(&good), curved, intime).mode, 0);
        let pedal = state(|mut cs| cs.set_brake_pressed(true));
        assert_eq!(mode(&frame(&pedal), reply(2.), intime), 0);
        // Mode 3 echoes its section, and never asks to stop in a slow-down one.
        for (section, wire, stop) in [(SECTION, 2., true), (STOPPED_LEAD, 1., false)] {
            let auto = state(|mut cs| cs.set_parallax_auto_state(section));
            let out = overlay(3, &frame(&auto), reply(wire), intime);
            assert_eq!((out.mode, out.section, out.should_stop), (3, section, stop));
        }
    }

    #[test]
    fn the_noo_readout_replaces_only_what_it_was_admitted_for() {
        let good = state(|_| {});
        let run = |mode, wire| {
            let mut reply = reply(wire);
            reply.noo = Some(Corrections {
                base: Some(0.01),
                steering: Some(0.018),
            });
            overlay(mode, &frame(&good), reply, [NOW - 0.03, NOW])
        };
        let steered = run(2, 2.);
        assert_eq!((steered.base, steered.head_curvature), (Some(0.01), 0.018));
        assert!(steered
            .noo
            .is_some_and(|noo| noo.active && noo.before == 0.002));
        // The correction outlives a rejected Parallax answer.
        let rejected = run(2, 1.);
        assert_eq!((rejected.base, rejected.curvature), (Some(0.01), 0.));
        assert!(rejected.noo.is_some_and(|noo| !noo.active));
    }

    #[test]
    fn only_a_fresh_ready_answer_with_noo_publishes_a_forecast_and_never_an_action() {
        let auto = state(|mut cs| cs.set_parallax_auto_state(READY));
        let ready = frame(&auto);
        let mut row = reply(6.);
        (row.acceleration, row.curvature, row.stop) = (0., 0., 0.);
        row.scene = [0.; SCENE];
        let source = ready.main.timestamp_eof - 50_000_000;
        row.scene[..3].copy_from_slice(&[-1.5, 10., 7.]);
        row.scene[4] = (ready.main.frame_id - 1) as f32;
        for (i, shift) in [48, 32, 16, 0].into_iter().enumerate() {
            row.scene[5 + i] = ((source >> shift) & 65535) as f32;
        }
        let now = [NOW - 0.03, NOW];
        // The standard graph has no second model to agree with.
        assert!(overlay(3, &ready, row.clone(), now).noo.is_none());
        row.noo = Some(Corrections {
            base: None,
            steering: None,
        });
        let out = overlay(3, &ready, row.clone(), now);
        let mut message = capnp::message::Builder::new_default();
        let mut model = message.init_root::<event::Builder>().init_model_v2();
        out.write(model.reborrow(), 0.).unwrap();
        let model = model.into_reader();
        assert_eq!(model.get_action().unwrap().get_parallax_mode(), 0);
        assert!(!model.has_parallax_scene());
        let forecast = model
            .get_noo_readout()
            .unwrap()
            .get_ready_forecast()
            .unwrap();
        assert!(forecast.get_present() && !forecast.get_parked_test());
        assert_eq!(forecast.get_source_eof(), source);
        assert_eq!(
            (
                forecast.get_accel(),
                forecast.get_speed3(),
                forecast.get_speed5()
            ),
            (-1.5, 10., 7.)
        );
        for none in [
            overlay(3, &ready, row.clone(), [NOW - 0.051, NOW]),
            overlay(2, &ready, row.clone(), now),
            overlay(3, &frame(&state(|_| {})), row, now),
        ] {
            assert!(none.noo.unwrap().ready.is_none());
        }
    }

    #[test]
    fn an_overlay_is_published_beside_the_stock_action() {
        let good = state(|_| {});
        let out = overlay(2, &frame(&good), reply(2.), [NOW - 0.03, NOW]);
        let mut message = capnp::message::Builder::new_default();
        let mut model = message.init_root::<event::Builder>().init_model_v2();
        model.reborrow().init_action().set_desired_curvature(0.003);
        out.write(model.reborrow(), 0.003).unwrap();
        let model = model.into_reader();
        let action = model.get_action().unwrap();
        assert_eq!(action.get_desired_curvature(), 0.003);
        assert_eq!(action.get_parallax_mode(), 2);
        assert_eq!(action.get_parallax_curvature(), 0.002);
        assert!(action.get_parallax_should_stop() && action.get_lane_assist_on());
        assert_eq!(model.get_parallax_head().unwrap().to_str().unwrap(), HEAD);
        assert_eq!(
            model
                .get_parallax_scene()
                .unwrap()
                .get_leads()
                .unwrap()
                .len(),
            3
        );
        assert!(!model.get_noo_readout().unwrap().get_present());
        let mut scene = reply(2.).scene;
        assert!(usable_scene(&scene));
        scene[3] = scene[2];
        assert!(!usable_scene(&scene));
    }
}
