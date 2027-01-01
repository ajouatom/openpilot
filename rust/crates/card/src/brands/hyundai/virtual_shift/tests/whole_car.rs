//! The whole Hyundai port on an Ioniq 5 PE behind a camera SCC: synthetic CAN and
//! carControl in, the cruise messages it really sends out.
use super::super::super::{
    wire::{values, CanWriter, Values},
    Hyundai, ParamsInput, Setup,
};
use super::super::{engine, Gearbox, NEED};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::{
    car_capnp::{
        car_control::{self, actuators::LongControlState, h_u_d_control::VisualAlert},
        car_state::{self, button_event::Type},
    },
    log_capnp::{event, model_data_v2},
};
use openpilot_messaging::state::{Options, State as Subscriptions};
use openpilot_params::Params;

/// SCC_CONTROL on the car's bus.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Scc {
    mode: u8,
    /// The larger of aReqRaw and aReqValue.
    accel: f64,
    stop: bool,
}

struct Rig {
    hyundai: Hyundai,
    writer: CanWriter,
    settings: Params,
    _root: tempfile::TempDir,
    now: u64,
    cycle: u32,
    /// The wheel's own counter runs 0 to 14.
    counter: u32,
    /// Its frames come in the cycles in which SCC goes out, or in the others.
    wheel_phase: u32,
    paddles: [bool; 2],
    /// CRUISE_BUTTONS of the wheel, and those and LFA_BTN of every copy for the camera.
    button: f64,
    copies: Vec<[f64; 2]>,
    /// Pressed by another node: a second frame with the counter of the wheel's.
    other: [bool; 2],
    enabled: bool,
    gas: f64,
    brake: bool,
    kph: f64,
    gear: f64,
    /// What controlsd asks for while the foot is off, and the planner's target.
    accel: f64,
    target: f64,
    parallax: bool,
    stopping: bool,
    fcw: bool,
    /// d_rel and v_rel of leadOne and leadTwo. None: radarState has stopped.
    leads: Option<[Option<(f32, f32)>; 2]>,
    radar: Subscriptions,
    scc: Vec<Scc>,
    buttons: Vec<Type>,
    /// virtualGear and virtualRpm of every cycle.
    shown: Vec<(u8, f32)>,
    /// virtualShiftAuto and virtualShiftRange of the last cycle.
    auto: (bool, u8),
    pause: Vec<bool>,
    /// The upper jerk limit of every SCC message.
    jerks: Vec<f64>,
    /// VIBRATE of every CCNC_0x162.
    shakes: Vec<bool>,
    /// Panda is asked to keep the paddles from the car: in the last cycle, and in how
    /// many since `clear`.
    hidden: bool,
    asked: u32,
    limiter: SpeedLimiter,
    /// cruiseState.nonAdaptive was set in one of the cycles since `clear`.
    stranger: bool,
    /// The car's own 0x400 comes in the next cycle.
    stock_view: bool,
    /// Every 0x400 of ours: the cycle and byte 4.
    views: Vec<(u32, u8)>,
    /// modelV2.meta.desireLog. None: neither modelV2 nor the camera's 0x1ea comes.
    desire_log: Option<&'static str>,
    /// AUTOLANECHANGE_MSG of every ADRV_0x1ea of ours.
    texts: Vec<f64>,
    /// STEERING_ANGLE and the unsigned STEERING_RATE of 0x125.
    wheel: [f64; 2],
    /// Latitude and longitude of 0x206.
    place: Option<[f64; 2]>,
}

/// The car's own speed limiter with panda in front of it.
#[derive(Default)]
struct SpeedLimiter {
    on: bool,
    /// Cycles in which SCC said cruise, or did not: the car follows 0.2 s later.
    cruise: (bool, u32),
    /// Cycles since panda took a press, and until the car answers it.
    taken: Option<u32>,
    due: Option<u32>,
    presses: u32,
    /// It does not answer the button any more.
    deaf: bool,
}

const UP: [bool; 2] = [false, true];
const DOWN: [bool; 2] = [true, false];
const BOTH: [bool; 2] = [true, true];

impl Rig {
    /// Driving at 60 km/h in D, openpilot engaged at will, nothing pressed.
    fn new(setting: &str) -> Self {
        let root = tempfile::tempdir().unwrap();
        let open = || Params::open(root.path(), "d").unwrap();
        let settings = open();
        for (key, value) in [
            ("HyundaiCameraSCC", "2"),
            ("ControlsReady", "1"),
            ("AutoEngage", "2"), // cruise main on
            ("CarrotCruiseDecel", "-1"),
            ("CarrotCruiseAtcDecel", "80"),
            ("VirtualShiftTest", setting),
        ] {
            settings.put(key, value.as_bytes()).unwrap();
        }
        let fingerprints = vec![
            (
                0,
                vec![
                    (0x35, 32),
                    (0x60, 32),
                    (0xa0, 24),
                    (0xea, 24),
                    (0x175, 24),
                    (0x1aa, 16),
                    (0x1cf, 8),
                    (0x2e0, 32),
                ],
            ),
            (
                2,
                vec![
                    (0x12a, 16),
                    (0xcb, 24),
                    (0x162, 32),
                    (0x1a0, 32),
                    (0x1e0, 16),
                ],
            ),
        ];
        let params = Hyundai::parameters(ParamsInput {
            candidate: "HYUNDAI_IONIQ_5_PE",
            fingerprints: &fingerprints,
            firmware: &[],
            alpha_long: true,
            is_release: false,
            settings: &settings,
        })
        .unwrap();
        let dbc = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../opendbc_repo/opendbc/dbc");
        let hyundai = Hyundai::new(Setup {
            params_bytes: &capnp::serialize::write_message_to_words(&params),
            dbc_root: &dbc,
            settings: open(),
            fingerprints: &fingerprints,
            now_ns: 1_000_000_000,
        })
        .unwrap();
        assert!(hyundai.state.config.longitudinal);
        let mut rig = Self {
            hyundai,
            writer: CanWriter::new(&dbc.join("hyundai_canfd_generated.dbc")).unwrap(),
            settings,
            _root: root,
            now: 1_000_000_000,
            cycle: 0,
            counter: 0,
            wheel_phase: 0,
            paddles: [false; 2],
            button: 0.,
            copies: Vec::new(),
            other: [false; 2],
            enabled: false,
            gas: 0.,
            brake: false,
            kph: 60.,
            gear: 5.,
            accel: 0.,
            target: 0.,
            parallax: false,
            stopping: false,
            fcw: false,
            leads: Some([None; 2]),
            radar: Subscriptions::new(&["radarState"], Options::default()).unwrap(),
            scc: Vec::new(),
            buttons: Vec::new(),
            shown: Vec::new(),
            auto: (false, 0),
            pause: Vec::new(),
            jerks: Vec::new(),
            shakes: Vec::new(),
            hidden: false,
            asked: 0,
            limiter: SpeedLimiter::default(),
            stranger: false,
            stock_view: false,
            views: Vec::new(),
            desire_log: None,
            texts: Vec::new(),
            wheel: [0.; 2],
            place: None,
        };
        rig.run(400);
        rig
    }

    /// Engaged and in the engine mode, in fourth gear, with the paddles.
    fn driving() -> Self {
        let mut car = Self::new("1");
        car.enabled = true;
        car.switch();
        assert_eq!((car.shown.last().unwrap().0, car.auto.0), (4, true));
        car.press(BOTH);
        assert_eq!((car.shown.last().unwrap().0, car.auto.0), (4, false));
        car
    }

    fn frame(&mut self, name: &str, bus: u8, signals: &[(&str, f64)]) -> Frame {
        let mut data: Values = values(signals);
        data.entry("COUNTER".into())
            .or_insert_with(|| f64::from(self.cycle % 256));
        self.writer.frame(name, bus, &data, None).unwrap()
    }

    fn radar_state(&mut self) {
        let Some(leads) = self.leads else {
            return;
        };
        let mut message = capnp::message::Builder::new_default();
        let mut event = message.init_root::<event::Builder<'_>>();
        event.set_valid(true);
        event.set_log_mono_time(self.now);
        let mut radar = event.init_radar_state();
        for (index, lead) in leads.into_iter().enumerate() {
            let mut out = if index == 0 {
                radar.reborrow().init_lead_one()
            } else {
                radar.reborrow().init_lead_two()
            };
            if let Some((d_rel, v_rel)) = lead {
                out.set_status(true);
                out.set_d_rel(d_rel);
                out.set_v_rel(v_rel);
            }
        }
        let bytes = capnp::serialize::write_message_to_words(&message);
        self.radar.update(self.now as f64 * 1e-9, &[bytes]).unwrap();
    }

    fn cycle(&mut self) {
        self.cycle += 1;
        self.now += 10_000_000;
        let speed = self.kph;
        let mut frames = Vec::new();
        for (name, bus, signals) in [
            (
                "ACCELERATOR",
                0,
                vec![("ACCELERATOR_PEDAL", self.gas * 255.), ("GEAR", self.gear)],
            ),
            (
                "WHEEL_SPEEDS",
                0,
                vec![
                    ("WHEEL_SPEED_1", speed),
                    ("WHEEL_SPEED_2", speed),
                    ("WHEEL_SPEED_3", speed),
                    ("WHEEL_SPEED_4", speed),
                ],
            ),
            (
                "TCS",
                0,
                vec![("DriverBraking", f64::from(u8::from(self.brake)))],
            ),
            ("ESP_STATUS", 0, vec![]),
            ("MDPS", 0, vec![]),
            (
                "STEERING_SENSORS",
                0,
                vec![
                    ("STEERING_ANGLE", self.wheel[0]),
                    ("STEERING_RATE", self.wheel[1]),
                ],
            ),
            ("CRUISE_BUTTONS_ALT", 0, vec![("CLU_SPEED", speed)]),
            ("BLINKERS", 0, vec![]),
            ("SCC_CONTROL", 2, vec![("MainMode_ACC", 1.)]),
            ("LFA_ALT", 2, vec![]),
            ("LFA", 2, vec![]),
            ("LFAHDA_CLUSTER", 2, vec![]),
            ("CCNC_0x162", 2, vec![]),
        ] {
            frames.push(self.frame(name, bus, &signals));
        }
        if self.desire_log.is_some() {
            frames.push(self.frame("ADRV_0x1ea", 2, &[]));
        }
        if let Some([north, east]) = self.place.filter(|_| self.cycle.is_multiple_of(10)) {
            frames.push(self.frame(
                "CANFD_VEHICLE_POSITION_206",
                0,
                &[("LATITUDE", north), ("LONGITUDE", east)],
            ));
        }
        frames.push(self.speed_limiter());
        if (self.cycle + self.wheel_phase).is_multiple_of(2) {
            self.counter = (self.counter + 1) % 15;
            let other = Some(self.other).filter(|other| *other != [false; 2]);
            for paddles in [Some(self.paddles), other].into_iter().flatten() {
                let [left, right] = paddles.map(|down| f64::from(u8::from(down)));
                frames.push(self.frame(
                    "CRUISE_BUTTONS",
                    0,
                    &[
                        ("COUNTER", f64::from(self.counter)),
                        ("LEFT_PADDLE", left),
                        ("RIGHT_PADDLE", right),
                        ("CRUISE_BUTTONS", self.button),
                    ],
                ));
            }
        }
        if std::mem::take(&mut self.stock_view) {
            frames.push(Frame {
                address: 0x400,
                data: vec![0; 8],
                bus: 0,
            });
        }
        if self.cycle.is_multiple_of(5) {
            self.radar_state();
        }
        // carControl answers the carState of the last cycle.
        let before = self
            .hyundai
            .state
            .out
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let foot = before.get_gas_pressed();
        let paused = before.get_paddle_pause();
        let active = self.enabled && !foot && !paused;
        // A paused planner starts anew in every cycle: it repeats what the car does.
        let target = if paused {
            before.get_a_ego()
        } else {
            self.target as f32
        };
        let packets = [Packet {
            mono_time: self.now,
            frames,
        }];
        let state = self.hyundai.update(&packets, self.now).unwrap();
        let cs = state.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        assert!(cs.get_can_valid() || self.cycle < 400);
        for event in cs.get_button_events().unwrap() {
            if event.get_pressed() {
                self.buttons.push(event.get_type().unwrap());
            }
        }
        self.shown
            .push((cs.get_virtual_gear(), cs.get_virtual_rpm()));
        self.auto = (cs.get_virtual_shift_auto(), cs.get_virtual_shift_range());
        self.pause.push(cs.get_paddle_pause());
        self.stranger |= cs.get_cruise_state().unwrap().get_non_adaptive();
        let mut control = capnp::message::Builder::new_default();
        let mut cc = control.init_root::<car_control::Builder<'_>>();
        cc.set_enabled(self.enabled);
        cc.set_lat_active(true);
        cc.set_long_active(self.enabled && !foot);
        cc.reborrow()
            .init_cruise_control()
            .set_override(self.enabled && foot);
        let mut hud = cc.reborrow().init_hud_control();
        hud.set_visual_alert(if self.fcw {
            VisualAlert::Fcw
        } else {
            VisualAlert::None
        });
        let mut actuators = cc.init_actuators();
        actuators.set_a_target(target);
        actuators.set_parallax_active(self.parallax);
        actuators.set_accel(if active { self.accel as f32 } else { 0. });
        actuators.set_long_control_state(match (active, self.stopping) {
            (false, _) => LongControlState::Off,
            (_, true) => LongControlState::Stopping,
            _ => LongControlState::Pid,
        });
        let radar = self.radar.topic("radarState").unwrap();
        let leads = match radar.event().unwrap().which().unwrap() {
            event::Which::RadarState(leads) if radar.valid && radar.alive => Some(leads.unwrap()),
            _ => None,
        };
        let mut model = capnp::message::Builder::new_default();
        let mut meta = model.init_root::<model_data_v2::Builder<'_>>().init_meta();
        meta.set_desire_log(self.desire_log.unwrap_or_default());
        let model = self.desire_log.map(|_| model.get_root_as_reader().unwrap());
        let output = self
            .hyundai
            .apply(super::super::super::ApplyInput {
                control: control.get_root_as_reader().unwrap(),
                now_ns: self.now + 1_000_000,
                subscribers: Some(&self.radar),
                initialized: true,
                lateral_ready: true,
                impact_reboot: false,
                vision: None,
                monotonic_ns: self.now + 1_000_000,
                model,
                radar: leads,
            })
            .unwrap();
        let asks = output
            .can
            .iter()
            .filter(|f| (f.address, f.bus) == (0x1cf, 0));
        self.hidden = false;
        for frame in asks {
            // Panda takes it as a request and refuses anything else.
            assert!(
                matches!((frame.data[2], frame.data[3]), (0 | 0x20, 0x20)),
                "nothing is pressed, or the button of the speed limiter"
            );
            self.hidden = true;
            if frame.data[2] == 0x20 && self.limiter.taken.is_none_or(|cycles| cycles >= 15) {
                (self.limiter.taken, self.limiter.due) = (Some(0), Some(7));
                self.limiter.presses += 1;
            }
        }
        self.asked += u32::from(self.hidden);
        for frame in &output.can {
            let read = |message: &str, name: &str| {
                let message = self.writer.packer.dbc.message(message).unwrap();
                let signal = message.signals.iter().find(|s| s.name == name).unwrap();
                signal.physical(&signal.raw(&frame.data).unwrap()).unwrap()
            };
            if (frame.address, frame.bus) == (0x1cf, 2) {
                let names = ["CRUISE_BUTTONS", "LFA_BTN"];
                self.copies
                    .push(names.map(|name| read("CRUISE_BUTTONS", name)));
            }
            if (frame.address, frame.bus) == (0x400, 0) {
                self.views.push((self.cycle, frame.data[4]));
            }
            if (frame.address, frame.bus) == (0x1ea, 0) {
                self.texts.push(read("ADRV_0x1ea", "AUTOLANECHANGE_MSG"));
            }
            if (frame.address, frame.bus) == (0x162, 0) {
                self.shakes.push(read("CCNC_0x162", "VIBRATE") == 1.);
            }
            if (frame.address, frame.bus) == (0x1a0, 0) {
                let read = |name: &str| read("SCC_CONTROL", name);
                self.jerks.push(read("JerkUpperLimit"));
                let cruise = read("ACCMode") > 0.;
                if self.limiter.cruise.0 != cruise {
                    self.limiter.cruise = (cruise, 0);
                }
                let asked = ["aReqValue", "aReqRaw"].map(read);
                assert!(
                    asked.iter().all(|accel| (-4.001..2.501).contains(accel)),
                    "panda drops the whole message for either one: {asked:?}"
                );
                self.scc.push(Scc {
                    mode: read("ACCMode") as u8,
                    accel: read("aReqValue").max(read("aReqRaw")),
                    stop: read("StopReq") == 1.,
                });
            }
        }
    }

    /// 0x2E0: the limiter, and 126 for the regen level in cruise.
    fn speed_limiter(&mut self) -> Frame {
        let limiter = &mut self.limiter;
        limiter.cruise.1 += 1;
        limiter.taken = limiter.taken.map(|cycles| cycles + 1);
        let (says, cycles) = limiter.cruise;
        // Out of the cruise 0.2 s after SCC, but taken for in it at once.
        let cruise = says || cycles < 20;
        limiter.due = limiter.due.map(|cycles| cycles - 1);
        if limiter.due == Some(0) {
            limiter.due = None;
            limiter.on ^= !cruise && !limiter.deaf;
        }
        let on = f64::from(u8::from(limiter.on));
        let mut frame = self.frame("MANUAL_SPEED_LIMIT_ASSIST", 0, &[("MSLA_ENABLED", on)]);
        frame.data[13] = if cruise { 126 } else { 80 };
        let address = [0xe0, 0x02];
        let crc = frame.data[2..]
            .iter()
            .chain(&address)
            .fold(0_u16, |crc, byte| {
                (0..8).fold(crc ^ (u16::from(*byte) << 8), |crc, _| {
                    (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 }
                })
            });
        frame.data[..2].copy_from_slice(&(crc ^ 0x9f5b).to_le_bytes());
        frame
    }

    fn run(&mut self, cycles: u32) {
        for _ in 0..cycles {
            self.cycle();
        }
    }

    /// Only what follows counts.
    fn clear(&mut self) {
        self.scc.clear();
        self.buttons.clear();
        self.shown.clear();
        self.pause.clear();
        self.jerks.clear();
        self.shakes.clear();
        self.asked = 0;
        self.limiter.presses = 0;
        self.stranger = false;
    }

    /// Paddles down for 0.1 s, and 1.4 s more.
    fn press(&mut self, paddles: [bool; 2]) {
        self.paddles = paddles;
        self.run(10);
        self.paddles = [false; 2];
        self.run(140);
    }

    /// Both paddles down for 0.6 s: the mode goes on or off. And 1.4 s more.
    fn switch(&mut self) {
        self.paddles = BOTH;
        self.run(60);
        self.paddles = [false; 2];
        self.run(140);
    }

    /// Runs of the same ACCMode and acceleration: (mode, accel, frames).
    fn runs(&self) -> Vec<(u8, f64, usize)> {
        let mut out: Vec<(u8, f64, usize)> = Vec::new();
        for scc in &self.scc {
            match out.last_mut() {
                Some(last) if last.0 == scc.mode && (last.1 - scc.accel).abs() < 0.006 => {
                    last.2 += 1;
                }
                _ => out.push((scc.mode, scc.accel, 1)),
            }
        }
        out
    }

    fn modes(&self) -> Vec<u8> {
        let mut modes: Vec<_> = self.scc.iter().map(|scc| scc.mode).collect();
        modes.dedup();
        modes
    }

    fn last(&self) -> Scc {
        *self.scc.last().unwrap()
    }
}

/// What the DBC's 0.01 m/s2 make of an acceleration.
fn sent(accel: f64, expected: f64) -> bool {
    (accel - expected).abs() < 0.0101
}

#[test]
fn with_the_setting_off_the_paddles_do_what_they_always_did() {
    let mut car = Rig::new("0");
    car.enabled = true;
    car.accel = 0.8;
    car.run(50);
    car.clear();
    for paddles in [BOTH, UP, DOWN] {
        car.press(paddles);
    }
    assert!(car.shown.iter().all(|shown| *shown == (0, 0.)));
    assert_eq!(
        car.buttons,
        [Type::PaddleLeft, Type::PaddleRight, Type::PaddleLeft],
        "both together count as the left one"
    );
    assert_eq!(car.modes(), [1, 0, 1, 0, 1, 0, 1]);
    assert!(car.pause.contains(&true));
    assert!(sent(car.last().accel, 0.8), "the planner may push");
}

/// The camera's own cruise waits, so its copy gets a SET and an LFA press every 2 s. Python
/// puts them over the cancel, the gap or the RES that the driver presses.
#[test]
fn the_camera_gets_what_the_driver_presses_and_no_set_in_its_place() {
    let mut car = Rig::new("0");
    car.enabled = true;
    for button in [0., 1., 2., 3., 4.] {
        car.button = button;
        car.run(2);
        car.copies.clear();
        car.run(400);
        assert_eq!(car.copies.len(), 200);
        let ours = car.copies.iter().filter(|copy| **copy != [button, 0.]);
        assert_eq!(ours.count() > 0, button == 0., "{button}");
    }
}

#[test]
fn foot_off_it_slows_with_the_engine_and_never_pushes() {
    for parallax in [false, true] {
        let mut car = Rig::driving();
        car.parallax = parallax;
        for (gear, paddles) in [(4, None), (3, Some(DOWN)), (2, Some(DOWN)), (3, Some(UP))] {
            if let Some(paddles) = paddles {
                car.press(paddles);
            }
            let brake = -Gearbox::default().brake(60., gear);
            for (accel, expected) in [(1.5, brake), (0., brake), (brake - 1., brake - 1.)] {
                car.accel = accel;
                car.run(100);
                car.clear();
                car.run(20);
                assert_eq!(car.modes(), [1]);
                let sent_accel = car.last().accel;
                assert!(sent(sent_accel, expected), "{gear} {accel}: {sent_accel}");
            }
        }
    }
}

#[test]
fn a_planner_that_brakes_harder_than_the_engine_is_not_slowed_down() {
    let mut car = Rig::driving();
    let engine = -Gearbox::default().brake(60., 4);
    car.accel = 1.;
    car.run(100);
    assert!(sent(car.last().accel, engine));
    for (planner, expected) in [(-3., -3.), (0., engine), (-1.2, -1.2), (1., engine)] {
        car.accel = planner;
        car.clear();
        car.run(2);
        assert_eq!(car.scc.len(), 1);
        assert!(
            sent(car.last().accel, expected),
            "{planner}: {:?}",
            car.last()
        );
    }
}

/// The engine has slowed the car below the speed of the plan: accel, which has that error in
/// it, says less than the target.
#[test]
fn behind_a_car_the_engine_mode_brakes_as_hard_as_the_plan_wants() {
    for (leads, counts) in [
        (Some([Some((40., -5.)), None]), true),
        (Some([None, Some((32., -3.))]), true),
        (Some([Some((90., 8.)), Some((32., -3.))]), true),
        (Some([Some((15., 1.)), None]), true), // near, and only just goes away
        (Some([Some((9., 3.)), None]), true),  // has cut in, faster than we are
        (Some([Some((90., -16.)), None]), true), // stands
        (Some([Some((115., 8.)), None]), false), // goes away: braking for something else
        (Some([None, Some((85., 7.))]), false),
        (Some([Some((115., 8.)), Some((85., 7.))]), false),
        (Some([Some((70., -1.)), None]), false),
        (Some([None; 2]), false), // a limit, a light or a bend
        (None, false),            // radarState has stopped
    ] {
        let mut car = Rig::driving();
        car.accel = 0.5;
        car.leads = leads;
        car.run(2000); // long after the paddles that switched the mode on
        let engine = car.last().accel;
        assert!((-1. ..-0.2).contains(&engine), "{engine}");
        car.target = -2.;
        car.clear();
        car.run(100);
        assert_eq!(car.modes(), [1]);
        let sent_now = car.scc.iter().map(|scc| scc.accel);
        let asked: Vec<f64> = std::iter::once(engine).chain(sent_now).collect();
        let steps = asked.windows(2).map(|two| two[0] - two[1]);
        let hardest = steps.fold(0., f64::max);
        assert!(hardest < 0.071, "3 m/s3, {leads:?}: {hardest}");
        let expected = if counts { -2. } else { engine };
        assert!(
            sent(car.last().accel, expected),
            "{leads:?} {:?}",
            car.last()
        );
        // What controlsd itself asks for goes out at once, as ever.
        car.accel = -3.;
        car.run(2);
        assert!(sent(car.last().accel, -3.), "{:?}", car.last());
        // The target may go under the least that accel can be (route 73 segment 9, 17.6 s).
        (car.accel, car.target) = (-4., -4.32);
        car.run(100);
        assert!(sent(car.last().accel, -4.), "{:?}", car.last());
    }
}

/// The car ahead speeds up or is gone: what was added for it goes as it came, 3 m/s3.
#[test]
fn the_braking_for_a_car_ahead_goes_as_it_came() {
    for gone in [Some([Some((115., 8.)), None]), Some([None; 2]), None] {
        let mut car = Rig::driving();
        (car.accel, car.target) = (0.5, -2.);
        car.run(2000);
        let engine = car.last().accel;
        car.leads = Some([Some((32., -3.)), None]);
        car.run(100);
        car.clear();
        car.leads = gone;
        car.run(150); // radarState counts for 0.2 s more
        let asked: Vec<f64> = car.scc.iter().map(|scc| scc.accel).collect();
        assert!(sent(asked[0], -2.) && sent(car.last().accel, engine));
        assert!(asked.windows(2).all(|two| two[1] - two[0] < 0.071));
        // Never more than the target, and never less than accel.
        car.leads = Some([Some((32., -3.)), None]);
        car.run(100);
        (car.leads, car.target) = (gone, -0.4);
        car.run(30);
        assert!(car.last().accel > engine.min(-0.4) - 0.02);
        car.accel = -3.;
        car.run(2);
        assert!(sent(car.last().accel, -3.));
    }
}

#[test]
fn lifting_the_foot_starts_no_push_and_brakes_within_a_quarter_second() {
    let mut car = Rig::driving();
    car.accel = 1.5;
    // Speeding up on the pedal, so that aEgo is well above zero.
    car.gas = 0.3;
    for _ in 0..200 {
        car.kph += 0.05;
        car.cycle();
    }
    assert_eq!(car.last().mode, 2);
    car.gas = 0.;
    car.clear();
    car.run(25);
    assert!(car.scc.iter().all(|scc| scc.accel <= 0.), "{:?}", car.scc);
    assert!(sent(
        car.last().accel,
        -Gearbox::default().brake(car.kph, 4)
    ));
}

#[test]
fn every_paddle_opens_the_scc_gap_and_a_refused_shift_only_that() {
    let mut car = Rig::driving();
    for (paddles, gear) in [(UP, 5), (DOWN, 4), (DOWN, 3), (DOWN, 2)] {
        car.clear();
        car.press(paddles);
        assert_eq!(car.shown.last().unwrap().0, gear);
        let runs = car.runs();
        let gap = runs.iter().find(|run| run.0 == 0).unwrap();
        assert!((9..=12).contains(&gap.2), "0.1 s held + 0.1 s: {runs:?}");
        assert!(sent(car.last().accel, -Gearbox::default().brake(60., gear)));
        assert_eq!(car.modes().last(), Some(&1));
        assert!(!car.pause.contains(&true), "the planner goes on");
    }
    car.clear();
    car.press(DOWN);
    assert_eq!(car.shown.last().unwrap().0, 2, "7078 rpm in first");
    assert_eq!(car.modes(), [1, 0, 1], "the cluster would warn");
    // A held paddle reads 0 now and then: SCC waits longer.
    car.clear();
    car.paddles = DOWN;
    car.run(50);
    car.paddles = [false; 2];
    car.run(100);
    let gap = car.runs().into_iter().find(|run| run.0 == 0).unwrap();
    assert!((38..=42).contains(&gap.2), "0.5 s held + 0.3 s: {gap:?}");
    // The other node's press, right behind the wheel's frames: no shift, but the
    // gap it has always opened (route 4d, seg 8).
    car.clear();
    car.other = UP;
    car.run(4);
    car.other = [false; 2];
    car.run(100);
    assert_eq!(car.shown.last().unwrap().0, 2);
    assert_eq!(car.modes(), [1, 0, 1]);
}

/// The car warns about paddles that it sees while SCC is on.
#[test]
fn the_car_sees_no_paddle_while_the_mode_is_on() {
    let asks = |car: &mut Rig| {
        car.clear();
        car.run(20);
        car.asked
    };
    let mut car = Rig::new("1");
    assert!(car.hyundai.state.config.hide_paddles);
    assert_eq!(asks(&mut car), 0, "the car's own regen paddles");
    car.press(UP);
    assert_eq!(asks(&mut car), 0);
    // Both down: from the first frame on, and to the end of the press.
    car.clear();
    car.paddles = BOTH;
    car.run(6);
    assert!(car.asked > 0 && car.shown.last().unwrap().0 == 0);
    car.run(74);
    assert_eq!(car.shown.last().unwrap().0, 4);
    car.paddles = [false; 2];
    car.run(100);
    assert_eq!(
        asks(&mut car),
        10,
        "every 20 ms, for panda lets go after 100 ms"
    );
    car.press(BOTH);
    assert_eq!(asks(&mut car), 10, "with the paddles' gears too");
    car.paddles = BOTH;
    car.run(60);
    assert_eq!(car.shown.last().unwrap().0, 0);
    assert_eq!(asks(&mut car), 10, "still held");
    car.paddles = [false; 2];
    car.run(60);
    assert_eq!(asks(&mut car), 0, "the mode is off");
    car.enabled = true;
    car.run(4);
    assert_eq!(asks(&mut car), 0, "in cruise the left paddle still brakes");
    // Without the setting the car keeps its paddles.
    let mut car = Rig::new("0");
    car.enabled = true;
    assert!(!car.hyundai.state.config.hide_paddles);
    car.press(BOTH);
    assert_eq!(asks(&mut car), 0);
    // Switched on while driving: this panda has not been told that it may.
    car.set("1");
    car.run(150);
    car.switch();
    assert_eq!((car.shown.last().unwrap().0, asks(&mut car)), (4, 0));
}

/// The cluster warned about 17 % of the paddles when SCC was cut within 5 ms, and
/// about 55 % when that waited for the next turn, 10 ms later.
#[test]
fn a_paddle_cuts_the_cruise_in_the_cycle_it_comes_in() {
    for wheel_phase in [0, 1] {
        for gas in [0., 0.3] {
            let mut car = Rig::driving();
            car.wheel_phase = wheel_phase;
            car.gas = gas;
            car.run(60);
            assert_ne!(car.last().mode, 0);
            car.clear();
            car.paddles = UP;
            // The wheel sends every second cycle: this one or the next.
            let this = (car.cycle + 1 + wheel_phase).is_multiple_of(2);
            car.run(if this { 1 } else { 2 });
            assert_eq!(car.last().mode, 0, "phase {wheel_phase}, gas {gas}");
            // From there on every second cycle again.
            let sent = car.scc.len();
            car.run(20);
            assert!((9..=11).contains(&(car.scc.len() - sent)));
        }
    }
}

#[test]
fn the_gear_changes_at_once_and_the_revs_glide_when_the_car_answers() {
    let mut car = Rig::driving();
    let revs = |gear| Gearbox::default().wheel_rpm(60., gear) as f32;
    car.clear();
    car.press(DOWN);
    let press = car.shown.iter().position(|shown| shown.0 == 3).unwrap();
    let rpm: Vec<_> = car.shown[press..].iter().map(|shown| shown.1).collect();
    assert!(
        rpm[..20].iter().all(|rpm| (rpm - revs(4)).abs() < 1.),
        "0.2 s"
    );
    assert!((rpm[28] - (revs(3) + revs(4)) / 2.).abs() < 30., "half-way");
    assert!(rpm[38..].iter().all(|rpm| (rpm - revs(3)).abs() < 1.));
    assert!(rpm.windows(2).all(|two| two[1] >= two[0]));
    // Two quick ones, the second in the middle of the first: no jump.
    car.clear();
    for _ in 0..2 {
        car.paddles = UP;
        car.run(6);
        car.paddles = [false; 2];
        car.run(22);
    }
    car.run(60);
    assert_eq!(car.shown.last().unwrap().0, 5);
    assert!((car.shown.last().unwrap().1 - revs(5)).abs() < 1.);
    let jump = car.shown.windows(2).map(|two| (two[1].1 - two[0].1).abs());
    assert!(jump.fold(0., f32::max) < 60.);
}

/// The same upshift from second gear with the foot down and a steady 0.4 m/s2, one feel
/// after the other: changed while driving, like in Carrot Web.
#[test]
fn each_feel_has_its_own_upshift() {
    let mut car = Rig::driving();
    car.press(DOWN);
    car.press(DOWN);
    car.gas = 0.3;
    car.target = 0.4;
    let rise = |car: &mut Rig, cycles: u32| {
        for _ in 0..cycles {
            car.kph += 0.4 * 3.6 * 0.01;
            car.cycle();
        }
    };
    for (feel, gear, expected) in [
        ("1", 3, &[2, 0, 2][..]),
        ("2", 4, &[2, 0, 1, 2]),
        ("3", 5, &[2, 0, 2]),
        ("", 6, &[2, 0, 2]),
    ] {
        car.put("VirtualShiftFeel", feel);
        car.kph = 50.;
        rise(&mut car, 150);
        assert_eq!(car.last().mode, 2);
        car.clear();
        rise(&mut car, 2);
        car.paddles = UP;
        rise(&mut car, 10);
        car.paddles = [false; 2];
        rise(&mut car, 183);
        assert_eq!(car.shown.last().unwrap().0, gear);
        assert_eq!(car.modes(), expected, "{feel}: {:?}", car.runs());
        let pushed = car.scc.iter().zip(&car.jerks);
        let pushed: Vec<_> = pushed.filter(|(scc, _)| scc.mode == 1).collect();
        if feel == "2" {
            assert!((9..=11).contains(&pushed.len()), "0.2 s: {pushed:?}");
            for (scc, jerk) in pushed {
                assert!((scc.accel - 1.9).abs() < 0.08, "{scc:?}");
                assert!((jerk - 12.7).abs() < 0.01, "{jerk}");
            }
        }
        let shaken = car.shakes.iter().filter(|shake| **shake).count();
        assert_eq!(shaken, if feel == "3" { 3 } else { 0 }, "0.15 s: {feel}");
    }
}

/// Fourth gear, 30% gas, and the push has begun.
fn pushing() -> Rig {
    let mut car = Rig::driving();
    car.put("VirtualShiftFeel", "2");
    car.press(DOWN);
    car.gas = 0.3;
    car.target = 0.5;
    car.run(100);
    car.clear();
    car.paddles = UP;
    car.run(10);
    car.paddles = [false; 2];
    while car.scc.last().is_none_or(|scc| scc.mode != 1) {
        car.cycle();
        assert!(car.scc.len() < 60);
    }
    car.run(4);
    assert!(sent(car.last().accel, 1.5), "at a steady speed");
    car.clear();
    car
}

#[test]
fn the_push_is_gone_in_the_very_cycle_in_which_a_limit_breaks() {
    type Change = fn(&mut Rig);
    let limits: [(&str, Change); 9] = [
        ("foot off", |car| car.gas = 0.),
        ("brake", |car| car.brake = true),
        ("both feet", |car| (car.gas, car.brake) = (0., true)),
        ("less gas", |car| car.gas = 0.24),
        ("cruise off", |car| car.enabled = false),
        ("fcw", |car| car.fcw = true),
        ("out of D", |car| car.gear = 6.),
        ("above 100", |car| car.kph = 130.),
        ("near lead", |car| {
            car.leads = Some([None, Some((15., 0.))]);
            car.radar_state();
        }),
    ];
    for (name, change) in limits {
        let mut car = pushing();
        change(&mut car);
        // The speed is filtered, everything else counts at once.
        let late = usize::from(name == "above 100") * 20;
        car.run(60);
        let pushes: Vec<_> = car.scc.iter().map(|scc| scc.accel > 0.).collect();
        assert!(!pushes[late..].contains(&true), "{name}: {:?}", car.scc);
    }
}

#[test]
fn without_a_fresh_radar_state_there_is_no_push() {
    for (leads, pushes) in [
        (Some([None; 2]), true),
        (Some([Some((60., -5.)), None]), true),
        (Some([Some((60., -20.)), None]), false), // 3 s to contact
        (Some([None, Some((12., 2.))]), false),   // less than a second away
        (None, false),                            // radarState stopped
    ] {
        let mut car = Rig::driving();
        car.put("VirtualShiftFeel", "2");
        car.press(DOWN);
        car.gas = 0.3;
        car.target = 0.5;
        car.leads = leads;
        car.run(120);
        car.clear();
        car.press(UP);
        let expected: &[u8] = if pushes { &[2, 0, 1, 2] } else { &[2, 0, 2] };
        assert_eq!(car.modes(), expected, "{leads:?}");
    }
}

/// Feel 2 with the foot off: a shift down brakes for a moment, and lets go as fast.
#[test]
fn a_shift_down_off_the_pedal_drags_for_a_moment() {
    let lowest = |car: &Rig| car.scc.iter().fold(0_f64, |low, scc| low.min(scc.accel));
    let open = |car: &Rig| car.jerks.iter().filter(|jerk| **jerk > 12.6).count();
    let brake = |gear| Gearbox::default().brake(60., gear);
    let mut car = Rig::driving();
    car.put("VirtualShiftFeel", "2");
    car.run(100);
    car.clear();
    car.press(DOWN);
    assert_eq!(car.modes(), [1, 0, 1]);
    assert!((9..=11).contains(&car.scc.iter().filter(|scc| scc.accel < -1.2).count()));
    let low = lowest(&car);
    assert!((-brake(3) - 1.21..-brake(3) - 1.).contains(&low), "{low}");
    assert!((19..=21).contains(&open(&car)), "0.2 s, and 0.2 s back");
    assert!(sent(car.last().accel, -brake(3)));
    // Not for a shift up, a held paddle, a slow car, the brake pedal or the other feels.
    for (feel, paddles, cycles, kph, brakes) in [
        ("2", UP, 10, 60., false),
        ("2", DOWN, 40, 60., false),
        ("2", DOWN, 10, 18., false),
        ("2", DOWN, 10, 60., true),
        ("1", DOWN, 10, 60., false),
        ("3", DOWN, 10, 60., false),
    ] {
        let mut car = Rig::driving();
        car.put("VirtualShiftFeel", feel);
        (car.kph, car.brake) = (kph, brakes);
        car.run(100);
        car.clear();
        car.paddles = paddles;
        car.run(cycles);
        car.paddles = [false; 2];
        car.run(140);
        assert_eq!(open(&car), 0, "{feel} {paddles:?} {cycles} {kph} {brakes}");
    }
}

impl Rig {
    /// openpilot wants this much, for a second already.
    fn wanting(&mut self, accel: f64, target: f64, fcw: bool) {
        (self.accel, self.target, self.fcw) = (accel, target, fcw);
        self.run(100);
        self.clear();
    }

    fn lowest(&self) -> f64 {
        self.scc.iter().fold(0., |low, scc| low.min(scc.accel))
    }
}

/// Route 73 seg 9 (12-24): the car in front braked hard, and an upshift and a downshift
/// took -0.39 and -4.00 m/s2 to 0.
#[test]
fn a_paddle_does_not_let_go_of_the_brakes() {
    for feel in ["1", "2", "3"] {
        let mut car = Rig::driving();
        car.put("VirtualShiftFeel", feel);
        for (paddles, cycles, gear) in [(UP, 10, 5), (DOWN, 10, 4), (DOWN, 60, 3)] {
            car.wanting(-2., -2., false);
            car.paddles = paddles;
            car.run(cycles);
            car.paddles = [false; 2];
            car.run(100);
            assert_eq!(car.shown.last().unwrap().0, gear);
            assert_eq!(car.modes(), [1], "{feel} {paddles:?} {cycles}");
            assert!(car.scc.iter().all(|scc| scc.accel < -1.98));
            assert!(!car.pause.contains(&true), "the planner starts anew");
            // Feel 1 has its moment of more braking, but not for a held paddle. Feel 2 adds
            // nothing to braking that is needed.
            let drag = feel == "1" && paddles == DOWN && cycles == 10;
            let low = car.lowest();
            assert!(sent(low, if drag { -3. } else { -2. }), "{feel}: {low}");
            let harder = car.scc.iter().filter(|scc| scc.accel < -2.02).count();
            assert_eq!((9..=11).contains(&harder), drag, "0.2 s: {harder}");
            assert_eq!(car.jerks.iter().any(|jerk| *jerk > 12.6), drag, "{feel}");
            assert!(sent(car.last().accel, -2.));
        }
    }
    // This panda may not hide the paddles, so the cluster warns: still better.
    let mut car = Rig::new("0");
    car.enabled = true;
    car.set("1");
    car.run(150);
    car.switch();
    car.wanting(-2., -2., false);
    car.press(DOWN);
    assert_eq!((car.modes(), car.asked), (vec![1], 0));
}

#[test]
fn only_what_the_planner_wants_keeps_the_brakes_on() {
    for (accel, target, fcw, gap) in [
        (-0.4, -0.4, false, true),
        (0., 0., false, true),
        (-0.6, 0., false, false),
        (-0.3, -0.7, false, false), // accel comes later
        (0., 0., true, false),
    ] {
        let mut car = Rig::driving();
        // In second gear the engine alone brakes harder than `NEED`: that does not count.
        car.press(DOWN);
        car.press(DOWN);
        car.wanting(accel, target, fcw);
        assert!(car.hyundai.state.virtual_shift.engine_brake().unwrap() > -NEED);
        car.press(UP);
        let modes: &[u8] = if gap { &[1, 0, 1] } else { &[1] };
        assert_eq!(car.modes(), modes, "{accel} {target} {fcw}");
        if gap {
            car.press(DOWN);
            assert!(car.jerks.iter().all(|jerk| *jerk < 12.6), "no drag");
        }
    }
    // The driver's own feet: the foot on either pedal keeps the gap.
    for (gas, brake) in [(0.3, false), (0., true)] {
        let mut car = Rig::driving();
        (car.gas, car.brake) = (gas, brake);
        car.wanting(-2., -2., true);
        car.paddles = DOWN;
        car.run(4);
        assert!(car.hyundai.state.paddle_gap());
        assert_eq!(car.last().mode, 0);
    }
}

/// Route 6f seg 24: 52.3 km/h, a car 56 m ahead, 12.4 m/s slower. Feel 2 sent -2.78.
#[test]
fn only_feel_1_adds_to_braking_that_is_needed() {
    for feel in ["1", "2"] {
        let mut car = Rig::driving();
        car.put("VirtualShiftFeel", feel);
        (car.kph, car.leads) = (52.3, Some([Some((56.2, -12.4)), None]));
        car.wanting(-1.4, -1.5756, false);
        car.press(DOWN);
        assert_eq!(car.modes(), [1], "{feel}");
        // Feel 1 has no gap here and is felt as 1.2 m/s2 more, for 0.2 s.
        let least = if feel == "1" { -1.59 - 1.2 } else { -1.59 };
        assert!(car.lowest() > least, "{feel}: {}", car.lowest());
        assert_eq!(car.lowest() < -2.5, feel == "1", "{}", car.lowest());
        assert!(car.last().accel > -1.59);
        // The need begins in the gap: the braking is back, and nothing more.
        car.wanting(0., 0., false);
        car.paddles = DOWN;
        car.run(6);
        (car.accel, car.target) = (-1.5, -1.5);
        car.run(4);
        car.paddles = [false; 2];
        car.run(140);
        assert_eq!(car.modes(), [1, 0, 1], "{feel}");
        assert!(car.lowest() > -1.52, "{feel}: {}", car.lowest());
        // Not needed any more: the shift is felt as ever.
        car.wanting(0., 0., false);
        car.press(DOWN);
        assert_eq!(car.modes(), [1, 0, 1], "{feel}");
        assert_eq!(car.jerks.iter().any(|jerk| *jerk > 12.6), feel == "2");
    }
}

/// Route 6f seg 28: a shift down under the brake pedal, and 0.17 s later the cruise was back
/// behind a car. The drag had run on meanwhile, and feel 2 sent -2.80 for a plan of -1.55.
#[test]
fn a_drag_that_has_begun_ends_once_braking_is_needed() {
    for feel in ["1", "2"] {
        // Cycles from the paddle to the cruise.
        for (late, plan) in [(17, -1.5), (32, -1.5), (32, -0.9)] {
            let mut car = Rig::driving();
            car.put("VirtualShiftFeel", feel);
            car.leads = Some([Some((43., -6.7)), None]);
            (car.brake, car.enabled) = (true, false);
            car.wanting(plan, plan, false);
            car.paddles = DOWN;
            car.run(10);
            car.paddles = [false; 2];
            car.run(late - 12);
            car.brake = false;
            car.run(2);
            car.clear();
            car.enabled = true;
            car.run(100);
            let low = car.lowest();
            assert!(sent(low, plan), "{feel} {late} {plan}: {low}");
        }
        // The need begins when the gap is over and the drag is on.
        let mut car = Rig::driving();
        car.put("VirtualShiftFeel", feel);
        car.leads = Some([Some((40., -6.)), None]);
        car.wanting(0., 0., false);
        car.paddles = DOWN;
        car.run(10);
        car.paddles = [false; 2];
        car.run(18);
        assert_eq!(car.lowest() < -1.5, feel == "2", "{}", car.lowest());
        car.clear();
        (car.accel, car.target) = (-1.5, -1.5);
        car.run(100);
        assert!(sent(car.lowest(), -1.5), "{feel}: {}", car.lowest());
    }
}

/// 60 km/h, a car 40 m ahead, 6 m/s slower: -0.51 kept the brakes on, -0.50 let go.
#[test]
fn a_plan_that_wavers_around_the_need_does_not_let_go_of_the_brakes() {
    for (before, target, gap) in [
        (-0.5, -0.5, false),
        (-0.51, -0.49, false),
        (-0.8, -0.31, false),
        (-0.8, -0.29, true),
        (-0.49, -0.49, true), // light braking from the start: the shift is felt
        (0., -0.31, true),
    ] {
        let mut car = Rig::driving();
        car.leads = Some([Some((40., -6.)), None]);
        car.wanting(0., before, false);
        car.wanting(0., target, false);
        car.press(DOWN);
        let modes: &[u8] = if gap { &[1, 0, 1] } else { &[1] };
        assert_eq!(car.modes(), modes, "{before} {target}");
    }
}

/// The car in front brakes when the paddle is down already. Paused, the planner did not say
/// so in any of 2,401 cycles in the gaps of 12-22 to 12-24.
#[test]
fn a_gap_ends_once_braking_is_wanted() {
    for (accel, target, fcw) in [(-2., -2., false), (-0.3, -0.7, false), (0., 0., true)] {
        let mut car = Rig::driving();
        car.clear();
        car.paddles = DOWN;
        car.run(20);
        assert_eq!(car.modes(), [1, 0]);
        (car.accel, car.target, car.fcw) = (accel, target, fcw);
        car.run(4);
        assert_eq!(car.last().mode, 1, "{accel} {target} {fcw}");
        car.run(40);
        car.paddles = [false; 2];
        car.run(100);
        assert_eq!(car.modes(), [1, 0, 1]);
        assert!(!car.pause.contains(&true));
    }
    // Below 10 km/h the cruise may push, also in the engine mode.
    let mut car = Rig::driving();
    car.kph = 8.;
    car.run(200);
    car.clear();
    car.press(DOWN);
    assert!(car.pause.contains(&true));
}

/// The gap of a paddle set the plan to the speed of the car. Without it the plan stays ahead
/// of a car that the engine slows, and accel says less than the target. No car ahead here.
#[test]
fn a_paddle_that_keeps_the_brakes_brakes_no_less_than_the_gap_did_behind_it() {
    let mut car = Rig::driving();
    car.wanting(-0.8, -1.7, false);
    car.run(2000); // since the paddles that switched the mode on
    assert!(sent(car.last().accel, -0.8), "{:?}", car.last());
    car.paddles = DOWN;
    car.run(10);
    car.paddles = [false; 2];
    car.run(30);
    assert!(car.last().accel < -1.55, "{:?}", car.last());
    car.run(100);
    assert!(car.last().accel < -1.3, "{:?}", car.last());
    assert_eq!(car.modes(), [1]);
    // Behind a gap as well.
    let mut car = Rig::driving();
    car.wanting(0.6, -0.4, false);
    car.press(UP);
    assert_eq!(car.modes(), [1, 0, 1]);
    let back = car.scc.iter().rposition(|scc| scc.mode == 0).unwrap() + 1;
    assert!(sent(car.scc[back].accel, -0.4), "{:?}", car.scc[back]);
}

/// Route 73 seg 9, 17.6 s: -4.00 m/s2 behind a car that brakes hard. More is not possible,
/// and less must not come of it.
#[test]
fn a_shift_down_in_the_hardest_braking_takes_nothing_from_it() {
    for (feel, plan) in [("1", -4.), ("2", -4.), ("1", -3.3), ("2", -3.3)] {
        let mut car = Rig::driving();
        car.put("VirtualShiftFeel", feel);
        car.wanting(plan, plan - 0.32, true);
        car.press(DOWN);
        assert_eq!(car.modes(), [1]);
        let drag = car.jerks.iter().any(|jerk| *jerk > 12.6);
        assert_eq!(drag, feel == "1", "{feel} {plan}");
        assert!(car.lowest() > -4.001, "{feel} {plan}: {}", car.lowest());
        let weakest = car.scc.iter().fold(-9_f64, |most, scc| most.max(scc.accel));
        assert!(weakest < plan + 0.0101, "{feel} {plan}: {weakest}");
    }
}

/// Route 73 seg 9, 36.9 s: two shifts down within 0.26 s, and braking was wanted only at
/// the first. The rest of its drag came behind the gap of the second.
#[test]
fn the_next_press_ends_the_drag_of_the_last_one() {
    let mut car = Rig::driving();
    car.wanting(-0.6, -0.6, false);
    car.paddles = DOWN;
    car.run(10);
    car.paddles = [false; 2];
    car.run(16);
    assert!(car.jerks.iter().any(|jerk| *jerk > 12.6), "a drag");
    (car.accel, car.target) = (-0.2, -0.2); // under `NEEDED`
    car.paddles = DOWN;
    car.run(10);
    car.clear();
    car.paddles = [false; 2];
    car.run(100);
    assert_eq!(car.modes(), [0, 1]);
    assert!(car.jerks.iter().all(|jerk| *jerk < 12.6));
}

#[test]
fn a_press_that_kept_the_brakes_opens_no_gap_later() {
    let mut car = Rig::driving();
    car.wanting(-2., -2., false);
    car.paddles = DOWN;
    car.run(5);
    (car.accel, car.target) = (0., 0.);
    car.run(45);
    car.paddles = [false; 2];
    car.run(100);
    assert_eq!(car.modes(), [1]);
    car.clear();
    car.press(DOWN);
    assert_eq!(car.modes(), [1, 0, 1], "the next one does");
}

#[test]
fn both_paddles_do_not_let_go_of_the_brakes_either() {
    let mut car = Rig::driving();
    // One is a little early: it shifts, and that is taken back without a drag.
    car.wanting(-2., -2., false);
    car.paddles = DOWN;
    car.run(6);
    car.press(BOTH);
    assert_eq!((car.shown.last().unwrap().0, car.modes()), (4, vec![1]));
    assert!(sent(car.lowest(), -2.));
    for gear in [0, 4] {
        car.wanting(-2., -2., false);
        car.switch();
        assert_eq!((car.shown.last().unwrap().0, car.modes()), (gear, vec![1]));
        assert!(sent(car.lowest(), -2.));
    }
    // With the mode off the left paddle is the car's own strong regen, as ever.
    car.switch();
    car.wanting(-2., -2., false);
    car.press(DOWN);
    assert_eq!(car.modes(), [1, 0, 1]);
}

/// Feel 3 at the limiter: the wheel shakes on and off, in P as well, and the needle stays
/// at the redline.
#[test]
fn at_the_limiter_the_wheel_rattles_and_the_needle_stops() {
    for (feel, rattles) in [("3", true), ("1", false), ("2", false)] {
        let mut car = Rig::driving();
        car.put("VirtualShiftFeel", feel);
        car.press(DOWN);
        car.press(DOWN);
        car.gas = 0.8;
        car.kph = 92.;
        car.run(200);
        car.clear();
        car.kph = 105.;
        car.run(400);
        assert_eq!(car.shown.last().unwrap(), &(2, 6700.));
        assert!(car.shown.iter().all(|shown| shown.1 <= 6700.));
        let late = &car.shakes[40..];
        assert_eq!(late.contains(&true), rattles, "{feel}");
        if rattles {
            assert!(late
                .chunks_exact(4)
                .all(|four| four.iter().filter(|x| **x).count() == 2));
        }
    }
    let mut car = Rig::new("1");
    car.put("VirtualShiftFeel", "3");
    car.gear = 0.;
    car.kph = 0.;
    car.run(200);
    car.switch();
    assert!(!car.shakes[car.shakes.len() - 20..].contains(&true));
    car.gas = 1.;
    car.run(150);
    assert!(car.shakes[car.shakes.len() - 8..].contains(&true));
}

/// From a stop the needle goes up with the foot, before the car has moved, and stays there
/// until the wheels turn first gear as fast.
#[test]
fn it_pulls_away_with_a_slipping_clutch() {
    let mut car = Rig::new("1");
    car.kph = 0.;
    car.run(200);
    car.switch();
    assert_eq!(car.shown.last().unwrap(), &(1, 800.));
    car.gas = 0.3;
    car.clear();
    car.run(60);
    let rpm = |car: &Rig| f64::from(car.shown.last().unwrap().1);
    assert!((rpm(&car) - 1704.).abs() < 15., "{}", rpm(&car));
    let mut slipped = 0;
    for _ in 0..700 {
        car.kph += 0.025; // 0.7 m/s2
        car.cycle();
        let shown = car.shown.last().unwrap();
        if shown.0 == 1 && car.kph < 14. {
            slipped += 1;
            assert!(
                (1420. ..1740.).contains(&shown.1),
                "{} km/h {}",
                car.kph,
                shown.1
            );
        }
    }
    assert!(slipped > 400);
    let steps = car.shown.windows(2).map(|two| (two[1].1 - two[0].1).abs());
    assert!(steps.fold(0., f32::max) < 100., "no jump");
}

#[test]
fn the_redline_switches_scc_off_until_the_revs_are_down() {
    let mut car = Rig::driving();
    car.press(DOWN);
    car.press(DOWN);
    car.gas = 0.4;
    let mode_at = |car: &mut Rig, kph: f64| {
        car.kph = kph;
        car.run(150);
        car.last().mode
    };
    // Second gear: 6700 rpm at 93.3 km/h, 6500 at 90.5.
    assert_eq!(mode_at(&mut car, 92.), 2);
    assert_eq!(mode_at(&mut car, 94.5), 0);
    assert_eq!(mode_at(&mut car, 92.), 0);
    assert_eq!(mode_at(&mut car, 89.5), 2);
    // The foot off: the engine brakes, with SCC on as soon as the car's limiter is off.
    assert_eq!(mode_at(&mut car, 94.5), 0);
    car.gas = 0.;
    car.run(30);
    car.clear();
    car.run(100);
    assert!(!car.modes().contains(&0));
    assert!(car.scc.iter().all(|scc| scc.accel <= 0.));
    assert_eq!(car.last().mode, 1);
    assert!(sent(car.last().accel, -Gearbox::default().brake(94.5, 2)));
    // Shifting up ends it too, and the push does not overlap with it.
    for feel in ["1", "2"] {
        car.put("VirtualShiftFeel", feel);
        car.gas = 0.4;
        assert_eq!(mode_at(&mut car, 94.5), 0);
        car.clear();
        car.press(UP);
        let modes: &[u8] = if feel == "1" { &[0, 2] } else { &[0, 1, 2] };
        assert_eq!(car.modes(), modes, "{feel}");
        car.gas = 0.;
        car.kph = 80.;
        car.run(150);
        car.press(DOWN);
    }
}

/// The one fuel cut there is. The car's limiter comes on at the redline and goes off with the
/// shift, the foot, the brake or the mode, and openpilot stays engaged all along.
#[test]
fn at_the_redline_the_cars_own_limiter_holds_the_force_back() {
    for engaged in [true, false] {
        let at_the_redline = || {
            let mut car = Rig::driving();
            car.press(DOWN);
            car.press(DOWN);
            car.enabled = engaged;
            (car.gas, car.kph) = (0.8, 85.);
            car.run(150);
            car.clear();
            // 6320 rpm: with the pedal this deep SCC is off already.
            car.kph = 88.;
            car.run(100);
            assert_eq!((car.last().mode, car.limiter.presses), (0, 0));
            car.kph = 94.5;
            car.run(30);
            assert!(car.limiter.on, "{engaged}");
            car.run(200);
            assert_eq!((car.limiter.presses, car.stranger), (1, false));
            assert_eq!(car.last().mode, 0);
            car
        };
        for end in 0..6 {
            let mut car = at_the_redline();
            match end {
                0 => car.paddles = UP,
                1 => car.gas = 0.,
                2 => car.brake = true,
                3 => car.paddles = BOTH, // held: the mode goes off
                4 => car.set("0"),       // read once a second
                _ => car.kph = 89.,
            }
            let waits = [0, 0, 0, 60, 100, 0][end];
            car.run(waits + 30);
            car.paddles = [false; 2];
            assert!(!car.limiter.on, "{end}");
            car.run(200);
            assert_eq!((car.limiter.on, car.limiter.presses), (false, 2), "{end}");
            assert!(!car.stranger, "{end}");
        }
    }
    // The foot off: SCC is back as soon as the limiter is off, and after half a second in
    // any case. In an emergency it does not wait at all.
    for (deaf, fcw, waits) in [
        (false, false, 5..30),
        (true, false, 48..55),
        (true, true, 0..4),
    ] {
        let mut car = Rig::driving();
        car.press(DOWN);
        car.press(DOWN);
        (car.gas, car.kph) = (0.4, 94.5);
        car.run(150);
        assert!(car.limiter.on);
        (car.gas, car.limiter.deaf, car.fcw) = (0., deaf, fcw);
        car.clear();
        let cycles = (0..100).find(|_| {
            car.run(1);
            car.scc.last().is_some_and(|scc| scc.mode == 1)
        });
        assert!(waits.contains(&cycles.unwrap()), "{deaf} {fcw}: {cycles:?}");
        // A limiter that does not go off again is no longer hidden from openpilot.
        car.run(400);
        assert_eq!((car.limiter.on, car.stranger), (deaf, deaf));
    }
    // The driver's own limiter is his, and openpilot sees it.
    let mut car = Rig::new("1");
    car.limiter.on = true;
    car.clear();
    car.run(100);
    assert_eq!((car.stranger, car.limiter.presses), (true, 0));
}

#[test]
fn without_the_cruise_there_is_only_the_screen() {
    let mut car = Rig::new("1");
    car.clear();
    car.switch();
    car.press(BOTH);
    car.press(UP);
    car.gas = 0.4;
    car.press(DOWN);
    car.press(UP);
    assert_eq!(car.shown.last().unwrap().0, 5);
    assert_eq!(car.modes(), [0]);
    // Engaging it later starts the rest.
    car.gas = 0.;
    car.enabled = true;
    car.accel = 1.;
    car.run(50);
    assert!(sent(car.last().accel, -Gearbox::default().brake(60., 5)));
}

#[test]
fn slow_and_stopped_it_is_the_ordinary_cruise() {
    let mut car = Rig::driving();
    car.kph = 8.;
    car.accel = 0.6;
    car.run(200);
    assert_eq!(
        car.last(),
        Scc {
            mode: 1,
            accel: car.last().accel,
            stop: false
        }
    );
    assert!(sent(car.last().accel, 0.6), "{:?}", car.last());
    car.kph = 0.;
    car.accel = -1.;
    car.stopping = true;
    car.run(200);
    let engine = car.last();
    let mut plain = Rig::new("0");
    plain.enabled = true;
    plain.kph = 0.;
    plain.accel = -1.;
    plain.stopping = true;
    plain.run(400);
    assert!(engine.stop);
    assert_eq!(engine, plain.last());
}

#[test]
fn leaving_it_brings_the_ordinary_cruise_back() {
    type Change = fn(&mut Rig);
    let ways: [Change; 2] = [
        |car| car.switch(),
        |car| {
            car.set("0");
            car.run(150);
        },
    ];
    for leave in ways {
        let mut car = Rig::driving();
        car.accel = 0.7;
        leave(&mut car);
        assert_eq!(*car.shown.last().unwrap(), (0, 0.));
        car.run(200);
        assert_eq!(*car.shown.last().unwrap(), (0, 0.), "never back by itself");
        assert_eq!(car.last().mode, 1);
        assert!(sent(car.last().accel, 0.7));
    }
}

const P: f64 = 0.;
const D: f64 = 5.;
const N: f64 = 6.;
const R: f64 = 7.;

impl Rig {
    /// The largest step of the revs from one cycle to the next since `clear`.
    fn step(&self) -> f32 {
        let steps = self.shown.windows(2).map(|two| two[1].1 - two[0].1);
        steps.map(f32::abs).fold(0., f32::max)
    }

    /// The revs shown after this many cycles with the pedal there.
    fn revs(&mut self, gas: f64, cycles: u32) -> f64 {
        self.gas = gas;
        self.run(cycles);
        f64::from(self.shown.last().unwrap().1)
    }

    fn standing(setting: &str, gear: f64) -> Self {
        let mut car = Self::new(setting);
        (car.kph, car.gear) = (0., gear);
        car.run(400);
        car
    }
}

/// The owner's first try, 12-22 22:35: ten presses of both paddles, all in P.
#[test]
fn it_goes_on_in_park_and_there_the_pedal_revs_the_engine() {
    for gear in [P, N] {
        let mut car = Rig::standing("1", gear);
        car.switch();
        assert_eq!(*car.shown.last().unwrap(), (1, 800.));
        // Half a pedal: half the way, and it stays there.
        assert!((car.revs(0.5, 150) - 3750.).abs() < 30.);
        assert!((car.revs(0.5, 100) - 3750.).abs() < 30.);
        assert!((car.revs(0., 200) - 800.).abs() < 5.);
        // Floored: 0.7 s up to the redline, never above it, and 1.4 s down.
        let up = car.revs(1., 30);
        assert!((3000. ..4500.).contains(&up), "{up}");
        assert!(car.revs(1., 45) > 6500.);
        assert!(car.revs(1., 200) <= engine::REDLINE);
        let down = car.revs(0., 70);
        assert!((3000. ..4500.).contains(&down), "{down}");
        assert!(car.revs(0., 90) < 900.);
        // One paddle has nothing to shift, both end the mode.
        car.press(UP);
        car.press(DOWN);
        assert_eq!(car.shown.last().unwrap().0, 1);
        car.switch();
        assert_eq!(*car.shown.last().unwrap(), (0, 0.));
    }
}

#[test]
fn it_stays_on_through_the_gears_and_the_revs_never_jump() {
    let mut car = Rig::standing("1", P);
    car.switch();
    car.press(BOTH);
    assert!(car.revs(1., 100) > 6500.);
    // Into D: the clutch brings the revs down to those of the wheels, from the
    // redline to idle within the 0.18 s of a shift.
    car.clear();
    car.gear = D;
    assert_eq!(car.revs(0., 60), 800.);
    assert!(car.step() <= 5900. / 17., "{}", car.step());
    car.gear = R;
    car.kph = 10.;
    assert!((car.revs(0., 200) - Gearbox::default().wheel_rpm(10., 1)).abs() < 20.);
    car.gear = D;
    car.kph = 60.;
    car.run(400);
    for _ in 0..3 {
        car.press(UP);
    }
    let shown = *car.shown.last().unwrap();
    assert_eq!(shown.0, 4);
    // Rolling in N: down to idle, up with the pedal, and back to the wheels in D.
    car.clear();
    car.gear = N;
    assert!((car.revs(0., 200) - 800.).abs() < 5.);
    assert!(car.revs(1., 100) > 6500.);
    car.gear = D;
    assert!((car.revs(0., 60) - f64::from(shown.1)).abs() < 1.);
    assert!(car.shown.iter().all(|now| now.0 == 4));
    assert!(car.step() <= 5900. / 17., "{}", car.step());
}

#[test]
fn revving_in_park_changes_nothing_of_what_the_car_gets() {
    let sent = |setting| {
        let mut car = Rig::standing(setting, P);
        car.switch();
        car.clear();
        for gas in [1., 0., 0.6, 0.] {
            car.revs(gas, 50);
        }
        assert_eq!(car.shown.last().unwrap().0 > 0, setting == "1");
        car.scc
    };
    let plain = sent("0");
    assert!(plain.len() > 50 && plain.iter().all(|scc| scc.mode != 1));
    assert_eq!(sent("1"), plain);
}

/// An angle car takes its angle from MDPS, but the rate only 0x125 has.
#[test]
fn the_rate_of_the_turning_wheel_has_the_direction_of_its_sensor() {
    let mut car = Rig::new("0");
    for (angle, rate) in [(1., -100.), (2., -100.), (1., 100.), (0., 100.)] {
        car.wheel = [angle, 100.];
        car.cycle();
        let out = &car.hyundai.state.out;
        let cs: car_state::Reader<'_> = out.get_root_as_reader().unwrap();
        assert_eq!(cs.get_steering_rate_deg(), rate);
        assert_eq!(cs.get_steering_angle_deg(), 0.);
    }
}

/// The filtered speed goes below zero there.
#[test]
fn the_cars_position_stays_valid_at_a_stop() {
    let mut car = Rig::new("0");
    car.place = Some([37.5, 127.]);
    car.kph = 20.;
    car.run(60);
    let mut below = false;
    for kph in (0..20).rev().chain([0; 100]) {
        car.kph = f64::from(kph);
        car.cycle();
        let out = &car.hyundai.state.out;
        let cs: car_state::Reader<'_> = out.get_root_as_reader().unwrap();
        below |= cs.get_v_ego() < 0.;
        assert!(cs.get_vehicle_gps().unwrap().get_valid(), "{kph} km/h");
    }
    assert!(below);
}

/// Our 0x400 and the car's at the same instant are bit errors for both.
#[test]
fn our_blind_spot_view_goes_out_right_behind_the_cars_own_frame() {
    let mut reverse = Rig::standing("0", R);
    reverse.put("CanfdBvmReverse", "1");
    let mut remote = Rig::new("0");
    remote.hyundai.remote_bvm = 2;
    for (mut car, view) in [(reverse, 3), (remote, 6)] {
        car.run(50);
        // 190 to 210 ms apart, wherever our own count of 20 is.
        let mut expected = Vec::new();
        for cycles in [43, 20, 19, 19, 20, 21, 21, 20] {
            car.run(cycles - 1);
            car.stock_view = true;
            car.cycle();
            expected.push((car.cycle, view));
        }
        assert!(car.views.ends_with(&expected), "{:?}", car.views);
        // The car's stays away: after a second our own 5 Hz.
        car.views.clear();
        car.run(150);
        let last = expected.last().unwrap().0;
        assert_eq!(car.views, [100, 120, 140].map(|cycle| (last + cycle, view)));
    }
}

#[test]
fn paddle_mode_keeps_single_paddles_until_the_engine_mode_takes_them() {
    let mut car = Rig::new("1");
    car.press(DOWN);
    assert_eq!(car.buttons, [Type::PaddleLeft]);
    car.clear();
    car.press(BOTH);
    car.switch();
    for paddles in [DOWN, UP, BOTH, UP] {
        car.press(paddles);
    }
    car.switch();
    assert_eq!(car.buttons, [], "none of these is a stop request");
    car.press(UP);
    assert_eq!(car.buttons, [Type::PaddleRight]);
}

/// Every upshift of D is felt, and no paddle moves: only then the cluster warned
/// (nine of twelve in route 6e seg 8).
#[test]
fn d_shifts_up_with_the_chosen_feel() {
    for (enabled, feel) in [
        (true, "1"),
        (true, "2"),
        (true, "3"),
        (false, "1"),
        (false, "3"),
    ] {
        let mut car = Rig::new("1");
        car.enabled = enabled;
        car.put("VirtualShiftFeel", feel);
        car.switch();
        (car.gas, car.target, car.kph) = (0.3, 0.5, 30.);
        car.run(300);
        car.clear();
        for step in 0..1500 {
            car.kph = 30. + f64::from(step) * 0.05;
            car.cycle();
        }
        let mut gears: Vec<_> = car.shown.iter().map(|shown| shown.0).collect();
        gears.dedup();
        assert_eq!(gears, [3, 4, 5, 6, 7], "2400 rpm at 49, 65, 82 and 98 km/h");
        assert_eq!(car.buttons, []);
        let shaken = car.shakes.iter().filter(|shake| **shake).count();
        assert_eq!(shaken, if feel == "3" { 4 * 3 } else { 0 });
        if !enabled {
            assert_eq!(car.modes(), [0]);
            continue;
        }
        let (between, frames) = match feel {
            "1" => (0, 9..=11),
            "2" => (1, 9..=11),
            _ => {
                assert_eq!(car.modes(), [2], "the wheel only");
                continue;
            }
        };
        assert_eq!(car.modes(), [2, between].repeat(5)[..9], "{feel}");
        let mut runs: Vec<(u8, usize)> = Vec::new();
        for scc in &car.scc {
            match runs.last_mut() {
                Some(last) if last.0 == scc.mode => last.1 += 1,
                _ => runs.push((scc.mode, 1)),
            }
        }
        for run in runs.iter().filter(|run| run.0 == between) {
            assert!(frames.contains(&run.1), "0.2 s: {run:?}");
        }
        // Letting go keeps the gear, and SCC stays on.
        car.gas = 0.;
        car.run(100);
        car.clear();
        car.run(500);
        assert_eq!(car.shown.last().unwrap().0, 7);
        assert_eq!(car.modes(), [1]);
        assert!(car.pause.iter().all(|pause| !pause));
    }
}

/// The driver lifts because of something ahead: the cruise can brake again at once.
#[test]
fn lifting_the_foot_ends_the_gap_that_d_made() {
    let mut car = Rig::new("1");
    car.enabled = true;
    car.switch();
    (car.gas, car.target, car.kph) = (0.3, 0.5, 30.);
    car.run(300);
    car.kph = 60.; // the next gear above 49 km/h
    car.clear();
    while car.scc.last().is_none_or(|scc| scc.mode != 0) {
        car.cycle();
        assert!(car.scc.len() < 100);
    }
    car.run(6);
    car.clear();
    (car.gas, car.accel, car.target) = (0., -2., -2.);
    car.run(100);
    assert!(
        car.scc[1..].iter().all(|scc| scc.mode == 1),
        "{:?}",
        car.scc
    );
    assert!(car.last().accel < -1.9);
}

#[test]
fn the_gearbox_and_the_revs_of_d_can_be_set_while_driving() {
    let mut car = Rig::new("1");
    car.switch();
    car.press(BOTH);
    let avante = Gearbox::default();
    assert!((car.revs(0., 1) - avante.wheel_rpm(60., 4)).abs() < 1.);
    // One final drive, and a fourth gear of 1:1.
    car.put("VirtualShiftGears", "3.6,2.1,1.4,1.0,0.8,0.6,0,0,3.9,3.9");
    let direct = 60. / 3.6 / 1.995 * 60. * 3.9;
    assert!((car.revs(0., 150) - direct).abs() < 1.);
    // Nonsense is the Avante again.
    car.put("VirtualShiftGears", "3.6,2.1");
    assert!((car.revs(0., 150) - avante.wheel_rpm(60., 4)).abs() < 1.);
    for (value, range) in [("0", 0), ("2", 2), ("1", 1), ("7", 2), ("x", 1)] {
        car.put("VirtualShiftRange", value);
        car.run(25);
        assert_eq!(car.auto, (false, range), "{value}");
    }
}

impl Rig {
    fn set(&mut self, value: &str) {
        self.put("VirtualShiftTest", value);
    }

    fn put(&mut self, key: &str, value: &str) {
        self.settings.put(key, value.as_bytes()).unwrap();
    }
}

/// 10 is the DBC's "Not an operable lane".
#[test]
fn the_cluster_is_sent_that_a_lane_change_goes_nowhere_while_the_driver_is_told() {
    let mut car = Rig::new("0");
    for (log, text) in [
        ("left:ALC=False, DENIED=lane", 0.),
        ("left:ALC=False, DENIED=lane,TOLD", 10.),
        ("", 0.),
    ] {
        car.desire_log = Some(log);
        car.run(10);
        car.texts.clear();
        car.run(10);
        assert_eq!(car.texts, [text; 2], "{log}");
    }
}
