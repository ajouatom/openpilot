use super::{
    controller::Controller,
    gestures::{Action, Gestures},
    speed_sync::{self, Press},
    state::State,
    Error,
};
use crate::{
    core::{ApplyInput, ApplyOutput, Message, VehicleLog},
    firmware_query::StartupIo,
};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::{car_params, car_state};
use openpilot_params::Params;
use std::path::Path;

pub struct Setup<'a> {
    pub params_bytes: &'a [u8],
    pub dbc_root: &'a Path,
    pub settings: Params,
    pub fingerprints: &'a [(u8, Vec<(u32, usize)>)],
    pub now_ns: u64,
}
pub struct Tesla {
    settings: Params,
    pub state: State,
    pub controller: Controller,
    /// Automatic turn-signal lamp session (carrot `TeslaTurnSignals`).
    pub turn_signals: super::turn_signals::TurnSignals,
    /// Tesla-only lamp observations (carrot `TeslaLaneSignals`).
    pub lane_signals: super::lane_signals::LaneSignals,
    urgent: Vec<openpilot_can::Frame>,
    gestures: Option<Gestures>,
    /// When the wheel last asked for a lane, negative for the left one. Shown for 0.1 s.
    lane_event: i64,
    longitudinal: bool,
    /// With `TeslaSpeedSync` on: whether it can work, shown for the first 8 s.
    sync_info: Option<&'static str>,
    sync_start: u64,
}

/// carrot `TeslaTurnSignals.from_car_params`.
fn turn_signals(cp: car_params::Reader<'_>, enabled: bool) -> super::turn_signals::TurnSignals {
    let model = cp
        .get_car_fingerprint()
        .ok()
        .and_then(|t| t.to_str().ok())
        .unwrap_or_default();
    let safety = cp.get_safety_configs().is_ok_and(|configs| {
        configs.iter().any(|c| {
            c.get_safety_model() == Ok(car_params::SafetyModel::Tesla)
                && c.get_safety_param() & 8 != 0
        })
    });
    let reason = if cp.get_brand().ok().and_then(|t| t.to_str().ok()) != Some("tesla") {
        Some("disabled:not_tesla")
    } else if !enabled {
        Some("disabled:setting_off")
    } else if !matches!(model, "TESLA_MODEL_3" | "TESLA_MODEL_Y") {
        Some("disabled:unsupported_platform")
    } else if cp.get_passive() {
        Some("disabled:passive")
    } else if cp.get_flags() & super::HAS_VEHICLE_BUS == 0 {
        Some("blocked:vehicle_bus_unavailable")
    } else if cp.get_flags() & super::AUTO_TURN_SIGNALS == 0 {
        Some("blocked:restart_required")
    } else if !safety {
        Some("blocked:safety_configuration")
    } else {
        None
    };
    super::turn_signals::TurnSignals::new(reason.is_none(), reason.unwrap_or("disabled"))
}

/// carrot `turn_signal_context`: a stopped turn may keep its lamp while
/// lateral control is enabled and the pose heading is fresh.
fn turn_hold_allowed(
    subs: &openpilot_messaging::state::State,
    cs: car_state::Reader<'_>,
    now: f64,
    boot: u64,
    always_lateral: bool,
) -> bool {
    use openpilot_cereal::log_capnp::event;
    let fresh = |name: &str| {
        subs.topic(name).is_ok_and(|t| {
            t.seen && t.valid && t.alive && (0. ..=0.35).contains(&(now - t.receive_time))
        })
    };
    let heading = fresh("livePose")
        && subs
            .topic("livePose")
            .ok()
            .and_then(|t| t.event().ok())
            .is_some_and(|e| {
                let stamp = e.get_log_mono_time();
                match e.which() {
                    Ok(event::LivePose(Ok(pose))) => pose.get_orientation_n_e_d().is_ok_and(|o| {
                        0 < stamp
                            && stamp <= boot
                            && boot - stamp <= 350_000_000
                            && pose.get_inputs_o_k()
                            && pose.get_sensors_o_k()
                            && pose.get_posenet_o_k()
                            && o.get_valid()
                            && o.get_z().is_finite()
                    }),
                    _ => false,
                }
            });
    let active = subs
        .topic("selfdriveState")
        .ok()
        .and_then(|t| t.event().ok())
        .is_some_and(|e| matches!(e.which(), Ok(event::SelfdriveState(Ok(s))) if s.get_active()));
    heading
        && fresh("selfdriveState")
        && fresh("carControl")
        && cs.get_lat_enabled()
        && (active || always_lateral)
        && !cs.get_steer_fault_temporary()
        && !cs.get_steer_fault_permanent()
}

fn signal_car(cs: car_state::Reader<'_>) -> super::turn_signals::Car {
    super::turn_signals::Car {
        driver_valid: cs.get_turn_signal_driver_valid(),
        driver_direction: cs.get_turn_signal_driver_direction(),
        stalk_counts: [
            cs.get_left_blinker_stalk_count(),
            cs.get_right_blinker_stalk_count(),
        ],
        cruise_cancel: cs.get_cruise_cancel_state(),
        can_valid: cs.get_can_valid(),
        sensors_invalid: cs.get_vehicle_sensors_invalid(),
        drive: cs.get_gear_shifter() == Ok(car_state::GearShifter::Drive),
        v_ego: f64::from(cs.get_v_ego()),
        trailer: cs.get_trailer_connected(),
        steer_fault: cs.get_steer_fault_temporary() || cs.get_steer_fault_permanent(),
        standstill: cs.get_standstill(),
    }
}
impl Tesla {
    pub fn new(setup: Setup<'_>) -> Result<Self, Error> {
        let reader = capnp::serialize::read_message(
            std::io::Cursor::new(setup.params_bytes),
            capnp::message::ReaderOptions::new(),
        )?;
        let cp = reader.get_root::<car_params::Reader>()?;
        let state = State::new(
            setup.dbc_root,
            cp.get_flags(),
            f64::from(cp.get_steer_ratio()),
            cp.get_pcm_cruise(),
            setup.now_ns,
        )?;
        let controller = Controller::new(cp, &state, &setup.settings)?;
        let settings = setup.settings.clone();
        // card makes this car passive after this, with the same switch.
        let active =
            settings.get_bool("OpenpilotEnabledToggle").unwrap_or(false) && !cp.get_dashcam_only();
        let vehicle_bus = cp.get_flags() & super::HAS_VEHICLE_BUS != 0;
        let longitudinal = cp.get_openpilot_longitudinal_control();
        let supported = matches!(
            cp.get_car_fingerprint()?.to_str()?,
            "TESLA_MODEL_3" | "TESLA_MODEL_Y"
        );
        let gestures = (active && vehicle_bus && supported)
            .then(|| Gestures::load(&settings))
            .flatten();
        let sync_info = settings
            .get_bool("TeslaSpeedSync")
            .unwrap_or(false)
            .then_some(if !vehicle_bus {
                "Vehicle CAN missing"
            } else if !longitudinal {
                "Alpha Long required"
            } else if active && speed_sync::selected(cp) {
                "Vehicle CAN + Long configured"
            } else {
                "CAN profile/control unavailable"
            });
        let turn_signals = turn_signals(
            cp,
            setup
                .settings
                .get_bool("TeslaAutoTurnSignals")
                .unwrap_or(false),
        );
        let lane_signals = super::lane_signals::LaneSignals::new(
            settings.get_bool("TeslaManualLaneSignals").unwrap_or(false),
            settings
                .get_bool("TeslaModelDesireSignals")
                .unwrap_or(false),
            settings.get_bool("TeslaModelPathSignals").unwrap_or(false),
        );
        Ok(Self {
            settings,
            state,
            controller,
            turn_signals,
            lane_signals,
            urgent: Vec::new(),
            gestures,
            lane_event: 0,
            longitudinal,
            sync_info,
            sync_start: 0,
        })
    }
    pub fn update(&mut self, packets: &[Packet], now: u64) -> Result<Message, Error> {
        if let Some(sync) = &mut self.controller.speed_sync {
            sync.observe(packets);
        }
        let mut message = self.state.update(packets, now)?;
        let car = signal_car(message.get_root_as_reader::<car_state::Reader<'_>>()?);
        let signals = &mut self.turn_signals;
        signals.observe_driver(&car, now);
        signals.observe(packets, now);
        // carrot sends a pending cancel at once, also without a live carControl.
        self.urgent = signals.take_sends(now, true);
        let mut cs = message.get_root::<car_state::Builder<'_>>()?;
        cs.set_auto_turn_signal_direction(signals.owned_direction());
        cs.set_auto_turn_signal_ready_request_id(signals.ready_request_id(now));
        cs.set_auto_turn_signal_status(signals.status.as_str());
        Ok(message)
    }
    pub fn apply(&mut self, input: ApplyInput<'_>) -> Result<ApplyOutput, Error> {
        let now = input.now_ns;
        let request = if self.turn_signals.configured {
            let seconds = now as f64 * 1e-9;
            let fresh = input.subscribers.is_some_and(|subs| {
                ["carControl", "modelV2"].iter().all(|name| {
                    subs.topic(name).is_ok_and(|t| {
                        t.seen
                            && t.alive
                            && t.valid
                            && (0. ..=0.2).contains(&(seconds - t.receive_time))
                    })
                })
            });
            let meta = input.model.and_then(|m| m.get_meta().ok());
            let direction = meta
                .as_ref()
                .and_then(|m| m.get_auto_turn_signal_direction().ok())
                .map_or(0, |d| u16::from(d) as u8);
            let turn_desire = meta
                .as_ref()
                .and_then(|m| m.get_desire().ok())
                .is_some_and(|d| {
                    use openpilot_cereal::log_capnp::Desire;
                    (direction == 1 && d == Desire::TurnLeft)
                        || (direction == 2 && d == Desire::TurnRight)
                });
            let lat_active = input.control.get_lat_active();
            let hold = input.lateral_ready
                && !input.impact_reboot
                && !lat_active
                && input.subscribers.is_some_and(|subs| {
                    self.state
                        .out
                        .get_root_as_reader::<car_state::Reader<'_>>()
                        .is_ok_and(|cs| {
                            turn_hold_allowed(
                                subs,
                                cs,
                                seconds,
                                now,
                                self.settings.get_bool("AlwaysLateral").unwrap_or(false),
                            )
                        })
                });
            let busy = direction != 0 || self.turn_signals.session_lamp_only() == Some(false);
            let cs_reader = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            let lamp_intent = match (input.model, cs_reader.get_cruise_cancel_state()) {
                (Some(md), cancel) => {
                    let (car, _) = openpilot_blink::snapshot::car(cs_reader);
                    match openpilot_blink::snapshot::model(md) {
                        Ok((model, _)) => self.lane_signals.update(super::lane_signals::Inputs {
                            car: &car,
                            model: &model,
                            lat_active,
                            curvature: f64::from(input.control.get_actuators()?.get_curvature()),
                            vision: input.vision,
                            now_ns: input.monotonic_ns,
                            allowed: fresh
                                && input.lateral_ready
                                && !input.impact_reboot
                                && !cancel,
                            busy,
                        }),
                        Err(_) => None,
                    }
                }
                (None, _) => None,
            };
            Some(super::turn_signals::Request {
                lat_active,
                direction,
                request_id: meta
                    .as_ref()
                    .map_or(0, |m| m.get_auto_turn_signal_request_id()),
                turn_desire,
                fresh,
                turn_hold_allowed: hold,
                lamp_intent,
            })
        } else {
            None
        };
        let mut output = self.controller.apply(&mut self.state, input)?;
        if let Some(request) = request {
            let car = signal_car(
                self.state
                    .out
                    .get_root_as_reader::<car_state::Reader<'_>>()?,
            );
            output
                .can
                .extend(self.turn_signals.update(&car, &request, now));
        }
        Ok(output)
    }
    /// What has to go out in this cycle whatever the controls do.
    pub fn take_urgent(&mut self) -> Vec<openpilot_can::Frame> {
        std::mem::take(&mut self.urgent)
    }
    /// carrot card.py `_tesla_gesture`: a lane request goes into carState. Returns the
    /// remote command for the cruise, or the setting to flip.
    pub fn gesture(
        &mut self,
        mut cs: car_state::Builder<'_>,
        packets: &[Packet],
        subs: &openpilot_messaging::state::State,
        now: u64,
    ) -> Result<Option<&'static str>, Error> {
        let Some(gestures) = &mut self.gestures else {
            return Ok(None);
        };
        let car = cs.reborrow_as_reader();
        let control = subs
            .topic("carControl")
            .ok()
            .filter(|t| {
                t.alive
                    && t.valid
                    && (0..=200_000_000).contains(&(now as i64 - t.log_mono_time as i64))
            })
            .and_then(|t| t.event().ok())
            .and_then(|e| match e.which() {
                Ok(openpilot_cereal::log_capnp::event::CarControl(cc)) => cc.ok(),
                _ => None,
            })
            .filter(|_| {
                car.get_can_valid()
                    && !car.get_can_timeout()
                    && !car.get_vehicle_sensors_invalid()
                    && car.get_gear_shifter() == Ok(car_state::GearShifter::Drive)
                    && car
                        .get_button_events()
                        .is_ok_and(|events| events.is_empty())
            });
        let Some(control) = control else {
            self.lane_event = 0;
            gestures.reset();
            return Ok(None);
        };
        let now = now as i64;
        let engaged = control.get_enabled() && car.get_cruise_state()?.get_enabled();
        let gesture = gestures.observe(packets, now, engaged);
        let action = gesture.map(|g| g.action);
        if let Some(gesture) = gesture {
            if gesture.action == Action::Lane && control.get_lat_active() {
                self.lane_event = now * i64::from(gesture.side);
            }
        }
        if (0..100_000_000).contains(&(now - self.lane_event.abs())) {
            cs.set_tesla_wheel_lane_event(self.lane_event);
        }
        Ok(match action {
            Some(Action::AlwaysLateral) => Some("AlwaysLateral"),
            Some(Action::ExperimentalMode)
                if self.longitudinal && self.settings.get_bool("ExperimentalModeConfirmed")? =>
            {
                Some("ExperimentalMode")
            }
            Some(Action::Gap) if control.get_enabled() => Some("gapAdjustCruise"),
            Some(Action::CarrotCruise) if control.get_enabled() => Some("carrotCruise"),
            _ => None,
        })
    }
    /// Hands a press of the ring to the synchronizer, whose status leads `logCarrot`.
    pub fn sync_speed(
        &mut self,
        mut cs: car_state::Builder<'_>,
        press: Option<Press>,
        now: u64,
    ) -> Result<(), Error> {
        let Some(info) = self.sync_info else {
            return Ok(());
        };
        if self.sync_start == 0 {
            self.sync_start = now;
        }
        let sync = self.controller.speed_sync.as_mut();
        let status = sync.and_then(|sync| {
            if let Some(press) = press {
                sync.submit(&press, now as i64);
            }
            let fresh = (0..3_000_000_000).contains(&(now as i64 - sync.status_ns));
            (!sync.status.is_empty() && fresh).then_some(sync.status.as_str())
        });
        let starts = now
            .checked_sub(self.sync_start)
            .is_some_and(|age| age < 8_000_000_000);
        if let Some(status) = status.or(starts.then_some(info)) {
            let log = cs.reborrow_as_reader().get_log_carrot()?.to_str()?;
            let log = format!("Tesla sync: {status}  {log}");
            cs.set_log_carrot(log.trim_end());
        }
        Ok(())
    }
    pub fn commit_state(&mut self, state: car_state::Reader<'_>) -> Result<(), Error> {
        crate::core::replace_root(&mut self.state.out, state)?;
        Ok(())
    }
    pub fn set_soft_hold(&mut self, active: i16) {
        self.state.soft_hold = active;
    }
    pub fn init(&mut self, _io: &mut impl StartupIo) -> Result<(), Error> {
        Ok(())
    }
    pub fn deinit(&mut self, _io: &mut impl StartupIo) -> Result<(), Error> {
        Ok(())
    }
    pub fn take_diagnostics(&mut self) -> Vec<String> {
        std::mem::take(&mut self.state.prints)
    }
    pub fn take_warnings(&mut self) -> Vec<String> {
        Vec::new()
    }
    pub fn take_logs(&mut self) -> Vec<VehicleLog> {
        std::mem::take(&mut self.state.logs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brands::tesla::{parameters, turn_signals, ParamsInput};
    use openpilot_can::Frame;
    use openpilot_cereal::log_capnp::event;
    use openpilot_messaging::state::{Options, State as Subscriptions};

    const N: u64 = 10_000_000_000;
    const MS: u64 = 1_000_000;

    fn car(keys: &[(&str, &str)]) -> (tempfile::TempDir, Tesla) {
        let temp = tempfile::tempdir().unwrap();
        let settings = Params::open(temp.path(), "d").unwrap();
        settings.put_bool("OpenpilotEnabledToggle", true).unwrap();
        for (key, value) in keys {
            settings.put(key, value.as_bytes()).unwrap();
        }
        let fingerprints = [(1, vec![(0x3df, 8), (0x3c2, 8)])];
        let message = parameters(ParamsInput {
            candidate: "TESLA_MODEL_3",
            fingerprints: &fingerprints,
            firmware: &[],
            alpha_long: true,
            settings: &settings,
        })
        .unwrap();
        let vehicle = Tesla::new(Setup {
            params_bytes: &capnp::serialize::write_message_to_words(&message),
            dbc_root: &Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../../opendbc_repo/opendbc/dbc"),
            settings,
            fingerprints: &fingerprints,
            now_ns: N,
        })
        .unwrap();
        (temp, vehicle)
    }
    fn packet(now: u64, frames: &[(u32, u8, Vec<u8>)]) -> Packet {
        Packet {
            mono_time: now,
            frames: frames
                .iter()
                .map(|(address, bus, data)| Frame {
                    address: *address,
                    bus: *bus,
                    data: data.clone(),
                })
                .collect(),
        }
    }

    /// Codex 08: no carControl comes any more, and the lamp of our own goes out all the same.
    #[test]
    fn a_turn_signal_is_cancelled_without_the_controls() {
        let (_temp, mut vehicle) = car(&[("TeslaAutoTurnSignals", "1")]);
        let mut body = vec![0, 0, 0, 0, 0, 0, 0x10, 0];
        body[7] = turn_signals::body_checksum(&body);
        let lamps = [
            (0x311, 0, vec![0x14, 0, 0, 0, 0, 0, 0]),
            (0x3f5, 1, vec![0; 8]),
        ];
        let frames = [&lamps[..], &[(0x3e9, 1, body.clone())]].concat();
        vehicle.turn_signals.observe(&[packet(N, &frames)], N);
        let driver = turn_signals::Car {
            driver_valid: true,
            can_valid: true,
            drive: true,
            ..Default::default()
        };
        let request = turn_signals::Request {
            lat_active: true,
            direction: 1,
            request_id: 1,
            turn_desire: false,
            fresh: true,
            turn_hold_allowed: false,
            lamp_intent: None,
        };
        let lit = vehicle.turn_signals.update(&driver, &request, N);
        assert_eq!(lit[0].data[1] & 3, 1);
        let echo = packet(N + MS, &[(0x3e9, 0x81, lit[0].data.clone())]);
        vehicle.turn_signals.observe(&[echo], N + MS);
        let mut cancels = Vec::new();
        for i in 1..=40 {
            let now = N + i * 10 * MS;
            vehicle.update(&[packet(now, &frames)], now).unwrap();
            cancels.extend(
                vehicle
                    .take_urgent()
                    .into_iter()
                    .map(|f| (i, f.data[1] & 3)),
            );
        }
        assert!(
            cancels.first().is_some_and(|c| c.0 <= 25 && c.1 == 3),
            "{cancels:?}"
        );
    }

    /// carrot card.py `_tesla_gesture`.
    #[test]
    fn a_wheel_tap_asks_for_a_lane_or_the_gap_only_with_live_controls() {
        let run = |control_age: u64, lateral: bool, gear: car_state::GearShifter| {
            let (_temp, mut vehicle) =
                car(&[("TeslaWheelLeftTap", "1"), ("TeslaWheelRightTap", "2")]);
            let options = Options {
                ignore_frequency: vec!["carControl".into()],
                ..Options::default()
            };
            let mut subs = Subscriptions::new(&["carControl"], options).unwrap();
            let (mut lanes, mut commands) = (Vec::new(), Vec::new());
            for (i, position) in (0..).zip([0x55, 0x56, 0x55, 0x55, 0x55, 0x59, 0x55]) {
                let now = N + i * 100 * MS;
                let mut control = capnp::message::Builder::new_default();
                let mut event = control.init_root::<event::Builder<'_>>();
                event.set_valid(true);
                event.set_log_mono_time(now - control_age);
                let mut cc = event.init_car_control();
                cc.set_enabled(true);
                cc.set_lat_active(lateral);
                let bytes = capnp::serialize::write_message_to_words(&control);
                subs.update(now as f64 * 1e-9, &[bytes]).unwrap();
                let mut message = Message::new_default();
                let mut cs = message.init_root::<car_state::Builder<'_>>();
                cs.set_can_valid(true);
                cs.set_gear_shifter(gear);
                let wheel = packet(now, &[(0x3c2, 1, vec![0x29, position, 0, 0, 0, 0, 0, 0])]);
                let command = vehicle
                    .gesture(cs.reborrow(), &[wheel], &subs, now)
                    .unwrap();
                commands.extend(command);
                lanes.push(cs.get_tesla_wheel_lane_event());
            }
            (lanes, commands)
        };
        let drive = car_state::GearShifter::Drive;
        let asked = -((N + 200 * MS) as i64);
        let quiet = (vec![0; 7], vec![]);
        assert_eq!(
            run(0, true, drive),
            (vec![0, 0, asked, 0, 0, 0, 0], vec!["gapAdjustCruise"])
        );
        assert_eq!(run(0, false, drive), (vec![0; 7], vec!["gapAdjustCruise"]));
        assert_eq!(run(300 * MS, true, drive), quiet);
        assert_eq!(run(0, true, car_state::GearShifter::Park), quiet);
        let (_temp, vehicle) = car(&[]);
        assert!(vehicle.gestures.is_none());
    }

    #[test]
    fn the_status_line_leads_with_the_speed_sync_for_as_long_as_it_says_something() {
        let (_temp, mut vehicle) = car(&[("TeslaSpeedSync", "1")]);
        let press = Press {
            ticks: 1,
            active: true,
            metric: true,
            minimum: 30.,
            maximum: 140.,
        };
        let mut log = |after: u64, press: Option<Press>| {
            let mut message = Message::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_log_carrot("log");
            vehicle
                .sync_speed(cs.reborrow(), press, N + after * MS)
                .unwrap();
            let log = cs.into_reader().get_log_carrot().unwrap();
            log.to_str().unwrap().to_owned()
        };
        assert_eq!(
            log(0, None),
            "Tesla sync: Vehicle CAN + Long configured  log"
        );
        assert_eq!(log(100, Some(press)), "Tesla sync: no fresh DI  log");
        assert_eq!(log(3000, None), "Tesla sync: no fresh DI  log");
        assert_eq!(log(9000, None), "log");
        let (_temp, mut off) = car(&[]);
        let mut message = Message::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        off.sync_speed(cs.reborrow(), None, N).unwrap();
        assert!(!cs.has_log_carrot() && off.controller.speed_sync.is_none());
    }
}
