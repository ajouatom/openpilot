use super::{
    bus::Fingerprints,
    config::CarConfig,
    controller::Controller,
    flags as f,
    remote_press::{bvm_override, toggle_bvm, Press},
    state::{CanSetup, State},
    Error,
};
use capnp::message::{Builder, HeapAllocator};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::car_state;
use openpilot_params::Params;
use std::path::Path;

pub struct Setup<'a> {
    pub params_bytes: &'a [u8],
    pub dbc_root: &'a Path,
    pub settings: Params,
    pub fingerprints: &'a Fingerprints,
    pub now_ns: u64,
}

pub struct Hyundai {
    pub state: State,
    pub controller: Controller,
    pub spas: super::spas_signals::SpasSignals,
    spas_logged: (String, f64),
    pub kick: super::kick::Kick,
    kick_logged: &'static str,
    /// card.py `remote_blinker`: the Bluetooth remote's blinker and BVM
    /// presses.
    remote: super::remote_press::RemotePress,
    /// carcontroller `remote_bvm`: the view a remote press asked for (1 left,
    /// 2 right) until it is pressed again.
    pub(super) remote_bvm: u8,
    /// `ClassicCgwBlinker` (classic CAN only, opt-in test switch).
    pub cgw: super::cgw_kick::CgwKick,
    cgw_logged: (&'static str, u8),
}

impl Hyundai {
    pub fn new(setup: Setup<'_>) -> Result<Self, Error> {
        let config = CarConfig::decode(setup.params_bytes, &setup.settings)?;
        let path = setup.dbc_root.join(if config.flags & f::CANFD != 0 {
            "hyundai_canfd_generated.dbc"
        } else {
            "hyundai_kia_generic.dbc"
        });
        let state = State::new(
            config,
            setup.settings,
            CanSetup {
                path: &path,
                fingerprints: setup.fingerprints,
                now_ns: setup.now_ns,
            },
        )?;
        let controller = Controller::new(&state)?;
        let spas = super::spas_signals::SpasSignals::new(
            state.config.flags & f::CANFD_SPAS_BLINKERS != 0,
            state.config.bus.ecan,
            &state.config.candidate,
        );
        let mut kick = super::kick::Kick::new(
            state.config.kick && state.config.flags & f::CANFD != 0,
            state.config.bus,
        );
        kick.no_lever = state.config.kick_no_lever;
        if state.config.kick_alt_stalk {
            kick.stalk_address = super::spas::ALT_STALK;
        }
        kick.no_stock = state.config.kick_no_stock;
        kick.gv80 = state.config.candidate == "GENESIS_GV80";
        kick.line_score = (state.config.candidate == "HYUNDAI_IONIQ_5_PE" && !kick.no_lever)
            .then(super::line_score::LineScore::default);
        let cgw = super::cgw_kick::CgwKick::new(
            state.config.classic_cgw && state.config.flags & f::CANFD == 0,
        );
        Ok(Self {
            state,
            controller,
            spas,
            spas_logged: (String::new(), 0.),
            kick,
            kick_logged: "idle",
            remote: super::remote_press::RemotePress::default(),
            remote_bvm: 0,
            cgw,
            cgw_logged: ("idle", 0),
        })
    }

    pub fn update(
        &mut self,
        packets: &[Packet],
        now_ns: u64,
    ) -> Result<Builder<HeapAllocator>, Error> {
        let mut message = self.state.update(packets, now_ns)?;
        let now = now_ns as f64 * 1e-9;
        self.spas.observe(packets, now);
        if self.kick.configured {
            self.kick.refresh(&self.state.settings, now);
            self.kick
                .observe(packets, message.get_root::<car_state::Builder<'_>>()?, now);
        }
        if self.cgw.configured {
            self.cgw.refresh(&self.state.settings, now);
            self.cgw.observe(packets, now);
        }
        Ok(message)
    }
    pub fn apply(&mut self, input: super::ApplyInput<'_>) -> Result<super::ApplyOutput, Error> {
        let mut spas_sends = Vec::new();
        if self.spas.enabled {
            if let Some(subscribers) = input.subscribers {
                let now = input.now_ns as f64 * 1e-9;
                let cs = self
                    .state
                    .out
                    .get_root_as_reader::<car_state::Reader<'_>>()?;
                spas_sends = self.spas.update(super::spas_signals::Inputs {
                    cs,
                    subscribers,
                    settings: &self.state.settings,
                    now,
                    initialized: input.initialized,
                    controller_frame: u64::from(self.controller.frame),
                    writer: &mut self.controller.writer,
                    bus: self.state.config.bus,
                })?;
                // carrot card.py: CC.hudControl.physicalBlinkerHold = hold_value.
                self.controller.external_hold = self.spas.hold_value;
                self.log_spas(cs_blinkers(&self.state)?, now);
            }
        }
        if !self.spas.enabled {
            // controlsd's physical-hold.json lease (B1 path, carrot physical.py).
            self.controller.external_hold =
                input.control.get_hud_control()?.get_physical_blinker_hold();
        }
        let now = input.now_ns as f64 * 1e-9;
        // card.py `remote_blinker_update`: this cycle's press of the remote.
        // A blinker press goes to whichever Kick this car has, a BVM press
        // toggles the view where panda lets 0x400 out (its bus 0).
        let bvm = self.state.config.flags & f::CANFD != 0 && self.state.config.bus.ecan % 4 == 0;
        let press = if self.kick.configured || self.cgw.configured || bvm {
            self.remote.read(input.monotonic_ns as f64 * 1e-9)
        } else {
            None
        };
        let press = match press {
            Some(Press::Blinker(side)) => side,
            Some(Press::Bvm(view)) if bvm => {
                self.remote_bvm = toggle_bvm(self.remote_bvm, view);
                0
            }
            _ => 0,
        };
        if self.kick.configured {
            // carrot card.py `kick_valid`.
            let fresh = |name: &str| {
                input.subscribers.is_some_and(|subs| {
                    subs.topic(name).is_ok_and(|t| {
                        t.valid && t.alive && (0. ..0.2).contains(&(now - t.receive_time))
                    })
                })
            };
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            let valid = cs.get_can_valid()
                && !input.impact_reboot
                && input.model.is_some()
                && fresh("carControl")
                && fresh("modelV2");
            self.kick.update(valid, now);
            // carrot 5ab1b474d: the model lane phase only while the kick inputs
            // are valid.
            let lane = input
                .model
                .filter(|_| valid)
                .and_then(|model| {
                    use openpilot_cereal::log_capnp::{LaneChangeDirection, LaneChangeState};
                    let meta = model.get_meta().ok()?;
                    let phase = match meta.get_lane_change_state().ok()? {
                        LaneChangeState::Off => "off",
                        LaneChangeState::PreLaneChange => "preLaneChange",
                        LaneChangeState::LaneChangeStarting => "laneChangeStarting",
                        LaneChangeState::LaneChangeFinishing => "laneChangeFinishing",
                    };
                    let direction = match meta.get_lane_change_direction().ok()? {
                        LaneChangeDirection::Left => "left",
                        LaneChangeDirection::Right => "right",
                        LaneChangeDirection::None => "none",
                    };
                    Some(super::bluetooth_tap::LaneState { phase, direction })
                })
                .unwrap_or(super::bluetooth_tap::LaneState::UNKNOWN);
            let lateral_active = input.control.get_lat_active();
            match input.subscribers {
                Some(subs) => {
                    self.kick.request(
                        cs,
                        now,
                        input.initialized,
                        subs,
                        &self.state.settings,
                        lane,
                        lateral_active,
                    )?;
                }
                None => self.kick.direction = 0,
            }
            // joongyu01/carrot-wip-dev: kick_pulse asks for the lamp; the
            // policy worker's direction above is not used, so one remote
            // blinker press lights through the pulse alone. It reads
            // CS.modelV2 (valid and alive) without carrot's kick_valid gate.
            if let Some(line) = &mut self.kick.line_score {
                line.update(now, input.model, cs, input.control, input.subscribers);
            }
            let nav = input
                .subscribers
                .map_or(0, |subs| self.kick.nav_turn(cs, subs, now));
            self.kick
                .pulse_request(cs, input.model, self.controller.frame, press, nav);
            // The SPAS lease path owns APRK when it is on; an idle state
            // still gives the ECU back after the Kick was switched off.
            if self.kick.test_status != self.kick_logged {
                self.kick_logged = self.kick.test_status;
                self.state.inputs.diagnostics.logs.push(crate::core::VehicleLog {
                    level: crate::query::DiagnosticLevel::Info,
                    message: format!(
                        "hyundai_kick_test status={} direction={} output_ready={} no_lever={}",
                        self.kick.test_status,
                        self.kick.direction,
                        self.kick.output_ready,
                        self.kick.no_lever
                    ),
                });
            }
            if self.state.config.flags & f::CANFD_SPAS_BLINKERS == 0 && self.kick.aprk_running() {
                spas_sends.extend(self.kick.aprk_blinkers(
                    &mut self.controller.writer,
                    cs,
                    self.controller.frame,
                )?);
            }
        }
        if self.cgw.configured {
            let fresh = |name: &str| {
                input.subscribers.is_some_and(|subs| {
                    subs.topic(name).is_ok_and(|t| {
                        t.valid && t.alive && (0. ..0.2).contains(&(now - t.receive_time))
                    })
                })
            };
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            let valid = cs.get_can_valid()
                && !input.impact_reboot
                && input.model.is_some()
                && fresh("carControl")
                && fresh("modelV2");
            self.cgw.update(valid, now);
            match input.subscribers {
                Some(subs) => {
                    self.cgw
                        .request(cs, now, input.initialized, subs, &self.state.settings)?;
                }
                None => self.cgw.direction = 0,
            }
            // joongyu01/carrot-wip-dev `cgw_blinkers`: with CanfdBlinkerKick
            // on, kick_pulse asks for the lamp instead of the policy worker.
            self.cgw.pulse_request(
                cs,
                input.model.filter(|_| valid),
                self.controller.frame,
                press,
                now,
            );
        }
        let engaged = input.control.get_enabled();
        let isolation_mask = input
            .model
            .and_then(|model| model.get_meta().ok())
            .map(|meta| meta.get_indicator_isolation_mask());
        let mut output = self.controller.apply(&mut self.state, input)?;
        bvm_override(
            &mut output.can,
            self.state.bvm_stock.clock,
            self.state.config.bus.ecan,
            self.remote_bvm,
        );
        if !spas_sends.is_empty() {
            spas_sends.append(&mut output.can);
            output.can = spas_sends;
        }
        if self.kick.configured {
            output.can = self
                .kick
                .isolate(std::mem::take(&mut output.can), isolation_mask, now);
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            self.kick.feedback(cs, now, &output.can);
        }
        if self.cgw.configured {
            let cs = self
                .state
                .out
                .get_root_as_reader::<car_state::Reader<'_>>()?;
            let frames = self
                .cgw
                .frames(cs, engaged, isolation_mask, now, &self.state.settings);
            self.cgw.feedback(now, &frames);
            output.can.extend(frames);
            self.log_cgw();
        }
        // joongyu01 `stock_bvm_active`: while the car shows its own
        // blind-spot view, our 0x400 steps aside.
        self.state
            .bvm_stock
            .yield_ours(&mut output.can, self.state.config.bus.ecan);
        Ok(output)
    }
    /// One line per status or side change, so a drive or parked test can be
    /// read back from the rlog.
    fn log_cgw(&mut self) {
        let c = &self.cgw;
        if (c.status, c.direction) != self.cgw_logged {
            self.state
                .inputs
                .diagnostics
                .logs
                .push(crate::core::VehicleLog {
                    level: crate::query::DiagnosticLevel::Info,
                    message: format!(
                        "hyundai_classic_cgw status={} direction={} sent={} test={} lamp_sent={}",
                        c.status, c.direction, c.sent, c.test_value, c.lamp_sent
                    ),
                });
            self.cgw_logged = (c.status, c.direction);
        }
    }
    /// carrot card.py `cloudlog.event('hyundai_spas', ...)`: on every status
    /// change, and once a second while a session or a parked trial runs.
    fn log_spas(&mut self, blinkers: (bool, bool), now: f64) {
        let s = &self.spas;
        let running = s.session.state != super::spas::State::Idle
            || (s.test_direct && s.test_request.is_some());
        if s.status != self.spas_logged.0 || (running && now >= self.spas_logged.1) {
            self.state.inputs.diagnostics.logs.push(crate::core::VehicleLog {
                level: crate::query::DiagnosticLevel::Info,
                message: format!(
                    "hyundai_spas state={} reason={} request={:?} direction={:?} left={} right={} hold={} trial={} trial_status={} restored_ack={} stock_resumed={}",
                    s.session.state.name(),
                    s.session.reason,
                    s.session.request(),
                    s.session.direction(),
                    blinkers.0,
                    blinkers.1,
                    s.hold_value,
                    s.test_setting,
                    s.status,
                    s.session.restore_ack,
                    s.session.stock_resumed,
                ),
            });
            self.spas_logged = (s.status.clone(), now + 1.);
        }
    }
    pub fn init(&mut self, io: &mut impl crate::firmware_query::StartupIo) -> Result<(), Error> {
        super::startup::init(&mut self.state, io)
    }
    pub fn deinit(&mut self, _io: &mut impl crate::firmware_query::StartupIo) -> Result<(), Error> {
        Ok(())
    }
    pub fn set_soft_hold(&mut self, active: i16) {
        self.state.soft_hold = active;
    }
    pub fn commit_state(&mut self, state: car_state::Reader<'_>) -> Result<(), Error> {
        self.state.commit(state)
    }
    pub fn take_diagnostics(&mut self) -> Vec<String> {
        let mut lines = std::mem::take(&mut self.state.inputs.diagnostics.prints);
        lines.append(&mut self.controller.buttons.diagnostics);
        lines
    }
    pub fn take_logs(&mut self) -> Vec<crate::core::VehicleLog> {
        let mut logs = std::mem::take(&mut self.state.inputs.diagnostics.logs);
        logs.append(&mut self.controller.steering.logs);
        logs
    }
    pub fn take_warnings(&mut self) -> Vec<String> {
        let mut warnings = std::mem::take(&mut self.state.inputs.diagnostics.warnings);
        if let Some(stopping) = &mut self.controller.stopping {
            warnings.append(&mut stopping.warnings);
        }
        warnings
    }
}

fn cs_blinkers(state: &State) -> Result<(bool, bool), Error> {
    let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
    Ok((cs.get_left_blinker(), cs.get_right_blinker()))
}
