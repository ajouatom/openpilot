//! Native CAN-FD lane-change lamp "Kick" (carrot PR580 and follow-ups:
//! 00d9cae3b, 6393f9518, 2accb1fa3, a31a59ca2, 9ebd9326e, 6af3073e3,
//! acb8816fe, 0dae168f6).
//!
//! Port of carrot's `openpilot/selfdrive/car/hyundai_kick.py` (`KickOutput`)
//! and `carcontroller.aprk_blinkers`. For a camera-SCC car whose stock SPAS
//! sender (APRK) is on ECAN: the common indicator policy worker runs in Kick
//! mode, a fresh hold or tap becomes SPAS2 BLINKER_CONTROL, and the parking
//! ECU is asked to go quiet around it (`10 03`, `28 83 01`) or, unanswered
//! and with `CanfdBlinkerKickMode` 1, panda holds each of our SPAS frames and
//! sends it right behind the stock one (`CANFD_BLINKER_KICK`).
//!
//! It complements the SPAS solo/lease path (`spas_signals`), which owns cars
//! without a stock SPAS sender; the two flags are exclusive at fingerprint.
use super::bluetooth_tap::{BluetoothTap, LaneState};
use super::kick_pulse::{self, KickPulse};
use super::lane_crossing;
use super::nav_turn::NavTurn;
use super::line_score::LineScore;
use super::{
    bus::CanBus,
    canfd_maintenance,
    spas::{self, Session, SPAS},
    spas2_echo,
    wire::CanWriter,
    Error,
};
use crate::blink::{
    owner::Owner,
    source::{
        lane_request, ownership_journal, record_ownership, revoke_lane_request, Feedback, Mode,
        Record, Worker,
    },
    Side,
};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::car_capnp::car_state;
use openpilot_cereal::log_capnp::{self, model_data_v2};
use openpilot_messaging::state::State as Subscribers;
use openpilot_params::Params;
use serde_json::json;
use std::collections::VecDeque;

/// Parked Kick test (1 left, 2 right): the same output path as a driving
/// request, 3 s in P with the car standing and not engaged.
pub const TEST_KEY: &str = "CanfdBlinkerKickTest";
const TEST_LENGTH: f64 = 3.0;
/// No-stock Kick: no stock SPAS frame for this long before and while sending.
const NO_STOCK_QUIET: f64 = 1.0;
/// Zero-direction tail after each no-stock session: 0.3 s at 50 Hz.
const NO_STOCK_TAIL_FRAMES: u32 = 15;
/// No-stock SPAS2 runs: at most 0.45 s on, then at least 0.1 s off
/// (10 ms calls). 20 ms gaps do not reset the ESC's timer, 0.1 s does.
const BURST_ON_CALLS: u32 = 45;
const BURST_OFF_CALLS: u32 = 10;
/// `10 03`: extended session; `28 83 01`: communication control off,
/// no response requested; `10 01`: default session.
const APRK_COM_DISABLE: [u8; 8] = [0x03, 0x28, 0x83, 0x01, 0, 0, 0, 0];
/// 0.4 s at 100 Hz to answer `10 03`.
const APRK_REPLY_FRAMES: u32 = 40;
/// The stock SPAS stream must stay off ECAN this long before we send.
const APRK_QUIET: f64 = 0.1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Aprk {
    Idle,
    Ask,
    WaitQuiet,
    Active,
    Failed,
}

fn fresh(stamp: f64, now: f64, ttl: f64) -> bool {
    stamp.is_finite() && (0. ..ttl).contains(&(now - stamp))
}

fn side_code(side: Side) -> u8 {
    match side {
        Side::Left => 3,
        Side::Right => 4,
    }
}

/// `CanfdBlinkerSpas2Only` 3/4: SPAS2 for this many 10 ms calls (0.35 s,
/// 0.45 s), then `SPAS2_BURST_OFF` without, so the ESC never sees the 0.5 s
/// in a row that turns ACC/FCA off (Sorento HEV 11-19/20).
fn burst_on(spas2_only: i32) -> Option<u32> {
    match spas2_only {
        3 => Some(35),
        4 => Some(45),
        _ => None,
    }
}
const SPAS2_BURST_OFF: u32 = 10;

/// What `kick_pulse` reads from modelV2, copied out of the message.
pub(super) struct ModelLines {
    frame_id: u32,
    lines: Vec<Option<f64>>,
    probs: Vec<f64>,
    edges: Vec<Option<f64>>,
    phase: kick_pulse::Phase,
    bit: u8,
    isolation_mask: u8,
    hold_lines: Option<[f64; 2]>,
}

impl ModelLines {
    /// `None` when the message cannot be read: no transition this frame.
    pub(super) fn read(model: model_data_v2::Reader<'_>) -> Option<Self> {
        use log_capnp::{LaneChangeDirection, LaneChangeState};
        let first = |list: capnp::struct_list::Reader<'_, log_capnp::x_y_z_t_data::Owned>| {
            list.iter()
                .map(|line| line.get_y().map(|y| y.iter().next().map(f64::from)))
                .collect::<Result<Vec<_>, _>>()
                .ok()
        };
        let meta = model.get_meta().ok()?;
        let lines = first(model.get_lane_lines().ok()?)?;
        let hold_lines = match (lines.get(1), lines.get(2)) {
            (Some(Some(left)), Some(Some(right))) => Some([*left, *right]),
            _ => None,
        };
        Some(Self {
            frame_id: model.get_frame_id(),
            probs: model
                .get_lane_line_probs()
                .ok()?
                .iter()
                .map(f64::from)
                .collect(),
            edges: first(model.get_road_edges().ok()?)?,
            phase: match meta.get_lane_change_state().ok()? {
                LaneChangeState::Off => kick_pulse::Phase::Off,
                LaneChangeState::PreLaneChange => kick_pulse::Phase::Pre,
                LaneChangeState::LaneChangeStarting => kick_pulse::Phase::Starting,
                LaneChangeState::LaneChangeFinishing => kick_pulse::Phase::Finishing,
            },
            bit: match meta.get_lane_change_direction().ok()? {
                LaneChangeDirection::Left => 1,
                LaneChangeDirection::Right => 2,
                LaneChangeDirection::None => 0,
            },
            isolation_mask: meta.get_indicator_isolation_mask(),
            hold_lines,
            lines,
        })
    }

    pub(super) fn view(&self) -> kick_pulse::ModelView<'_> {
        kick_pulse::ModelView {
            lines: lane_crossing::Model {
                frame_id: self.frame_id,
                lines: &self.lines,
                probs: &self.probs,
                edges: &self.edges,
            },
            phase: self.phase,
            bit: self.bit,
            isolation_mask: self.isolation_mask,
            hold_lines: self.hold_lines,
        }
    }
}

pub struct Kick {
    /// `CANFD_BLINKER_KICK` in the car's safety config.
    pub configured: bool,
    bus: CanBus,
    owner: Owner,
    contract: Session,
    contract_admitted: bool,
    next_update: f64,
    last_journal: f64,
    journal_direction: u8,
    driver_stamp: f64,
    driver_pressed_at: f64,
    driver_direction: Option<u8>,
    driver_counts: [u8; 2],
    one_touch: super::stalks::OneTouch,
    source_counts: Option<[u8; 2]>,
    worker: Option<Worker>,
    record: Option<Record>,
    seen: VecDeque<String>,
    pub request_id: Option<String>,
    request_side: u8,
    /// carrot bd6e53745: the current request when it is an admitted
    /// high-speed TBT right lane request.
    tbt_lane_id: Option<String>,
    /// carrot 40d6e529a/5ab1b474d: an explicit Bluetooth tap's request, the
    /// device that sent it and its bounded flash/lane observer.
    bluetooth_lane: Option<(String, String)>,
    pub bluetooth_tap: Option<BluetoothTap>,
    accepted_id: Option<String>,
    last_sent: f64,
    first_sent: Option<f64>,
    request_started: f64,
    tap_until: f64,
    tapping: bool,
    ready: bool,
    feedback: Feedback,
    feedback_at: f64,
    // Settings, refreshed every 0.5 s.
    settings_at: f64,
    kick_setting: bool,
    onroad: bool,
    /// `CanfdBlinkerKickMode`: 0 only after an acknowledgement, 1 panda
    /// piggyback, 2 direct 25 Hz, 3 direct 100 Hz. Direct sending is
    /// panda's (`CANFD_SPAS_DIRECT`, set at fingerprint).
    kick_mode: i32,
    /// `CanfdBlinkerKickTest`: 1 left / 2 right, one parked 3 s run.
    test_setting: i32,
    test_armed: bool,
    test_until: f64,
    test_serial: u32,
    /// `idle`, `test_running`, `test_done`, `test_stopped`, `test_refused`.
    pub test_status: &'static str,
    // CAN timing for the APRK handshake (carstate `_update_aprk`).
    can_at: f64,
    stock_at: f64,
    ack_at: f64,
    // carcontroller `aprk_blinkers`.
    pub aprk: Aprk,
    aprk_frame: u32,
    aprk_at: f64,
    /// carrot bf11c1388: when the last probe went unanswered with a healthy
    /// stock stream (0 = none). My branch clears it on the next call, so it
    /// never skips the 400 ms probe.
    aprk_no_reply_at: f64,
    aprk_acked: bool,
    aprk_buses: Vec<u8>,
    aprk_request_id: Option<String>,
    /// The direction this cycle's request asks for (3 left, 4 right, 0).
    pub direction: u8,
    pub output_ready: bool,
    /// `CanfdBlinkerKickNoLever` on a car with stock SPAS but no 0x3C1
    /// (Tucson HDA1, 11-26): no verified lever. The lamp is kept from reading
    /// back as the driver by the ownership journal + isolation mask (`isolate`,
    /// unchanged), and drivingd treats the car as an external-output car.
    pub no_lever: bool,
    /// carrot 9f212fae5: the selected independent lever message.
    pub stalk_address: u32,
    /// Its latest one-touch mask.
    driver_tap: u8,
    /// `CanfdBlinkerKickNoStock` on a car with no stock SPAS sender at all
    /// (Niro HEV 2nd gen, 12-01): no APRK handshake, SPAS sent directly at
    /// the stock 50 Hz while no stock frame is seen, and every session ends
    /// with zero-direction frames (the body controller replays the last
    /// direction it saw otherwise; owner's IONIQ 5 PE, 11-16).
    pub no_stock: bool,
    /// Zero-direction SPAS2 frames left to send after a no-stock session.
    tail_left: u32,
    /// The current SPAS2 run started / the last SPAS2 went out (10 ms calls).
    burst_start: u32,
    last_spas2: Option<u32>,
    /// joongyu01/carrot-wip-dev: the lamp request comes from `kick_pulse`
    /// (the driver's lane crossing, a model lane change start), not from the
    /// policy worker.
    pub pulse: KickPulse,
    /// The navigation's left and right turns, for `pulse`.
    nav_turn: NavTurn,
    always_lateral: bool,
    /// `CanfdBlinkerKickModelMode`: 0 hold, 1 off, 2/3/4 = 3/5/7 flashes.
    model_mode: i32,
    /// `CanfdBlinkerSpas2Only`: 0 SPAS1+SPAS2, 1 the ECU left on and SPAS2
    /// only, 2 the ECU silenced and SPAS2 only, 3/4 = 1 in 0.35/0.45 s bursts.
    spas2_only: i32,
    /// The value the running APRK session started with.
    aprk_spas2_only: i32,
    /// This session follows the stock stream after the ECU refused to go
    /// quiet: SPAS2 only.
    aprk_refused: bool,
    /// The last frame a SPAS2 of the stock-present path went out; a burst
    /// session starts `SPAS2_BURST_OFF` after it.
    spas2_sent: Option<u32>,
    /// The owner's IONIQ 5 PE: the score its lane changes by hand are known by.
    pub line_score: Option<LineScore>,
    /// GENESIS_GV80: our SPAS2 carries the car's own constant fields
    /// (joongyu01/carrot-wip-dev `spas2_template`).
    pub gv80: bool,
    /// The car's latest valid SPAS2; all zero before the first.
    spas2_stock: [u8; 32],
}

impl Kick {
    pub fn new(configured: bool, bus: CanBus) -> Self {
        Self {
            configured,
            bus,
            owner: Owner::new("CANFD Kick").nonblocking_acquire(),
            contract: Session::new(bus.ecan),
            contract_admitted: false,
            next_update: 0.,
            last_journal: 0.,
            journal_direction: 0,
            driver_stamp: -1.,
            driver_pressed_at: -1.,
            driver_direction: None,
            driver_counts: [0; 2],
            one_touch: super::stalks::OneTouch::default(),
            source_counts: None,
            worker: None,
            record: None,
            seen: VecDeque::with_capacity(256),
            request_id: None,
            request_side: 0,
            tbt_lane_id: None,
            bluetooth_lane: None,
            bluetooth_tap: None,
            accepted_id: None,
            last_sent: -1.,
            first_sent: None,
            request_started: 0.,
            tap_until: 0.,
            tapping: false,
            ready: false,
            feedback: Feedback::default(),
            feedback_at: 0.,
            settings_at: f64::NEG_INFINITY,
            kick_setting: false,
            onroad: false,
            kick_mode: 1,
            test_setting: 0,
            test_armed: true,
            test_until: 0.,
            test_serial: 0,
            test_status: "idle",
            can_at: 0.,
            aprk_no_reply_at: 0.,
            stock_at: 0.,
            ack_at: 0.,
            aprk: Aprk::Idle,
            aprk_frame: 0,
            aprk_at: 0.,
            aprk_acked: false,
            aprk_buses: Vec::new(),
            aprk_request_id: None,
            direction: 0,
            output_ready: false,
            no_lever: false,
            stalk_address: super::spas::CLASSIC_STALK,
            driver_tap: 0,
            no_stock: false,
            tail_left: 0,
            burst_start: 0,
            last_spas2: None,
            pulse: KickPulse::default(),
            nav_turn: NavTurn::default(),
            always_lateral: false,
            model_mode: 0,
            spas2_only: 0,
            aprk_spas2_only: 0,
            aprk_refused: false,
            spas2_sent: None,
            line_score: None,
            gv80: false,
            spas2_stock: [0; 32],
        }
    }

    /// `CanfdBlinkerKick` can switch the Kick off mid-drive; switching it on
    /// waits for the next start (the safety flag is set at fingerprint).
    pub fn refresh(&mut self, settings: &Params, now: f64) {
        if now - self.settings_at < 0.5 {
            return;
        }
        self.settings_at = now;
        self.kick_setting = settings.get_bool("CanfdBlinkerKick").unwrap_or(false);
        self.onroad = settings.get_bool("IsOnroad").unwrap_or(false);
        self.kick_mode =
            super::parameters::setting_int(settings, "CanfdBlinkerKickMode").unwrap_or(1);
        self.test_setting = super::parameters::setting_int(settings, TEST_KEY).unwrap_or(0);
        self.model_mode =
            super::parameters::setting_int(settings, "CanfdBlinkerKickModelMode").unwrap_or(0);
        self.spas2_only =
            super::parameters::setting_int(settings, "CanfdBlinkerSpas2Only").unwrap_or(0);
        self.always_lateral = settings.get_bool("AlwaysLateral").unwrap_or(false);
    }

    /// The navigation turn under way for `pulse_request`: 3 left, 4 right.
    pub fn nav_turn(&mut self, cs: car_state::Reader<'_>, subs: &Subscribers, now: f64) -> u8 {
        let enabled = self.enabled();
        self.nav_turn
            .update(cs, subs, now, enabled, self.always_lateral)
    }

    /// joongyu01/carrot-wip-dev `kick_pulse` as this cycle's request: the
    /// policy worker's direction is not used. A Kick that may not run (not
    /// in D, the other side's lamp on, the setting off) cuts its pulse.
    /// `remote`: a Bluetooth remote blinker press on this cycle (3 left,
    /// 4 right), the driver's own request like a lever tap: one stock
    /// one-touch in any gear. `nav`: `nav_turn`.
    pub fn pulse_request(
        &mut self,
        cs: car_state::Reader<'_>,
        model: Option<model_data_v2::Reader<'_>>,
        frame: u32,
        remote: u8,
        nav: u8,
    ) {
        if self.testing() {
            return;
        }
        // Policy requests neither restart nor end an APRK session here.
        self.aprk_request_id.clone_from(&self.request_id);
        let gear_drive = cs
            .get_gear_shifter()
            .unwrap_or(car_state::GearShifter::Unknown)
            == car_state::GearShifter::Drive;
        let lines = model.and_then(ModelLines::read);
        let active = self.pulse.update(&kick_pulse::Input {
            frame,
            enabled: self.enabled(),
            model_mode: self.model_mode,
            cgw: false,
            score: self.line_score.as_ref().map(LineScore::score),
            gear_drive,
            auto_paused: cs.get_auto_blinker_paused(),
            cancel_latch: cs.get_cruise_cancel_state(),
            lever: cs.get_blinker_lever() != 0,
            trailer: cs.get_trailer_connected(),
            lamp: cs.get_left_blinker() || cs.get_right_blinker(),
            tunnel: cs.get_navi_tunnel() || cs.get_navi_roundabout(),
            lane_colors: [
                i32::from(cs.get_left_lane_line()),
                i32::from(cs.get_right_lane_line()),
            ],
            torque: f64::from(cs.get_steering_torque()),
            torque_min: lane_crossing::TORQUE_MIN,
            model: lines.as_ref().map(ModelLines::view),
            // Not with the setting off, unlike my branch: panda admits SPAS
            // only on the Kick flag, and without the Kick's lease another
            // adapter may light the same press.
            remote: if self.enabled() { remote } else { 0 },
            nav,
        });
        let opposite = if self.pulse.side == 3 {
            cs.get_right_blinker()
        } else {
            cs.get_left_blinker()
        };
        let kick = self.enabled() && gear_drive && active && !opposite;
        let remote = self.pulse.remote_pulse && active;
        if !(kick || remote) {
            self.pulse.end = self.pulse.end.min(frame);
            self.pulse.model_pulse = false;
        }
        self.direction = if kick || remote { self.pulse.side } else { 0 };
    }

    /// The owner's IONIQ 5 PE: its parking ECU has never answered (0 of 224 lamps), and the
    /// 0.4 s of waiting for it put the lamp of 57 of 458 lane changes by hand after the line
    /// instead of before it. The lamp needs no answer: older versions sent 0.05 s after asking
    /// and lit it 152 of 153 times, and it lit 3 of 3 times unasked (12-14). Mode 0 and
    /// `CanfdBlinkerSpas2Only` 2 are about the answer and still ask.
    fn never_answers(&self) -> bool {
        self.line_score.is_some() && self.kick_mode != 0 && self.spas2_only == 0
    }

    /// The handshake ate the start of the pulse: run its full length again.
    fn restart_pulse(&mut self, frame: u32) {
        if !self.testing() && frame < self.pulse.end {
            self.pulse.restart(frame);
        }
    }

    /// The parked test runs (or is winding down) this cycle.
    pub fn testing(&self) -> bool {
        self.test_until > 0.
    }

    fn end_test(&mut self, status: &'static str, settings: &Params) {
        self.test_status = status;
        self.test_until = 0.;
        self.request_id = None;
        self.request_side = 0;
        self.accepted_id = None;
        self.direction = 0;
        let _ = settings.put(TEST_KEY, b"0");
    }

    fn enabled(&self) -> bool {
        self.configured && self.onroad && self.kick_setting
    }

    fn exclusive(&self, now: f64, can_valid: bool) -> bool {
        self.owner.held && fresh(self.owner.renewed(), now, 0.2) && self.enabled() && can_valid
    }

    /// carrot `observe_driver` plus carstate `_update_aprk`. Rewrites the
    /// lever fields of this frame's carState.
    pub fn observe(&mut self, packets: &[Packet], mut cs: car_state::Builder<'_>, now: f64) {
        if !self.configured {
            return;
        }
        let ecan = self.bus.ecan;
        for packet in packets {
            let received = packet.mono_time as f64 * 1e-9;
            self.can_at = self.can_at.max(received);
            for frame in &packet.frames {
                if frame.bus == ecan && SPAS.iter().any(|(a, _)| *a == frame.address) {
                    self.stock_at = self.stock_at.max(received);
                    if self.gv80 {
                        spas2_echo::remember(&mut self.spas2_stock, frame);
                    }
                } else if frame.address == spas::RESPONSE
                    && (frame.bus == ecan || frame.bus == self.bus.acan)
                    && frame.data.len() >= 3
                    && frame.data[1] == 0x50
                    && frame.data[2] == 0x03
                {
                    self.ack_at = self.ack_at.max(received);
                }
            }
        }
        let can_valid = cs.reborrow_as_reader().get_can_valid();
        // USB/BLE can synthesize 0x3C1. Trust this independent lever message
        // only after the Kick holds the shared lease and drained theirs.
        let exclusive = self.exclusive(now, can_valid);
        let source = {
            let reader = cs.reborrow_as_reader();
            [
                reader.get_left_blinker_stalk_count(),
                reader.get_right_blinker_stalk_count(),
            ]
        };
        // Keep ordinary lever events while the Kick is off or awaiting
        // ownership; apply deltas so a source switch cannot invent a press.
        match self.source_counts {
            None => self.driver_counts = source,
            Some(previous) if !exclusive => {
                for i in 0..2 {
                    self.driver_counts[i] = self.driver_counts[i]
                        .wrapping_add(source[i])
                        .wrapping_sub(previous[i]);
                }
            }
            Some(_) => {}
        }
        self.source_counts = Some(source);
        if !exclusive || !fresh(self.driver_stamp, now, 0.35) {
            self.driver_direction = None;
            self.one_touch = super::stalks::OneTouch::default();
        }
        if exclusive {
            for packet in packets {
                let stamp = packet.mono_time as f64 * 1e-9;
                for frame in &packet.frames {
                    if frame.bus != ecan {
                        continue;
                    }
                    if SPAS.iter().any(|(a, _)| *a == frame.address) {
                        if fresh(stamp, now, 0.1) {
                            self.contract
                                .observe(frame.address, frame.bus, &frame.data, stamp);
                            let run = self.contract.stock_consecutive(frame.address);
                            if run == 0 || (self.request_id.is_some() && run < 2) {
                                self.contract_admitted = false;
                            }
                        } else {
                            self.contract.break_stock(frame.address);
                            self.contract_admitted = false;
                        }
                    }
                    if frame.address != self.stalk_address {
                        continue;
                    }
                    let lever = super::spas::decode_stalk(frame.address, &frame.data);
                    let Some((direction, tap)) = lever.filter(|_| fresh(stamp, now, 0.35)) else {
                        self.driver_direction = None;
                        self.driver_stamp = -1.;
                        self.one_touch = super::stalks::OneTouch::default();
                        continue;
                    };
                    self.driver_tap = tap;
                    let repeated = frame.address == super::spas::CLASSIC_STALK
                        && self
                            .one_touch
                            .repeated(packet.mono_time, direction, tap, &frame.data);
                    // Establish neutral after startup, loss or an invalid
                    // frame before accepting a press; count a press and
                    // release that land in one batch.
                    match self.driver_direction {
                        Some(previous) => {
                            if matches!(direction, 1 | 2) && previous & direction == 0 {
                                if !repeated {
                                    let i = usize::from(direction - 1);
                                    self.driver_counts[i] = self.driver_counts[i].wrapping_add(1);
                                }
                                self.driver_pressed_at = now;
                            }
                            self.driver_direction = Some(direction);
                        }
                        None if direction == 0 => self.driver_direction = Some(0),
                        None => {}
                    }
                    self.driver_stamp = stamp;
                }
            }
        }
        if self.no_lever {
            // No lever message on this car: keep the stock carState fields.
            return;
        }
        let valid =
            exclusive && self.driver_direction.is_some() && fresh(self.driver_stamp, now, 0.35);
        cs.set_turn_signal_driver_valid(valid);
        cs.set_turn_signal_driver_direction(if valid {
            self.driver_direction.unwrap_or(0)
        } else {
            0
        });
        if self.stalk_address == super::spas::ALT_STALK && valid {
            // carrot 9f212fae5: the Carnival lever is the only lever source.
            cs.set_blinker_lever(if self.driver_tap != 0 {
                1
            } else if self.driver_direction.is_some_and(|d| d != 0) {
                2
            } else {
                0
            });
        }
        cs.set_left_blinker_stalk_count(self.driver_counts[0]);
        cs.set_right_blinker_stalk_count(self.driver_counts[1]);
    }

    /// carrot `update`: the shared lease and a fresh stock contract.
    pub fn update(&mut self, valid: bool, now: f64) -> bool {
        let enabled = self.enabled() && valid;
        if !enabled || now >= self.next_update {
            self.owner.acquire(enabled, now);
            self.next_update = now + 0.05;
        }
        if !enabled || !self.owner.held {
            self.contract = Session::new(self.bus.ecan);
            self.contract_admitted = false;
        }
        // Ten advancing CRC-valid stock frames before a new request. During
        // an admitted session the ECU may go quiet; the independent lever
        // message must stay fresh throughout.
        // No stock sender: nothing to collide with as long as none appears.
        let stock_ready = if self.no_stock {
            !fresh(self.stock_at, now, NO_STOCK_QUIET)
        } else {
            self.contract.stock_ready(now)
        };
        if self.request_id.is_none() || (self.no_stock && !stock_ready) {
            self.contract_admitted = stock_ready;
        }
        let driver_active = self.driver_direction.is_some_and(|d| d != 0)
            || fresh(self.driver_pressed_at, now, 0.2);
        // Without a lever message there is nothing to verify; the driver's
        // lever and hazard show up as lamps, which `request` and `feedback`
        // treat as an override.
        let driver_valid = self.no_lever
            || (self.driver_direction.is_some() && fresh(self.driver_stamp, now, 0.35));
        self.output_ready =
            enabled && self.owner.held && self.contract_admitted && driver_valid && !driver_active;
        self.output_ready
    }

    /// carrot `request`: the policy worker's fresh hold or tap as a SPAS
    /// direction (3 left, 4 right) while healthy.
    #[allow(clippy::too_many_arguments)]
    pub fn request(
        &mut self,
        cs: car_state::Reader<'_>,
        now: f64,
        initialized: bool,
        subs: &Subscribers,
        settings: &Params,
        lane: LaneState,
        lateral_active: bool,
    ) -> Result<u8, Error> {
        let enabled = self.enabled();
        // My branch never configures KickOutput: no policy worker runs behind
        // the lever Kick (kick_pulse asks for the lamp), so none of its
        // journal writes do either, such as the TBT low-speed right-lamp mask.
        // The pin-only no-lever / no-stock Kicks keep theirs.
        if !enabled || !self.no_lever {
            self.worker = None;
            self.record = None;
        } else if initialized && self.worker.is_none() {
            self.worker = Some(Worker::new(Mode::Kick, String::new(), false, false));
        }
        if let Some(worker) = &mut self.worker {
            // A failed cycle publishes no intent rather than a stale one.
            if worker
                .update(now, cs, true, subs, settings, &self.feedback)
                .is_err()
            {
                worker.record = None;
            }
            self.record.clone_from(&worker.record);
        }
        let gear = cs
            .get_gear_shifter()
            .unwrap_or(car_state::GearShifter::Unknown);
        let (left, right) = (cs.get_left_blinker(), cs.get_right_blinker());
        // Parked test: P, standing, not engaged. Panda's Kick checks look at
        // the SPAS content only, so this is the driving path with the gear
        // gate opened for 3 s; nothing can change lanes at a standstill.
        let parked = gear == car_state::GearShifter::Park
            && cs.get_v_ego() == 0.
            && cs.get_standstill()
            && cs.get_can_valid()
            && initialized
            && !cs.get_cruise_state().map_or(true, |c| c.get_enabled());
        if let Some(direction) = self.park_test(enabled, parked, (left, right), now, settings) {
            return Ok(direction);
        }
        self.ready = enabled
            && self.output_ready
            && initialized
            && cs.get_can_valid()
            && gear == car_state::GearShifter::Drive
            && cs.get_blinker_lever() == 0
            && !(left && right);
        let record = self.record.as_ref();
        let healthy = self.ready && record.is_some_and(|r| fresh(r.stamp, now, 0.2) && r.ok);
        let hold = record.and_then(|r| r.hold.as_ref());
        // (id, side, time) of the hold, else of a recent tap.
        // Only validated explicit Bluetooth taps carry a device.
        let tap_device = hold.is_none().then(|| {
            record.and_then(|r| {
                let start = r.events.len().saturating_sub(4);
                r.events[start..]
                    .iter()
                    .rev()
                    .find(|e| fresh(e.time, now, 0.4))
                    .and_then(|e| e.device.clone())
            })
        });
        let devices: &[String] = record.map_or(&[], |r| r.devices.as_slice());
        let candidate = hold
            .map(|h| (h.id.clone(), h.direction, h.time))
            .or_else(|| {
                record.and_then(|r| {
                    let start = r.events.len().saturating_sub(4);
                    r.events[start..]
                        .iter()
                        .rev()
                        .find(|e| fresh(e.time, now, 0.4))
                        .map(|e| (e.id.clone(), e.direction, e.time))
                })
            });
        let valid_request = candidate
            .as_ref()
            .filter(|(id, _, _)| !id.is_empty() && id.len() <= 100);
        if let Some(current) = self.request_id.clone() {
            let continuing = if self.tapping {
                now < self.tap_until
            } else {
                valid_request.is_some_and(|(id, side, _)| {
                    *id == current && side_code(*side) == self.request_side
                })
            };
            let continuing = match &mut self.bluetooth_tap {
                // carrot 5ab1b474d: an explicit remote tap keeps its lamp through
                // three flashes or the lane change it admitted.
                Some(tap) => {
                    healthy
                        && hold.is_none()
                        && devices.contains(&tap.device)
                        && tap.update(now, cs, lane, lateral_active)
                }
                None => continuing,
            };
            let opposite = if self.request_side == 3 { right } else { left };
            let ended = !healthy || !continuing || opposite || now - self.request_started >= 300.;
            if let Some((id, _)) = self.bluetooth_lane.clone() {
                if ended || !self.bluetooth_lane_live(now) {
                    // Fails closed within 200 ms without renewal; the mask stays.
                    revoke_lane_request("bluetooth_lane_request", &id);
                    self.bluetooth_lane = None;
                }
            }
            if let Some(tbt) = self.tbt_lane_id.clone() {
                if ended || record.and_then(|r| r.tbt_lane_request.as_deref()) != Some(tbt.as_str())
                {
                    // Keep remaining flashes isolated after cancellation or
                    // handover: only the short permission goes, never its mask.
                    revoke_lane_request("tbt_lane_request", &tbt);
                    self.tbt_lane_id = None;
                }
            }
            if ended {
                self.bluetooth_tap = None;
                self.request_id = None;
                self.request_side = 0;
                self.accepted_id = None;
            }
        }
        if let Some((id, side, time)) = valid_request {
            if !self.seen.contains(id) {
                // Consume rejected or expired requests too: recovery needs a
                // new policy edge.
                if self.seen.len() == 256 {
                    self.seen.pop_front();
                }
                self.seen.push_back(id.clone());
                if healthy
                    && self.request_id.is_none()
                    && fresh(*time, now, 0.4)
                    && !(left || right)
                {
                    self.request_id = Some(id.clone());
                    self.request_side = side_code(*side);
                    self.tbt_lane_id = (self.request_side == 4
                        && hold.is_some_and(|h| h.source == "lane")
                        && record.and_then(|r| r.tbt_lane_request.as_deref()) == Some(id.as_str()))
                    .then(|| id.clone());
                    self.request_started = now;
                    self.tap_until = now + 1.6;
                    self.first_sent = None;
                    self.tapping = hold.is_none();
                    // Autonomous observations and low-speed held turns stay
                    // lamp-only (carrot 40d6e529a).
                    if let Some(device) = tap_device.clone().flatten() {
                        if self.tapping && devices.contains(&device) {
                            self.bluetooth_lane = Some((id.clone(), device.clone()));
                            let direction = self.request_side - 2;
                            self.bluetooth_tap =
                                Some(BluetoothTap::new(now, direction, device, lane));
                        }
                    }
                }
            }
        }
        self.direction = if healthy { self.request_side } else { 0 };
        Ok(self.direction)
    }

    /// `CanfdBlinkerKickTest`: start on the setting's edge when parked and
    /// ready, run 3 s, stop on leaving that or hazards. `Some(direction)`
    /// while the test owns this cycle.
    fn park_test(
        &mut self,
        enabled: bool,
        parked: bool,
        (left, right): (bool, bool),
        now: f64,
        settings: &Params,
    ) -> Option<u8> {
        if !matches!(self.test_setting, 1 | 2) {
            self.test_armed = true;
        } else if self.test_armed {
            self.test_armed = false;
            if enabled && self.output_ready && parked && !(left || right) && !self.testing() {
                self.test_serial += 1;
                self.request_id = Some(format!("kick-park-test:{}", self.test_serial));
                self.request_side = if self.test_setting == 1 { 3 } else { 4 };
                self.request_started = now;
                self.tapping = false;
                self.first_sent = None;
                self.accepted_id = None;
                self.test_until = now + TEST_LENGTH;
                self.test_status = "test_running";
            } else {
                self.end_test("test_refused", settings);
            }
        }
        if !self.testing() {
            return None;
        }
        if now >= self.test_until {
            self.end_test("test_done", settings);
        } else if !(enabled && self.output_ready && parked) || (left && right) {
            self.end_test("test_stopped", settings);
        } else {
            self.ready = true;
            self.direction = self.request_side;
        }
        Some(self.direction)
    }

    /// carcontroller `aprk_blinkers`, every 10 ms on a CAN-FD car.
    pub fn aprk_blinkers(
        &mut self,
        writer: &mut CanWriter,
        cs: car_state::Reader<'_>,
        frame: u32,
    ) -> Result<Vec<Frame>, Error> {
        let mut out = Vec::new();
        let direction = self.direction;
        let opposite = if direction == 3 {
            cs.get_right_blinker()
        } else {
            cs.get_left_blinker()
        };
        let drive = cs
            .get_gear_shifter()
            .unwrap_or(car_state::GearShifter::Unknown)
            == car_state::GearShifter::Drive;
        // A remote press blinks in any gear and next to the other lamp.
        let remote = self.pulse.remote_pulse && !self.testing();
        // joongyu01/carrot-wip-dev never configures KickOutput (its
        // CANFD_BLINKER_KICK is 0): `kick = blinker_control and drive and
        // pulse and not opposite` waits for no lease, stock contract or lever
        // freshness. The pin-only no-lever / no-stock Kicks keep that gate.
        let want = self.enabled()
            && (self.output_ready || !self.no_lever)
            && matches!(direction, 3 | 4)
            && (remote || ((drive || self.testing()) && !opposite));
        let uds = |data: [u8; 8], buses: &[u8]| {
            buses
                .iter()
                .map(|bus| Frame {
                    address: spas::APRK,
                    data: data.to_vec(),
                    bus: *bus,
                })
                .collect::<Vec<_>>()
        };
        if self.request_id != self.aprk_request_id {
            // A fresh policy request gets one handshake, including after an
            // earlier failure; a continuing one never retries the ECU.
            out.extend(uds(spas::DEFAULT, &self.aprk_buses));
            self.aprk = Aprk::Idle;
            self.aprk_buses.clear();
            self.aprk_request_id.clone_from(&self.request_id);
        }
        if self.no_stock {
            // SPAS2 only, direct at 50 Hz, in 0.45 s bursts with 0.1 s gaps,
            // then the zero tail under the same rule. The ESC raises TCS
            // ACCEnable ("check forward safety", accFaulted) after ~0.5 s
            // of continuous SPAS2 (Niro HEV 12-01, every session; Sorento
            // 11-19/20, cleared by the same bursts, joongyu01 67c78a653).
            self.aprk_buses.clear();
            if want {
                self.aprk = Aprk::Active;
                self.aprk_acked = false;
                self.tail_left = NO_STOCK_TAIL_FRAMES;
                out.extend(self.burst_spas2(writer, frame, direction)?);
            } else if self.tail_left > 0 {
                let sent = self.burst_spas2(writer, frame, 0)?;
                if !sent.is_empty() {
                    self.tail_left -= 1;
                }
                out.extend(sent);
                if self.tail_left == 0 {
                    self.aprk = Aprk::Idle;
                }
            } else {
                self.aprk = Aprk::Idle;
            }
            return Ok(out);
        }
        let side = if want { direction } else { 0 };
        let now = self.can_at;
        // carrot bf11c1388 keeps an unanswered probe for 60 s while KickOutput
        // is ready. My branch never configures KickOutput: kick_output_ready
        // stays False, so this clears it on every call and every kick asks
        // 10 03 again.
        self.aprk_no_reply_at = 0.;
        let give_back = |kick: &mut Self, mut out: Vec<Frame>| {
            out.extend(uds(spas::DEFAULT, &kick.aprk_buses));
            kick.aprk = if want { Aprk::Failed } else { Aprk::Idle };
            kick.aprk_buses.clear();
            out
        };
        match self.aprk {
            _ if !want => return Ok(give_back(self, out)),
            _ if self.aprk != Aprk::Idle && self.spas2_only != self.aprk_spas2_only => {
                // The value changed mid-session: end it (10 01 if the ECU was
                // silenced) and start over next frame, so one run is never
                // half one value and half another.
                out.extend(uds(spas::DEFAULT, &self.aprk_buses));
                self.aprk = Aprk::Idle;
                self.aprk_buses.clear();
            }
            Aprk::Idle if matches!(self.spas2_only, 1 | 3 | 4) => {
                // No handshake: the ECU stays on, so no tester present and no
                // 10 01 restore; not acknowledged, so a stock frame never
                // ends it. A burst session still owes the last burst its gap.
                self.aprk = Aprk::Active;
                self.aprk_frame = match (burst_on(self.spas2_only), self.spas2_sent) {
                    (Some(_), Some(sent)) => frame.max(sent + SPAS2_BURST_OFF + 1),
                    _ => frame,
                };
                self.aprk_at = now;
                self.aprk_acked = false;
                self.aprk_spas2_only = self.spas2_only;
            }
            Aprk::Idle if self.aprk_no_reply_at > 0. || self.never_answers() => {
                // Follow the stock stream without another UDS session; fresh
                // policy admission and every cancellation guard remain.
                self.aprk = Aprk::Active;
                self.aprk_frame = frame;
                self.aprk_at = now;
                self.aprk_acked = false;
                self.aprk_spas2_only = self.spas2_only;
            }
            Aprk::Idle => {
                self.aprk_spas2_only = self.spas2_only;
                self.aprk_refused = false;
                self.aprk_buses = vec![self.bus.ecan, self.bus.acan];
                out.extend(uds(spas::EXTENDED, &self.aprk_buses));
                self.aprk = Aprk::Ask;
                self.aprk_frame = frame;
                self.aprk_at = now;
            }
            Aprk::Ask => {
                if self.ack_at >= self.aprk_at && self.ack_at > 0. {
                    self.aprk_no_reply_at = 0.;
                    out.extend(uds(APRK_COM_DISABLE, &self.aprk_buses));
                    self.aprk = Aprk::WaitQuiet;
                    self.aprk_frame = frame;
                } else if frame.wrapping_sub(self.aprk_frame) >= APRK_REPLY_FRAMES {
                    if self.kick_mode == 0 {
                        // Mode 0 lights only after an acknowledgement.
                        return Ok(give_back(self, out));
                    }
                    // No answer (IONIQ 5 PE: 0 of ~180): the stock stream
                    // stays on the bus and panda sends each of our frames
                    // right behind the stock one, so the same id never
                    // starts twice at once.
                    self.aprk = Aprk::Active;
                    self.aprk_frame = frame;
                    self.aprk_at = now;
                    self.aprk_acked = false;
                    self.restart_pulse(frame);
                    if (0. ..APRK_QUIET).contains(&(now - self.stock_at)) {
                        self.aprk_no_reply_at = now;
                    }
                }
            }
            Aprk::WaitQuiet => {
                if frame.wrapping_sub(self.aprk_frame) >= 10 && now - self.stock_at >= APRK_QUIET {
                    self.aprk = Aprk::Active;
                    self.aprk_frame = frame;
                    self.aprk_at = now;
                    self.aprk_acked = true;
                    self.restart_pulse(frame);
                } else if frame.wrapping_sub(self.aprk_frame) >= APRK_REPLY_FRAMES {
                    if self.kick_mode == 0 {
                        // Mode 0 lights only behind a silenced ECU.
                        return Ok(give_back(self, out));
                    }
                    // The ECU took the session but its stock SPAS kept coming
                    // for 0.4 s (EV6 HDA2: 7F 28 22 to 28 83 01; my branch
                    // waits the window out rather than acting on the 7F).
                    // Hand the session back and send behind the stock frames,
                    // as when it never answers.
                    out.extend(uds(spas::DEFAULT, &self.aprk_buses));
                    self.aprk_buses.clear();
                    self.aprk = Aprk::Active;
                    self.aprk_frame = frame;
                    self.aprk_at = now;
                    self.aprk_acked = false;
                    // SPAS2 only from here: our SPAS1 next to the ECU's live
                    // one is untested on such a car.
                    self.aprk_refused = true;
                    self.restart_pulse(frame);
                }
            }
            Aprk::Active => {
                if self.aprk_acked && self.stock_at > self.aprk_at {
                    // The ECU came back: stop before our frames collide.
                    return Ok(give_back(self, out));
                }
                if frame.is_multiple_of(100) {
                    out.extend(uds(spas::PRESENT, &self.aprk_buses));
                }
                if !self.aprk_acked && self.kick_mode == 2 && !frame.is_multiple_of(4) {
                    // Direct 25 Hz next to the ECU's own stream: a quarter of
                    // the frames, a quarter of the collision chances.
                    return Ok(out);
                }
                if let Some(on) = burst_on(self.spas2_only) {
                    // Burst gap: the ESC never sees 0.5 s of our SPAS2 in a
                    // row. Negative while a restarted session waits it out.
                    let run = i64::from(frame) - i64::from(self.aprk_frame);
                    if run < 0 || run % i64::from(on + SPAS2_BURST_OFF) >= i64::from(on) {
                        return Ok(out);
                    }
                }
                // Every frame (100 Hz), twice APRK's 50 Hz.
                let spas1 = self.spas2_only == 0 && !self.aprk_refused;
                // The GV80 gets its own SPAS2 back with the request in it.
                let stock = self.gv80.then_some(&self.spas2_stock);
                out.extend(
                    canfd_maintenance::spas(writer, self.bus, [side == 3, side == 4])?
                        .into_iter()
                        .filter(|f| spas1 || f.address == 0x16a)
                        .map(|f| spas2_echo::echo(f, stock)),
                );
                self.spas2_sent = Some(frame);
            }
            Aprk::Failed => {}
        }
        Ok(out)
    }

    /// One SPAS2 (BLINKER_CONTROL `direction`: 0, 3 or 4) at 50 Hz inside
    /// the burst rule; nothing while a run is spent and its gap not over.
    fn burst_spas2(
        &mut self,
        writer: &mut CanWriter,
        frame: u32,
        direction: u8,
    ) -> Result<Vec<Frame>, Error> {
        let since_last = self
            .last_spas2
            .map_or(u32::MAX, |last| frame.wrapping_sub(last));
        if since_last >= BURST_OFF_CALLS {
            self.burst_start = frame; // the gap reset the ESC timer: new run
        }
        if frame.wrapping_sub(self.burst_start) >= BURST_ON_CALLS
            || !frame.wrapping_sub(self.burst_start).is_multiple_of(2)
        {
            return Ok(Vec::new());
        }
        self.last_spas2 = Some(frame);
        Ok(canfd_maintenance::spas(writer, self.bus, [direction == 3, direction == 4])?
            .into_iter()
            .filter(|f| f.address == 0x16a)
            .collect())
    }

    /// Whether the APRK path still has to run (or give the ECU back).
    pub fn aprk_running(&self) -> bool {
        // carrot 77dd33357: a switched-off kick still invalidates its probe memory.
        self.enabled()
            || self.aprk != Aprk::Idle
            || self.tail_left > 0
            || self.aprk_no_reply_at > 0.
    }

    /// carrot `isolate`: SPAS frames go out only after modeld acknowledged
    /// the lamp ownership, so the lamp feedback is never taken as the driver.
    pub fn isolate(
        &mut self,
        frames: Vec<Frame>,
        isolation_mask: Option<u8>,
        now: f64,
    ) -> Vec<Frame> {
        if !self.configured || self.testing() || self.pulse.remote_pulse || !self.no_lever {
            // The parked test needs no lamp isolation: nothing can change
            // lanes at a standstill in P. A remote press is the driver's own
            // request: as on my branch its lamp reads back like a lever tap.
            // So does every kick of the lever Kick: my branch never configures
            // KickOutput, so its frames go out at once; drivingd takes a lamp
            // on these cars as the driver's only with the verified lever
            // (`kick_uses_stalk`), however long kick_pulse holds it. The
            // pin-only no-lever / no-stock Kicks keep the journal and the
            // wait for modeld's mask.
            return frames;
        }
        let directions: Vec<u8> = frames
            .iter()
            .filter(|f| f.address == 0x16a && f.data.len() == 32)
            .map(|f| f.data[16] >> 5)
            .collect();
        let direction = if directions.contains(&3) {
            1
        } else if directions.contains(&4) {
            2
        } else {
            0
        };
        if direction == 0 {
            return frames;
        }
        if self.owner.held {
            let renew = direction != self.journal_direction || now - self.last_journal >= 0.1;
            let mut journal = json!({"time": now, "direction": direction});
            if renew && direction == 2 {
                if let Some(id) = self.tbt_lane_permission(now) {
                    // Never repurpose another indication's mask; our own
                    // acknowledgement may renew the same request.
                    if isolation_mask == Some(0)
                        || (isolation_mask.is_some()
                            && lane_request(&ownership_journal(), now).as_deref()
                                == Some(id.as_str()))
                    {
                        journal["tbt_lane_request"] = json!(id);
                    }
                }
            }
            if renew && self.bluetooth_lane_live(now) && direction + 2 == self.request_side {
                if let Some((id, _)) = &self.bluetooth_lane {
                    journal["bluetooth_lane_request"] = json!(id);
                }
            }
            if renew && record_ownership(now, &journal).is_ok() {
                self.journal_direction = direction;
                self.last_journal = now;
            }
            if isolation_mask.is_some_and(|mask| mask & direction != 0) {
                return frames;
            }
        }
        frames
            .into_iter()
            .filter(|f| f.address != 0x165 && f.address != 0x16a)
            .collect()
    }

    /// carrot 40d6e529a `bluetooth_lane_live`: the remote tap's short lane
    /// permission still holds.
    fn bluetooth_lane_live(&self, now: f64) -> bool {
        let (Some((id, device)), Some(tap), Some(record)) =
            (&self.bluetooth_lane, &self.bluetooth_tap, &self.record)
        else {
            return false;
        };
        self.ready
            && self.tapping
            && tap.permission(now)
            && self.request_id.as_ref() == Some(id)
            && record.devices.contains(device)
            && record.hold.is_none()
            && record.ok
            && fresh(record.stamp, now, 0.2)
    }

    /// carrot bd6e53745: the TBT request id this right lamp may carry as a
    /// lane-change permission, when every binding still holds.
    fn tbt_lane_permission(&self, now: f64) -> Option<String> {
        let id = self.tbt_lane_id.as_ref()?;
        let record = self.record.as_ref()?;
        let hold = record.hold.as_ref()?;
        (self.ready
            && self.request_id.as_ref() == Some(id)
            && record.tbt_lane_request.as_ref() == Some(id)
            && &hold.id == id
            && hold.source == "lane"
            && hold.direction == Side::Right
            && record.ok
            && fresh(record.stamp, now, 0.2))
        .then(|| id.clone())
    }

    /// carrot `feedback`: acknowledge submitted SPAS frames to the worker.
    pub fn feedback(&mut self, cs: car_state::Reader<'_>, now: f64, frames: &[Frame]) {
        let sent = self.request_id.is_some()
            && frames.iter().any(|f| {
                f.address == 0x16a
                    && f.data.len() == 32
                    && (f.data[16] >> 5) & 7 == self.request_side
            });
        if sent {
            // carrot 5ab1b474d: only the first frame starts the tap window; a
            // recovered acknowledgement must not extend it.
            if self.first_sent.is_none() {
                self.first_sent = Some(now);
                if self.tapping {
                    self.tap_until = now + 1.;
                }
            }
            if let Some(tap) = &mut self.bluetooth_tap {
                tap.sent(now);
            }
            self.accepted_id.clone_from(&self.request_id);
            self.last_sent = now;
        } else if !fresh(self.last_sent, now, 0.2) {
            self.accepted_id = None;
        }
        if self.worker.is_some() && now >= self.feedback_at {
            let driver = cs.get_blinker_lever() != 0
                || self.driver_direction.is_some_and(|d| d != 0)
                || now - self.driver_pressed_at < 0.2
                || (self.no_lever && cs.get_left_blinker() && cs.get_right_blinker());
            let accepted = if self.ready {
                self.accepted_id.clone()
            } else {
                None
            };
            self.feedback = Feedback {
                stamp: now,
                state: if driver {
                    "driver_override"
                } else if self.ready {
                    "ready"
                } else {
                    "waiting"
                },
                available: self.ready,
                first_sent: if accepted.is_some() {
                    self.first_sent
                } else {
                    None
                },
                accepted_id: accepted,
                lamps: None,
            };
            self.feedback_at = now + 0.05;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bus() -> CanBus {
        CanBus::with_offset(0, false, 1)
    }

    #[test]
    fn repeated_one_touch_does_not_queue_a_lane_but_a_real_second_press_counts() {
        let mut kick = Kick::new(true, bus());
        let dir = std::env::temp_dir().join(format!("kick-repeat-{}", std::process::id()));
        kick.owner = Owner::with_directory("CANFD Kick", dir.clone());
        kick.onroad = true;
        kick.kick_setting = true;
        let sample = |tap: bool, counter: u8| {
            let mut data = vec![0; 8];
            data[1] = counter << 4;
            if tap {
                data[3] = 0x40;
                data[4] = 0x10;
            }
            data[0] = super::super::spas_signals::lever_crc(&data[1..]);
            Frame {
                address: spas::CLASSIC_STALK,
                data,
                bus: 0,
            }
        };
        let mut read = |ms: u64, frames| {
            let mono_time = ms * 1_000_000;
            let now = mono_time as f64 * 1e-9;
            assert!(kick.owner.acquire(true, now));
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            kick.observe(&[Packet { mono_time, frames }], cs.reborrow(), now);
            let cs = cs.reborrow_as_reader();
            (
                cs.get_left_blinker_stalk_count(),
                cs.get_turn_signal_driver_direction(),
            )
        };
        assert_eq!(read(1000, vec![sample(false, 5)]), (0, 0));
        assert_eq!(read(1010, vec![sample(true, 6)]), (1, 1));
        assert_eq!(read(1210, vec![sample(false, 5), sample(true, 6)]), (1, 1));
        assert_eq!(read(1250, vec![sample(false, 7)]), (1, 0));
        assert_eq!(read(1300, vec![sample(true, 8)]), (2, 1));
        assert_eq!(read(1340, vec![sample(false, 9)]), (2, 0));
        assert_eq!(read(1450, vec![sample(true, 8)]), (3, 1));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn isolate_drops_spas_until_the_mask_acknowledges() {
        let mut kick = Kick::new(true, bus());
        let frame = spas::frame(0x16a, 1, Some(spas::Direction::Left), 0);
        // My branch's lever Kick: no journal, no wait for the mask.
        assert_eq!(kick.isolate(vec![frame.clone()], Some(0), 10.).len(), 1);
        // The pin-only no-lever Kick still isolates.
        kick.no_lever = true;
        let other = Frame {
            address: 0x50,
            data: vec![0; 8],
            bus: 0,
        };
        let out = kick.isolate(vec![frame.clone(), other], Some(1), 10.);
        let addresses: Vec<u32> = out.iter().map(|f| f.address).collect();
        assert_eq!(addresses, vec![0x50], "no lease: never isolated");
        let unconfigured = Kick::new(false, bus()).isolate(vec![frame.clone()], None, 10.);
        assert_eq!(unconfigured.len(), 1);
    }

    #[test]
    fn a_new_request_waits_for_the_stock_contract_and_a_neutral_lever() {
        let mut kick = Kick::new(true, bus());
        let dir = std::env::temp_dir().join(format!("kick-owner-{}", std::process::id()));
        kick.owner = Owner::with_directory("CANFD Kick", dir.clone());
        kick.kick_setting = true;
        kick.onroad = true;
        // No lease, no contract and no lever: never ready.
        assert!(!kick.update(true, 10.));
        kick.driver_direction = Some(1);
        kick.driver_stamp = 10.;
        assert!(!kick.update(true, 10.01), "lever held");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// Stock SPAS1/SPAS2 at 50 Hz with advancing counters, as panda and the
    /// contract want them.
    fn stock(counter: u8, now: f64) -> Packet {
        Packet {
            mono_time: (now * 1e9) as u64,
            frames: vec![
                spas::frame(0x165, counter, None, 0),
                spas::frame(0x16a, counter, None, 0),
            ],
        }
    }

    fn drive(no_lever: bool) -> (Kick, bool) {
        let mut kick = Kick::new(true, bus());
        let dir = std::env::temp_dir().join(format!(
            "kick-nolever-{}-{no_lever}",
            std::process::id()
        ));
        kick.owner = Owner::with_directory("CANFD Kick", dir.clone());
        kick.kick_setting = true;
        kick.onroad = true;
        kick.no_lever = no_lever;
        let mut lever_field = true;
        let mut now = 10.;
        kick.update(true, now);
        for i in 0..15u8 {
            now += 0.02;
            let mut message = capnp::message::Builder::new_default();
            let mut cs = message.init_root::<car_state::Builder<'_>>();
            cs.set_can_valid(true);
            cs.set_turn_signal_driver_valid(true);
            kick.observe(&[stock(i, now)], cs.reborrow(), now);
            lever_field = cs.reborrow_as_reader().get_turn_signal_driver_valid();
            kick.update(true, now);
        }
        std::fs::remove_dir_all(&dir).ok();
        (kick, lever_field)
    }

    #[test]
    fn without_a_lever_the_stock_contract_alone_makes_it_ready() {
        let (kick, field) = drive(true);
        assert!(kick.output_ready, "no-lever Kick ready on the stock SPAS contract");
        assert!(field, "carState lever fields left as the car reported them");
        let (kick, field) = drive(false);
        assert!(!kick.output_ready, "the verified-lever Kick still needs 0x3C1");
        assert!(!field, "and owns the lever fields");
    }

    fn tester() -> (Kick, tempfile::TempDir, Params) {
        let temp = tempfile::tempdir().unwrap();
        let settings = Params::open(temp.path(), "d").unwrap();
        let mut kick = Kick::new(true, bus());
        kick.kick_setting = true;
        kick.onroad = true;
        kick.output_ready = true;
        (kick, temp, settings)
    }

    fn set(kick: &mut Kick, settings: &Params, value: i32) {
        settings.put(TEST_KEY, value.to_string().as_bytes()).unwrap();
        kick.test_setting = value;
    }

    #[test]
    fn park_test_runs_three_seconds_on_the_edge_then_clears() {
        let (mut kick, _t, settings) = tester();
        assert_eq!(kick.park_test(true, true, (false, false), 10., &settings), None);
        set(&mut kick, &settings, 2);
        assert_eq!(kick.park_test(true, true, (false, false), 10., &settings), Some(4));
        assert_eq!(kick.test_status, "test_running");
        assert!(kick.request_id.is_some());
        assert_eq!(kick.park_test(true, true, (false, true), 11.5, &settings), Some(4), "own lamp is fine");
        assert_eq!(kick.park_test(true, true, (false, false), 13.0, &settings), Some(0));
        assert_eq!(kick.test_status, "test_done");
        assert!(kick.request_id.is_none());
        assert_eq!(settings.get(TEST_KEY).unwrap().unwrap(), b"0");
        // the setting still reads 2 until refresh: no second run without a new edge
        assert_eq!(kick.park_test(true, true, (false, false), 13.1, &settings), None);
        set(&mut kick, &settings, 0);
        assert_eq!(kick.park_test(true, true, (false, false), 13.2, &settings), None);
        set(&mut kick, &settings, 1);
        assert_eq!(kick.park_test(true, true, (false, false), 13.3, &settings), Some(3));
    }

    #[test]
    fn park_test_refuses_or_stops_outside_the_parked_ready_state() {
        for (enabled, ready, parked, lamps) in [
            (false, true, true, (false, false)),
            (true, false, true, (false, false)),
            (true, true, false, (false, false)),
            (true, true, true, (true, false)),
        ] {
            let (mut kick, _t, settings) = tester();
            kick.output_ready = ready;
            set(&mut kick, &settings, 1);
            assert_eq!(kick.park_test(enabled, parked, lamps, 10., &settings), None);
            assert_eq!(kick.test_status, "test_refused");
            assert_eq!(settings.get(TEST_KEY).unwrap().unwrap(), b"0");
        }
        for stop in ["gear", "hazard", "ready"] {
            let (mut kick, _t, settings) = tester();
            set(&mut kick, &settings, 1);
            assert_eq!(kick.park_test(true, true, (false, false), 10., &settings), Some(3));
            let (parked, lamps) = match stop {
                "gear" => (false, (true, false)),
                "hazard" => (true, (true, true)),
                _ => {
                    kick.output_ready = false;
                    (true, (true, false))
                }
            };
            assert_eq!(kick.park_test(true, parked, lamps, 10.5, &settings), Some(0), "{stop}");
            assert_eq!(kick.test_status, "test_stopped");
        }
    }

    #[test]
    fn park_test_frames_skip_the_isolation_wait() {
        let (mut kick, _t, settings) = tester();
        set(&mut kick, &settings, 1);
        kick.park_test(true, true, (false, false), 10., &settings);
        let frame = spas::frame(0x16a, 1, Some(spas::Direction::Left), 0);
        assert_eq!(kick.isolate(vec![frame], None, 10.1).len(), 1);
    }

    #[test]
    fn the_lever_kick_runs_no_policy_worker() {
        // My branch never configures KickOutput: no worker, so none of its
        // journal writes (the TBT low-speed right mask) behind the lamp.
        let (mut kick, _t, settings) = tester();
        let subs = Subscribers::new(&crate::core::SERVICES, Default::default()).unwrap();
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let lane = LaneState::UNKNOWN;
        let direction = kick
            .request(cs, 10., true, &subs, &settings, lane, false)
            .unwrap();
        assert!(kick.worker.is_none() && kick.record.is_none());
        assert_eq!(direction, 0);
    }

    fn waiting_after_a_refused_quiet(mode: i32) -> (Kick, CanWriter) {
        let writer = CanWriter::new(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
        )
        .unwrap();
        let mut kick = Kick::new(true, bus());
        kick.kick_setting = true;
        kick.onroad = true;
        kick.output_ready = true;
        kick.kick_mode = mode;
        kick.direction = 3;
        kick.request_id = Some("lane".into());
        kick.aprk_request_id = Some("lane".into());
        kick.aprk = Aprk::WaitQuiet;
        kick.aprk_buses = vec![0, 1];
        kick.aprk_frame = 0;
        kick.aprk_at = 1.0;
        // EV6 HDA2 12-01: 50 03 to the session, 7F 28 22 to the quiet
        // request, the stock SPAS stream never stops.
        kick.ack_at = 1.01;
        kick.stock_at = 1.05;
        kick.can_at = 1.05;
        (kick, writer)
    }

    fn drive_cs() -> capnp::message::Builder<capnp::message::HeapAllocator> {
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_gear_shifter(car_state::GearShifter::Drive);
        message
    }

    #[test]
    fn a_refused_quiet_falls_back_to_the_piggyback_in_mode_1() {
        let (mut kick, mut writer) = waiting_after_a_refused_quiet(1);
        let message = drive_cs();
        let cs = message.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        // The 0.4 s window runs out; a 7F 28 does not cut it short.
        let out = kick
            .aprk_blinkers(&mut writer, cs, APRK_REPLY_FRAMES)
            .unwrap();
        assert_eq!(kick.aprk, Aprk::Active);
        assert!(!kick.aprk_acked);
        assert!(kick.aprk_buses.is_empty(), "no tester present keeps it in session");
        let back: Vec<u8> = out
            .iter()
            .filter(|f| f.address == spas::APRK && f.data[..3] == [0x02, 0x10, 0x01])
            .map(|f| f.bus)
            .collect();
        assert_eq!(back, vec![0, 1], "the session is handed back on both buses");
        let out = kick
            .aprk_blinkers(&mut writer, cs, APRK_REPLY_FRAMES + 1)
            .unwrap();
        let spas2: Vec<&Frame> = out.iter().filter(|f| f.address == 0x16a).collect();
        assert_eq!(spas2.len(), 1, "SPAS goes out behind the stock frames");
        assert_eq!(spas2[0].data[16] >> 5, 3, "left");
        assert!(out.iter().all(|f| f.address != spas::APRK));
    }

    #[test]
    fn a_refused_quiet_still_gives_up_in_mode_0() {
        let (mut kick, mut writer) = waiting_after_a_refused_quiet(0);
        let message = drive_cs();
        let cs = message.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        kick.aprk_blinkers(&mut writer, cs, APRK_REPLY_FRAMES)
            .unwrap();
        assert_eq!(kick.aprk, Aprk::Failed);
        assert!(kick
            .aprk_blinkers(&mut writer, cs, APRK_REPLY_FRAMES + 1)
            .unwrap()
            .iter()
            .all(|f| f.address != 0x16a && f.address != 0x165));
    }

    #[test]
    fn an_answered_quiet_still_waits_for_the_stream_to_stop() {
        let (mut kick, mut writer) = waiting_after_a_refused_quiet(1);
        let message = drive_cs();
        let cs = message.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        kick.aprk_blinkers(&mut writer, cs, APRK_REPLY_FRAMES - 1)
            .unwrap();
        assert_eq!(kick.aprk, Aprk::WaitQuiet, "still inside the 0.4 s");
    }

    #[test]
    fn a_7f_28_refusal_waits_out_the_whole_quiet_window() {
        // test_aprk_blinkers: my branch reads no 7F reply, so the quiet window
        // after 28 83 01 always runs its full 0.4 s, and a 7F is no answer to
        // 10 03 either (test_carstate_sees_stock_frames_and_replies_...).
        let (mut kick, mut writer) = waiting_after_a_refused_quiet(1);
        let refusal = Packet {
            mono_time: 1_060_000_000,
            frames: vec![Frame {
                address: spas::RESPONSE,
                data: vec![0x03, 0x7f, 0x28, 0x22, 0, 0, 0, 0],
                bus: 0,
            }],
        };
        let mut message = capnp::message::Builder::new_default();
        kick.observe(
            &[refusal],
            message.init_root::<car_state::Builder<'_>>(),
            1.06,
        );
        assert_eq!(kick.ack_at, 1.01, "a refusal is not an answer");
        let drive = drive_cs();
        let cs = drive.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        for frame in 1..APRK_REPLY_FRAMES {
            kick.aprk_blinkers(&mut writer, cs, frame).unwrap();
            assert_eq!(kick.aprk, Aprk::WaitQuiet, "frame {frame}");
        }
        kick.aprk_blinkers(&mut writer, cs, APRK_REPLY_FRAMES)
            .unwrap();
        assert!(kick.aprk == Aprk::Active && kick.aprk_refused);
    }

    #[test]
    fn every_kick_asks_the_parking_ecu_again() {
        // carrot bf11c1388 would skip the probe of the next kick for 60 s
        // after an unanswered one; my branch asks every time.
        let (mut kick, mut writer) = ready(0);
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        kick.aprk_blinkers(&mut writer, cs, 1 + APRK_REPLY_FRAMES)
            .unwrap();
        assert!(kick.aprk == Aprk::Active && !kick.aprk_acked, "piggyback");
        kick.direction = 0;
        kick.aprk_blinkers(&mut writer, cs, 2 + APRK_REPLY_FRAMES)
            .unwrap();
        assert_eq!(kick.aprk, Aprk::Idle);
        kick.direction = 3;
        let out = kick
            .aprk_blinkers(&mut writer, cs, 3 + APRK_REPLY_FRAMES)
            .unwrap();
        assert_eq!((kick.aprk, sent(&out).2), (Aprk::Ask, 2), "10 03 again");
    }

    #[test]
    fn the_owners_car_is_not_asked_and_its_lamp_does_not_wait() {
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let (mut kick, mut writer) = ready(0);
        kick.line_score = Some(LineScore::default());
        let mut total = (0, 0, 0);
        for frame in 1..=100 {
            let (spas1, spas2, uds) = sent(&kick.aprk_blinkers(&mut writer, cs, frame).unwrap());
            total = (total.0 + spas1, total.1 + spas2, total.2 + uds);
        }
        assert_eq!(total, (99, 99, 0), "from the second call on, no 0x7B1");
        kick.direction = 0;
        assert!(kick.aprk_blinkers(&mut writer, cs, 101).unwrap().is_empty());
        for (mode, spas2_only) in [(0, 0), (1, 2)] {
            let (mut kick, mut writer) = ready(spas2_only);
            kick.line_score = Some(LineScore::default());
            kick.kick_mode = mode;
            let out = kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
            assert_eq!((kick.aprk, sent(&out)), (Aprk::Ask, (0, 0, 2)));
        }
    }

    fn no_stock_kick() -> (Kick, CanWriter) {
        let writer = CanWriter::new(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
        )
        .unwrap();
        let mut kick = Kick::new(true, bus());
        kick.kick_setting = true;
        kick.onroad = true;
        kick.no_lever = true;
        kick.no_stock = true;
        (kick, writer)
    }

    #[test]
    fn no_stock_is_ready_only_while_no_stock_frame_is_seen() {
        let (mut kick, _) = no_stock_kick();
        let dir = std::env::temp_dir().join(format!("kick-nostock-{}", std::process::id()));
        kick.owner = Owner::with_directory("CANFD Kick", dir.clone());
        kick.update(true, 10.);
        assert!(kick.update(true, 10.06), "lease held, no stock sender, no lever check");
        kick.stock_at = 10.07;
        kick.request_id = Some("lane".into());
        assert!(!kick.update(true, 10.12), "a stock frame appeared: stop, even mid-request");
        // the broken request stays down until it ends (request() drops it),
        // then a quiet bus admits the next one
        kick.stock_at = 8.0;
        assert!(!kick.update(true, 10.2), "same request: no restart");
        kick.request_id = None;
        assert!(kick.update(true, 10.3));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn no_stock_sends_directly_at_50_hz_then_a_zero_tail() {
        let (mut kick, mut writer) = no_stock_kick();
        kick.output_ready = true;
        kick.direction = 4;
        kick.request_id = Some("turn".into());
        kick.aprk_request_id = Some("turn".into());
        let message = drive_cs();
        let cs = message.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        let mut sent = Vec::new();
        for frame in 0..10u32 {
            sent.extend(kick.aprk_blinkers(&mut writer, cs, frame).unwrap());
        }
        assert!(sent.iter().all(|f| f.address != spas::APRK), "no parking ECU to ask");
        let right: Vec<&Frame> = sent.iter().filter(|f| f.address == 0x16a).collect();
        assert_eq!(right.len(), 5, "every other 10 ms call");
        assert!(right.iter().all(|f| f.data[16] >> 5 == 4));
        assert_eq!(sent.iter().filter(|f| f.address == 0x165).count(), 0, "SPAS2 only");
        // the request ends: 0.3 s of zero direction, then nothing
        kick.direction = 0;
        kick.request_id = None;
        let mut tail = Vec::new();
        for frame in 10..60u32 {
            tail.extend(kick.aprk_blinkers(&mut writer, cs, frame).unwrap());
        }
        let zero: Vec<&Frame> = tail.iter().filter(|f| f.address == 0x16a).collect();
        assert_eq!(zero.len(), 15, "0.3 s at 50 Hz");
        assert!(zero.iter().all(|f| f.data[16] == 0));
        assert_eq!(kick.aprk, Aprk::Idle);
        assert!(!kick.aprk_running() || kick.enabled());
    }

    /// (first call, last call, frames) of each continuous SPAS2 run.
    fn runs(calls: &[u32]) -> Vec<(u32, u32, usize)> {
        let mut out: Vec<(u32, u32, usize)> = Vec::new();
        for &c in calls {
            match out.last_mut() {
                Some(run) if c - run.1 < BURST_OFF_CALLS => {
                    run.1 = c;
                    run.2 += 1;
                }
                _ => out.push((c, c, 1)),
            }
        }
        out
    }

    #[test]
    fn no_stock_spas2_never_runs_half_a_second() {
        let (mut kick, mut writer) = no_stock_kick();
        kick.output_ready = true;
        kick.direction = 3;
        kick.request_id = Some("park".into());
        kick.aprk_request_id = Some("park".into());
        let message = drive_cs();
        let cs = message.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        let mut calls = Vec::new();
        for frame in 0..300u32 {
            // the request ends at 2.0 s; the zero tail follows the same rule
            if frame == 200 {
                kick.direction = 0;
                kick.request_id = None;
            }
            for f in kick.aprk_blinkers(&mut writer, cs, frame).unwrap() {
                assert_eq!(f.address, 0x16a);
                calls.push(frame);
            }
        }
        let runs = runs(&calls);
        assert!(runs.len() >= 4, "{runs:?}");
        for (a, b, n) in &runs {
            assert!(b - a < 45, "run of {} ms", (b - a) * 10);
            assert!(*n <= 23);
        }
        for w in runs.windows(2) {
            assert!(w[1].0 - w[0].1 >= BURST_OFF_CALLS, "gap {} ms", (w[1].0 - w[0].1) * 10);
        }
        let on = calls.iter().filter(|&&c| c < 200).count();
        assert!(on >= 70, "about 80 % of 2 s at 50 Hz: {on}");
        assert_eq!(calls.iter().filter(|&&c| c >= 200).count(), 15, "0.3 s of zero tail");
        assert_eq!(kick.aprk, Aprk::Idle);
    }

    #[test]
    fn aprk_gives_the_ecu_back_without_a_request() {
        let mut writer = CanWriter::new(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../../opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc"),
        )
        .unwrap();
        let mut kick = Kick::new(true, bus());
        kick.aprk = Aprk::Active;
        kick.aprk_buses = vec![0, 1];
        let mut message = capnp::message::Builder::new_default();
        let cs = message.init_root::<car_state::Builder<'_>>();
        let out = kick
            .aprk_blinkers(&mut writer, cs.into_reader(), 0)
            .unwrap();
        assert_eq!(out.len(), 2, "default session on ECAN and ACAN");
        assert!(out
            .iter()
            .all(|f| f.address == spas::APRK && f.data[..2] == [0x02, 0x10]));
        assert_eq!(kick.aprk, Aprk::Idle);
    }

    // joongyu01/carrot-wip-dev: CanfdBlinkerSpas2Only and the kick_pulse
    // request (tests/test_aprk_blinkers.py).

    /// A left request in D with an idle APRK and a live stock stream.
    fn ready(spas2_only: i32) -> (Kick, CanWriter) {
        let (mut kick, writer) = waiting_after_a_refused_quiet(1);
        kick.aprk = Aprk::Idle;
        kick.aprk_buses.clear();
        kick.ack_at = 0.;
        kick.spas2_only = spas2_only;
        (kick, writer)
    }

    /// (SPAS1, SPAS2, 0x7B1) frames of one call.
    fn sent(out: &[Frame]) -> (usize, usize, usize) {
        let count = |address: u32| out.iter().filter(|f| f.address == address).count();
        (count(0x165), count(0x16a), count(spas::APRK))
    }

    #[test]
    fn spas2_only_1_leaves_the_parking_ecu_on() {
        let (mut kick, mut writer) = ready(1);
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let mut total = (0, 0, 0);
        for frame in 3..40 {
            let (spas1, spas2, uds) = sent(&kick.aprk_blinkers(&mut writer, cs, frame).unwrap());
            total = (total.0 + spas1, total.1 + spas2, total.2 + uds);
        }
        assert_eq!(kick.aprk, Aprk::Active);
        assert!(!kick.aprk_acked && kick.aprk_buses.is_empty());
        assert_eq!((total.0, total.2), (0, 0), "no SPAS1 of ours, no 0x7B1");
        assert_eq!(total.1, 36, "SPAS2 on every frame after the start");
    }

    #[test]
    fn spas2_only_3_and_4_send_spas2_in_bursts() {
        for (value, on) in [(3, 35), (4, 45)] {
            let (mut kick, mut writer) = ready(value);
            let message = drive_cs();
            let cs = message
                .get_root_as_reader::<car_state::Reader<'_>>()
                .unwrap();
            let frames: Vec<u32> = (0..300)
                .filter(|&frame| sent(&kick.aprk_blinkers(&mut writer, cs, frame).unwrap()).1 > 0)
                .collect();
            let mut runs = vec![1_u32];
            for pair in frames.windows(2) {
                if pair[1] == pair[0] + 1 {
                    *runs.last_mut().unwrap() += 1;
                } else {
                    assert!(
                        pair[1] - pair[0] > SPAS2_BURST_OFF,
                        "{value}: gap too short"
                    );
                    runs.push(1);
                }
            }
            // The start frame itself sends nothing, so the first run is one short.
            assert_eq!(runs[0], on - 1, "{value}: {runs:?}");
            assert!(
                runs.len() > 3 && runs[1..runs.len() - 1].iter().all(|&run| run == on),
                "{value}: {runs:?}"
            );
        }
    }

    #[test]
    fn a_restarted_burst_session_still_owes_the_gap() {
        let (mut kick, mut writer) = ready(4);
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let mut last = 0;
        for frame in 0..20 {
            if sent(&kick.aprk_blinkers(&mut writer, cs, frame).unwrap()).1 > 0 {
                last = frame;
            }
        }
        kick.direction = 0; // the request ends...
        kick.aprk_blinkers(&mut writer, cs, 20).unwrap();
        assert_eq!(kick.aprk, Aprk::Idle);
        kick.direction = 3; // ...and comes straight back
        let first = (21..80)
            .find(|&frame| sent(&kick.aprk_blinkers(&mut writer, cs, frame).unwrap()).1 > 0)
            .unwrap();
        assert!(first - last > SPAS2_BURST_OFF, "{last} -> {first}");
    }

    #[test]
    fn spas2_only_2_silences_the_ecu_and_sends_spas2_only() {
        let (mut kick, mut writer) = ready(2);
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let out = kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        assert_eq!(
            (kick.aprk, sent(&out)),
            (Aprk::Ask, (0, 0, 2)),
            "10 03 on both buses"
        );
        kick.ack_at = kick.can_at; // the ECU answers...
        kick.aprk_blinkers(&mut writer, cs, 2).unwrap();
        assert_eq!(kick.aprk, Aprk::WaitQuiet);
        kick.can_at += 0.2; // ...and its stream stops
        kick.aprk_blinkers(&mut writer, cs, 12).unwrap();
        assert!(kick.aprk == Aprk::Active && kick.aprk_acked);
        let out = kick.aprk_blinkers(&mut writer, cs, 13).unwrap();
        assert_eq!(sent(&out), (0, 1, 0));
    }

    #[test]
    fn after_a_refusal_only_spas2_follows_the_stock_stream() {
        let (mut kick, mut writer) = waiting_after_a_refused_quiet(1);
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        kick.aprk_blinkers(&mut writer, cs, APRK_REPLY_FRAMES)
            .unwrap();
        let out = kick
            .aprk_blinkers(&mut writer, cs, APRK_REPLY_FRAMES + 1)
            .unwrap();
        assert_eq!(sent(&out), (0, 1, 0));
    }

    #[test]
    fn an_answering_ecu_that_goes_quiet_still_gets_spas1() {
        let (mut kick, mut writer) = ready(0);
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        kick.ack_at = kick.can_at;
        kick.aprk_blinkers(&mut writer, cs, 2).unwrap();
        kick.can_at += 0.2;
        kick.aprk_blinkers(&mut writer, cs, 12).unwrap();
        let out = kick.aprk_blinkers(&mut writer, cs, 13).unwrap();
        assert_eq!(sent(&out), (1, 1, 0));
    }

    #[test]
    fn a_pulse_waits_for_no_lease_or_stock_contract() {
        // joongyu01 aprk_blinkers: kick_output_ready stays False there. With
        // the stock contract as a gate, the stock stream stopping after
        // 28 83 01 handed an answering ECU's session back before it lit.
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let (mut kick, mut writer) = ready(0);
        kick.output_ready = false;
        kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        kick.ack_at = kick.can_at;
        kick.aprk_blinkers(&mut writer, cs, 2).unwrap();
        kick.can_at += 0.2;
        kick.aprk_blinkers(&mut writer, cs, 12).unwrap();
        let out = kick.aprk_blinkers(&mut writer, cs, 13).unwrap();
        assert_eq!((kick.aprk, sent(&out)), (Aprk::Active, (1, 1, 0)));
        // The pin-only no-lever Kick still needs its output owner.
        let (mut kick, mut writer) = ready(0);
        kick.output_ready = false;
        kick.no_lever = true;
        let out = kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        assert_eq!((kick.aprk, sent(&out)), (Aprk::Idle, (0, 0, 0)));
    }

    #[test]
    fn a_gv80_sends_its_own_spas2_with_the_request() {
        // hyundaicanfd.create_spas_messages `spas2_template`
        // (tests/test_spas_echo.py).
        let checked =
            |data: &[u8]| u16::from_le_bytes([data[0], data[1]]) == spas::checksum(0x16a, data);
        let drive = drive_cs();
        let cs = drive.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        let (mut kick, mut writer) = ready(1);
        kick.gv80 = true;
        let stock = spas2_echo::gv80_stock(9);
        let packet = Packet {
            mono_time: 1_050_000_000,
            frames: vec![stock.clone()],
        };
        let mut message = capnp::message::Builder::new_default();
        kick.observe(
            &[packet],
            message.init_root::<car_state::Builder<'_>>(),
            1.05,
        );
        kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        let out = kick.aprk_blinkers(&mut writer, cs, 2).unwrap();
        let data = &out.iter().find(|f| f.address == 0x16a).unwrap().data;
        assert_eq!(data[3..16], stock.data[3..16]);
        assert_eq!((data[16] >> 5, data[18]), (3, 0x40));
        assert!(checked(data), "checksum redone");
        // Every other car: the zero-filled frame, as before.
        let (mut kick, mut writer) = ready(1);
        kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        let out = kick.aprk_blinkers(&mut writer, cs, 2).unwrap();
        let data = &out.iter().find(|f| f.address == 0x16a).unwrap().data;
        assert!(data[3..16].iter().all(|b| *b == 0));
        assert!(data[16] == 3 << 5 && data[17..].iter().all(|b| *b == 0));
        assert!(checked(data), "the writer's checksum is the SPAS one");
    }

    #[test]
    fn kick_mode_picks_the_send_pattern_without_an_ack() {
        // 2: a quarter of the frames, 3: every frame (panda decides direct
        // or piggyback from the safety flag). 1 as before.
        for (mode, frames) in [(1, 99), (2, 25), (3, 99)] {
            let (mut kick, mut writer) = ready(1);
            kick.kick_mode = mode;
            let message = drive_cs();
            let cs = message
                .get_root_as_reader::<car_state::Reader<'_>>()
                .unwrap();
            let count: usize = (1..=100)
                .map(|frame| sent(&kick.aprk_blinkers(&mut writer, cs, frame).unwrap()).1)
                .sum();
            assert_eq!(count, frames, "mode {mode}");
            assert!(kick.aprk == Aprk::Active && !kick.aprk_acked);
        }
        // An ECU that answered and went quiet is never thinned.
        let (mut kick, mut writer) = ready(0);
        kick.kick_mode = 2;
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        kick.ack_at = kick.can_at;
        kick.aprk_blinkers(&mut writer, cs, 2).unwrap();
        kick.can_at += 0.2;
        kick.aprk_blinkers(&mut writer, cs, 12).unwrap();
        assert!(kick.aprk_acked);
        let count: usize = (13..33)
            .map(|frame| sent(&kick.aprk_blinkers(&mut writer, cs, frame).unwrap()).1)
            .sum();
        assert_eq!(count, 20);
    }

    #[test]
    fn a_spas2_only_change_mid_session_starts_over() {
        let (mut kick, mut writer) = ready(1);
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        kick.aprk_blinkers(&mut writer, cs, 1).unwrap();
        assert_eq!(kick.aprk, Aprk::Active);
        kick.spas2_only = 0;
        let out = kick.aprk_blinkers(&mut writer, cs, 2).unwrap();
        assert_eq!((kick.aprk, sent(&out)), (Aprk::Idle, (0, 0, 0)));
        let out = kick.aprk_blinkers(&mut writer, cs, 3).unwrap();
        assert_eq!(
            (kick.aprk, sent(&out).2),
            (Aprk::Ask, 2),
            "a fresh handshake"
        );
    }

    fn model(
        state: log_capnp::LaneChangeState,
        direction: log_capnp::LaneChangeDirection,
        mask: u8,
    ) -> capnp::message::Builder<capnp::message::HeapAllocator> {
        let mut message = capnp::message::Builder::new_default();
        let mut meta = message
            .init_root::<model_data_v2::Builder<'_>>()
            .init_meta();
        meta.set_lane_change_state(state);
        meta.set_lane_change_direction(direction);
        meta.set_indicator_isolation_mask(mask);
        message
    }

    #[test]
    fn the_pulse_not_the_policy_asks_for_the_lamp() {
        use log_capnp::{LaneChangeDirection as Direction, LaneChangeState as State};
        let (mut kick, _) = ready(0);
        kick.direction = 4; // a policy request for the other side
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let off = model(State::Off, Direction::None, 0);
        let off = off
            .get_root_as_reader::<model_data_v2::Reader<'_>>()
            .unwrap();
        let starting = model(State::LaneChangeStarting, Direction::Left, 1);
        let starting = starting
            .get_root_as_reader::<model_data_v2::Reader<'_>>()
            .unwrap();
        kick.pulse_request(cs, Some(off), 1, 0, 0);
        assert_eq!(
            kick.direction, 0,
            "no pulse: the policy direction is dropped"
        );
        kick.pulse_request(cs, Some(starting), 2, 0, 0);
        assert_eq!(
            kick.direction, 3,
            "a model lane change start with its mask bit"
        );
        // The other side's lamp comes on: the kick may not run, its pulse is cut.
        let mut lamp = drive_cs();
        lamp.get_root::<car_state::Builder<'_>>()
            .unwrap()
            .set_right_blinker(true);
        let lamp = lamp.get_root_as_reader::<car_state::Reader<'_>>().unwrap();
        kick.pulse_request(lamp, Some(starting), 3, 0, 0);
        assert_eq!((kick.direction, kick.pulse.end), (0, 3));
        // KickModelMode 1: no kick on a model lane change.
        let (mut kick, _) = ready(0);
        kick.model_mode = 1;
        kick.pulse_request(cs, Some(off), 1, 0, 0);
        kick.pulse_request(cs, Some(starting), 2, 0, 0);
        assert_eq!(kick.direction, 0);
    }

    /// carState in P with the right lamp on.
    fn parked_cs() -> capnp::message::Builder<capnp::message::HeapAllocator> {
        let mut message = capnp::message::Builder::new_default();
        let mut cs = message.init_root::<car_state::Builder<'_>>();
        cs.set_gear_shifter(car_state::GearShifter::Park);
        cs.set_right_blinker(true);
        message
    }

    #[test]
    fn a_remote_press_is_one_stock_one_touch_in_any_gear() {
        // carcontroller.kick_pulse / aprk_blinkers `remote`: no D, no dark
        // lamp, nothing against the other side's lamp.
        let (mut kick, mut writer) = ready(1);
        kick.direction = 4; // a policy request for the same press
        let message = parked_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let length = kick_pulse::REMOTE_FLASHES * kick_pulse::MODEL_FLASH_FRAMES;
        let mut lit = 0;
        for frame in 1..length + 50 {
            kick.pulse_request(cs, None, frame, if frame == 1 { 3 } else { 0 }, 0);
            let out = kick.aprk_blinkers(&mut writer, cs, frame).unwrap();
            assert!(out
                .iter()
                .all(|f| f.address == 0x16a && f.data[16] >> 5 == 3));
            // The driver's own press: no wait for modeld's isolation mask.
            lit += kick.isolate(out, None, 10.).len() as u32;
            assert_eq!(kick.direction, if frame <= length { 3 } else { 0 });
        }
        // The start frame of the session sends nothing.
        assert_eq!(lit, length - 1);
        assert!(!kick.pulse.remote_pulse);
    }

    #[test]
    fn a_remote_press_needs_the_kick_setting() {
        // Unlike my branch: panda admits SPAS only on the Kick flag.
        let (mut kick, mut writer) = ready(1);
        kick.kick_setting = false;
        let message = parked_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        kick.pulse_request(cs, None, 1, 3, 0);
        assert_eq!((kick.direction, kick.pulse.end), (0, 0));
        assert!(kick.aprk_blinkers(&mut writer, cs, 1).unwrap().is_empty());
    }

    #[test]
    fn a_kick_in_park_stays_dark_next_to_a_remote_press() {
        // Only the remote pulse opens the gear gate: a kick pulse that was
        // running when the car left D is cut, as before.
        use log_capnp::{LaneChangeDirection as Direction, LaneChangeState as State};
        let (mut kick, _) = ready(0);
        let message = drive_cs();
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let starting = model(State::LaneChangeStarting, Direction::Left, 1);
        let starting = starting
            .get_root_as_reader::<model_data_v2::Reader<'_>>()
            .unwrap();
        kick.pulse_request(cs, Some(starting), 1, 0, 0);
        assert_eq!(kick.direction, 3);
        let parked = parked_cs();
        let parked = parked
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        kick.pulse_request(parked, Some(starting), 2, 0, 0);
        assert_eq!((kick.direction, kick.pulse.end), (0, 2));
    }
}
