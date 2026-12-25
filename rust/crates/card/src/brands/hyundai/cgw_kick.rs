//! `ClassicCgwBlinker`: the common indicator requests (ATC turns, navigation
//! lane changes, manual/model indicators, Bluetooth taps) on a classic-CAN
//! Hyundai through the BCM's own CGW1 (0x541).
//!
//! Port of joongyu01/carrot-wip-dev's classic CGW1 kick (b6fd849d3,
//! cf9b7fd5f, 4ffd69d78, 0c411803f, b4f6450c4): the stock frame with the
//! lever side (byte 5 bits 1..2) and that side's lamp bit flashing 0.35 s
//! on / 0.35 s off like stock, every 60 ms; panda holds it and sends it right
//! behind the next stock CGW1. Measured there: the Palisade lit its exterior
//! lamps (10-27), the K5 DL3 only the cluster and BSM (11-14). Whether a car
//! lights its lamps is only known after the parked test.
//!
//! An opt-in test switch, off by default: card asks for panda's
//! `CLASSIC_CGW_BLINKER` safety bit only when `ClassicCgwBlinker` is on and
//! the fingerprint shows a classic-CAN car with an 8-byte CGW1 on bus 0
//! (parameters.rs). Every other car never runs any of this.
//!
//! The request side follows the CAN-FD Kick (`kick.rs`): the policy worker in
//! Kick mode, the shared indicator lease and the lamp-ownership journal with
//! the modeld isolation mask before any driving frame.
//!
//! `ClassicCgwBlinkerTest` 3..6 adds the K5 DL3 exterior-lamp candidate
//! 0x5B6 (byte 2: 0x10 left, 0x40 right during a real flash, 0x50 on hazard;
//! 5 Hz on bus 0). joongyu's forged CGW1 lit only the cluster and BSM on that
//! car and 0x5B6 did not follow it (11-14), so 0x5B6 is tried next
//! (joongyu 64abaefe3, never run on a car). Parked test only: 3/4 CGW1 plus
//! 0x5B6, 5/6 0x5B6 alone (to tell which of the two lit a lamp).
//!
//! With `CanfdBlinkerKick` on as well, the request is my branch's
//! `cgw_blinkers` (658496bd8) and no policy worker runs: `kick_pulse`
//! (the driver's lane crossing, a model lane change start, a Bluetooth remote
//! press) asks for the lamp. `ClassicCgwBlinker` stays the switch that lets
//! panda admit CGW1; the lease, the journal and the isolation stay as they are.
use super::kick::ModelLines;
use super::kick_pulse::{self, KickPulse};
use super::Error;
use crate::blink::{
    owner::Owner,
    source::{record_ownership, Feedback, Mode, Record, Worker},
    Side,
};
use openpilot_can::{Frame, Packet};
use openpilot_cereal::car_capnp::car_state;
use openpilot_cereal::log_capnp::model_data_v2;
use openpilot_messaging::state::State as Subscribers;
use openpilot_params::Params;
use serde_json::json;
use std::collections::VecDeque;

pub const CGW1: u32 = 0x541;
/// The classic steeringPressed threshold (`STEER_THRESHOLD`; CAN-FD is 250).
const TORQUE_MIN: f64 = 150.;
/// Lamp status the K5 DL3 2021 shows during a real flash (parked test only).
pub const LAMP: u32 = 0x5B6;
/// Stock 0x5B6 is 5 Hz; panda wants it within 500 ms.
const LAMP_TTL: f64 = 0.4;
/// Same as joongyu's `CGW_TX_FRAMES` (6 frames at 100 Hz); panda's own limit is 50 ms.
const TX_PERIOD: f64 = 0.06;
/// Stock CGW1 lamp rhythm (Palisade 00000e40, IONIQ PHEV 0000000f seg 9).
const FLASH_HALF: f64 = 0.35;
/// The stock frame we copy; panda wants it within 250 ms.
const STOCK_TTL: f64 = 0.2;
/// panda: 30 s per continuous request, then 1 s with no request at all.
const TRIAL: f64 = 29.5;
const REARM: f64 = 1.05;
/// `ClassicCgwBlinkerTest` 1/2: one parked 3 s run left/right.
const TEST_LENGTH: f64 = 3.0;
pub const TEST_KEY: &str = "ClassicCgwBlinkerTest";

/// `ClassicCgwBlinkerTest` value -> (side 1 left / 2 right, send CGW1, send 0x5B6).
fn test_plan(value: i32) -> Option<(u8, bool, bool)> {
    match value {
        1..=6 => Some((((value - 1) % 2 + 1) as u8, value <= 4, value >= 3)),
        _ => None,
    }
}

/// The stock 0x5B6 with that side's bit (byte 2: 0x10 left, 0x40 right), the
/// same bytes panda's `hyundai_lamp_fits` admits.
pub fn lamp_frame(stock: &[u8; 8], side: u8) -> Frame {
    let mut data = *stock;
    data[2] |= if side == 1 { 0x10 } else { 0x40 };
    Frame {
        address: LAMP,
        bus: 0,
        data: data.to_vec(),
    }
}

fn fresh(stamp: f64, now: f64, ttl: f64) -> bool {
    stamp.is_finite() && (0. ..ttl).contains(&(now - stamp))
}

fn side_code(side: Side) -> u8 {
    match side {
        Side::Left => 1,
        Side::Right => 2,
    }
}

/// The stock frame with the lever side (1 left, 2 right) and, when `lamp`,
/// that side's lamp bit (CF_Gway_TurnSigLh byte 2 bit 3, CF_Gway_TurnSigRh
/// byte 7 bit 6). The same bytes panda's `hyundai_cgw_fits` admits.
pub fn cgw_frame(stock: &[u8; 8], side: u8, lamp: bool) -> Frame {
    let mut data = *stock;
    if side == 1 {
        data[5] |= 0x04;
        if lamp {
            data[2] |= 0x08;
        }
    } else {
        data[5] |= 0x02;
        if lamp {
            data[7] |= 0x40;
        }
    }
    Frame {
        address: CGW1,
        bus: 0,
        data: data.to_vec(),
    }
}

/// No hazard switch (byte 4 bits 1..2) and no driver lever (byte 5 bits 1..2).
fn idle(stock: &[u8; 8]) -> bool {
    stock[4] & 0x06 == 0 && stock[5] & 0x06 == 0
}

/// The stock lamps themselves are dark (the BCM never shows our lamp).
fn dark(stock: &[u8; 8]) -> bool {
    stock[2] & 0x18 == 0 && stock[7] & 0xc0 == 0
}

pub struct CgwKick {
    /// `CLASSIC_CGW_BLINKER` in this car's safety config.
    pub configured: bool,
    owner: Owner,
    stock: Option<[u8; 8]>,
    stock_at: f64,
    lamp_stock: Option<[u8; 8]>,
    lamp_at: f64,
    worker: Option<Worker>,
    record: Option<Record>,
    seen: VecDeque<String>,
    request_id: Option<String>,
    request_side: u8,
    accepted_id: Option<String>,
    last_sent: f64,
    first_sent: Option<f64>,
    request_started: f64,
    tap_until: f64,
    tapping: bool,
    ready: bool,
    output_ready: bool,
    next_update: f64,
    feedback: Feedback,
    feedback_at: f64,
    last_journal: f64,
    journal_side: u8,
    // Settings, refreshed every 0.5 s.
    settings_at: f64,
    setting: bool,
    onroad: bool,
    test_setting: i32,
    // Output timing (panda's trial mirrored so every frame we send is admitted).
    pulse_side: u8,
    pulse_started: f64,
    last_tx: f64,
    trial_started: f64,
    test_side: u8,
    test_started: f64,
    test_armed: bool,
    test_cgw: bool,
    test_lamp: bool,
    /// The `ClassicCgwBlinkerTest` value of the running (or last) test.
    pub test_value: i32,
    pub sent: u32,
    /// 0x5B6 frames handed to panda in the running (or last) test.
    pub lamp_sent: u32,
    /// The direction this cycle's request asks for (1 left, 2 right, 0).
    pub direction: u8,
    pub status: &'static str,
    /// joongyu01/carrot-wip-dev: with `CanfdBlinkerKick` on, the lamp request
    /// comes from `kick_pulse`, not from the policy worker.
    pub pulse: KickPulse,
    /// `CanfdBlinkerKick`.
    kick_setting: bool,
    /// `CanfdBlinkerKickModelMode`: 0 hold, 1 off, 2/3/4 = 3/5/7 flashes.
    model_mode: i32,
}

impl CgwKick {
    pub fn new(configured: bool) -> Self {
        Self {
            configured,
            owner: Owner::new("Classic CGW1"),
            stock: None,
            stock_at: f64::NEG_INFINITY,
            lamp_stock: None,
            lamp_at: f64::NEG_INFINITY,
            worker: None,
            record: None,
            seen: VecDeque::with_capacity(256),
            request_id: None,
            request_side: 0,
            accepted_id: None,
            last_sent: -1.,
            first_sent: None,
            request_started: 0.,
            tap_until: 0.,
            tapping: false,
            ready: false,
            output_ready: false,
            next_update: 0.,
            feedback: Feedback::default(),
            feedback_at: 0.,
            last_journal: f64::NEG_INFINITY,
            journal_side: 0,
            settings_at: f64::NEG_INFINITY,
            setting: false,
            onroad: false,
            test_setting: 0,
            pulse_side: 0,
            pulse_started: 0.,
            last_tx: f64::NEG_INFINITY,
            trial_started: 0.,
            test_side: 0,
            test_started: 0.,
            test_armed: true,
            test_cgw: false,
            test_lamp: false,
            test_value: 0,
            sent: 0,
            lamp_sent: 0,
            direction: 0,
            status: "idle",
            pulse: KickPulse::default(),
            kick_setting: false,
            model_mode: 0,
        }
    }

    /// Switching `ClassicCgwBlinker` off stops at once; on waits for the next
    /// start (the panda flag is set at fingerprint).
    pub fn refresh(&mut self, settings: &Params, now: f64) {
        if now - self.settings_at < 0.5 {
            return;
        }
        self.settings_at = now;
        self.setting = settings.get_bool("ClassicCgwBlinker").unwrap_or(false);
        self.onroad = settings.get_bool("IsOnroad").unwrap_or(false);
        self.test_setting = super::parameters::setting_int(settings, TEST_KEY).unwrap_or(0);
        self.kick_setting = settings.get_bool("CanfdBlinkerKick").unwrap_or(false);
        self.model_mode =
            super::parameters::setting_int(settings, "CanfdBlinkerKickModelMode").unwrap_or(0);
    }

    fn enabled(&self) -> bool {
        self.configured && self.setting && self.onroad
    }

    /// joongyu01/carrot-wip-dev `cgw_blinkers` as this cycle's request while
    /// `CanfdBlinkerKick` is on: `kick_pulse` replaces the policy worker's
    /// direction. In D only, except a remote press (`remote`: 3 left,
    /// 4 right); the hazard switch or the driver's own lever in the stock
    /// frame ends the pulse. With the setting off the worker's request stays.
    pub fn pulse_request(
        &mut self,
        cs: car_state::Reader<'_>,
        model: Option<model_data_v2::Reader<'_>>,
        frame: u32,
        remote: u8,
        now: f64,
    ) {
        if !(self.enabled() && self.kick_setting) || self.test_side != 0 {
            return;
        }
        let gear_drive = cs
            .get_gear_shifter()
            .unwrap_or(car_state::GearShifter::Unknown)
            == car_state::GearShifter::Drive;
        let lines = model.and_then(ModelLines::read);
        let active = self.pulse.update(&kick_pulse::Input {
            frame,
            enabled: true,
            model_mode: self.model_mode,
            // carState reads the stock CGW1, never our lamp: the counted
            // flashes also apply to the driver's own crossing.
            cgw: true,
            // panda ends a CGW1 trial: a fixed length only.
            hold_crossing: false,
            gear_drive,
            auto_paused: cs.get_auto_blinker_paused(),
            cancel_latch: cs.get_cruise_cancel_state(),
            lever: cs.get_blinker_lever() != 0,
            trailer: cs.get_trailer_connected(),
            lamp: cs.get_left_blinker() || cs.get_right_blinker(),
            // Classic carState has no lane colour or navi events: always
            // clear, so no yellow-line or tunnel guard here.
            tunnel: cs.get_navi_tunnel() || cs.get_navi_roundabout(),
            lane_colors: [
                i32::from(cs.get_left_lane_line()),
                i32::from(cs.get_right_lane_line()),
            ],
            torque: f64::from(cs.get_steering_torque()),
            torque_min: TORQUE_MIN,
            motion: super::lane_crossing::Motion {
                v_ego: f64::from(cs.get_v_ego()),
                angle: f64::from(cs.get_steering_angle_deg()),
            },
            model: lines.as_ref().map(ModelLines::view),
            remote,
        });
        let theirs = self.driver_active(now);
        if active && theirs {
            self.pulse.end = 0; // hazard or the driver's own lever: theirs
        }
        if active && self.pulse.start == frame {
            self.pulse_side = 0; // a new pulse flashes from its own start
        }
        let run = active && !theirs && self.output_ready && (gear_drive || self.pulse.remote_pulse);
        self.direction = if run { self.pulse.side - 2 } else { 0 };
    }

    /// The newest stock CGW1 on bus 0 (our own frames come back as 128+).
    pub fn observe(&mut self, packets: &[Packet], now: f64) {
        if !self.configured {
            return;
        }
        for frame in packets.iter().flat_map(|p| &p.frames) {
            if frame.bus == 0 && frame.address == CGW1 {
                self.stock = <[u8; 8]>::try_from(frame.data.as_slice()).ok();
                self.stock_at = now;
            } else if frame.bus == 0 && frame.address == LAMP {
                self.lamp_stock = <[u8; 8]>::try_from(frame.data.as_slice()).ok();
                self.lamp_at = now;
            }
        }
    }

    fn stock_ready(&self, now: f64) -> Option<[u8; 8]> {
        self.stock
            .filter(|s| fresh(self.stock_at, now, STOCK_TTL) && idle(s))
    }

    /// Fresh stock 0x5B6 showing no flash of its own (no side bit, no hazard).
    fn lamp_ready(&self, now: f64) -> Option<[u8; 8]> {
        self.lamp_stock
            .filter(|s| fresh(self.lamp_at, now, LAMP_TTL) && s[2] & 0x50 == 0)
    }

    fn driver_active(&self, now: f64) -> bool {
        self.stock
            .is_some_and(|s| fresh(self.stock_at, now, STOCK_TTL) && !idle(&s))
    }

    pub fn update(&mut self, valid: bool, now: f64) -> bool {
        let enabled = self.enabled() && valid;
        if !enabled || now >= self.next_update {
            self.owner.acquire(enabled, now);
            self.next_update = now + 0.05;
        }
        self.output_ready = enabled && self.owner.held && self.stock_ready(now).is_some();
        self.output_ready
    }

    /// carrot Kick `request`: the policy worker's fresh hold or tap as a side
    /// (1 left, 2 right) while healthy.
    pub fn request(
        &mut self,
        cs: car_state::Reader<'_>,
        now: f64,
        initialized: bool,
        subs: &Subscribers,
        settings: &Params,
    ) -> Result<u8, Error> {
        let enabled = self.enabled();
        // With CanfdBlinkerKick, kick_pulse asks for the lamp: my branch's
        // cgw_blinkers runs no policy worker, so none of its journal writes.
        if !enabled || self.kick_setting {
            self.worker = None;
            self.record = None;
        } else if initialized && self.worker.is_none() {
            self.worker = Some(Worker::new(Mode::Kick, String::new(), false, false));
        }
        if let Some(worker) = &mut self.worker {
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
        self.ready = enabled
            && self.output_ready
            && initialized
            && cs.get_can_valid()
            && gear == car_state::GearShifter::Drive
            && !(left && right);
        let record = self.record.as_ref();
        let healthy = self.ready && record.is_some_and(|r| fresh(r.stamp, now, 0.2) && r.ok);
        let hold = record.and_then(|r| r.hold.as_ref());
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
            let opposite = if self.request_side == 1 { right } else { left };
            if !healthy || !continuing || opposite || now - self.request_started >= 300. {
                self.request_id = None;
                self.request_side = 0;
                self.accepted_id = None;
            }
        }
        if let Some((id, side, time)) = valid_request {
            if !self.seen.contains(id) {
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
                    self.request_started = now;
                    self.tap_until = now + 1.6;
                    self.first_sent = None;
                    self.tapping = hold.is_none();
                }
            }
        }
        self.direction = if healthy { self.request_side } else { 0 };
        Ok(self.direction)
    }

    /// One frame every 60 ms inside panda's trial; `None` between them.
    fn emit(&mut self, stock: &[u8; 8], side: u8, now: f64) -> Option<Frame> {
        self.tick(side, now)
            .map(|lamp| cgw_frame(stock, side, lamp))
    }

    /// The 60 ms send tick inside panda's trial: `Some(lamp phase)` when a
    /// frame is due.
    fn tick(&mut self, side: u8, now: f64) -> Option<bool> {
        if side != self.pulse_side {
            self.pulse_side = side;
            self.pulse_started = now;
        }
        if now - self.last_tx >= REARM {
            self.trial_started = now; // panda rearmed: a new trial opens
        } else if now - self.trial_started >= TRIAL {
            return None; // trial spent: stay quiet until panda rearms, then go on
        }
        if now - self.last_tx < TX_PERIOD - 0.005 {
            return None;
        }
        self.last_tx = now;
        Some((((now - self.pulse_started) / FLASH_HALF) as i64) % 2 == 0)
    }

    /// One parked-test cycle: CGW1 and/or 0x5B6 on the same tick.
    fn test_frames(
        &mut self,
        stock: &[u8; 8],
        lamp_stock: Option<[u8; 8]>,
        now: f64,
    ) -> Vec<Frame> {
        let side = self.test_side;
        let Some(phase) = self.tick(side, now) else {
            return Vec::new();
        };
        let mut frames = Vec::with_capacity(2);
        if self.test_cgw {
            frames.push(cgw_frame(stock, side, phase));
            self.sent += 1;
        }
        if let Some(lamp) = lamp_stock.filter(|_| self.test_lamp) {
            frames.push(lamp_frame(&lamp, side));
            self.lamp_sent += 1;
        }
        frames
    }

    /// The frames for this cycle: the parked test, else the driving request
    /// once modeld isolated that lamp side.
    pub fn frames(
        &mut self,
        cs: car_state::Reader<'_>,
        engaged: bool,
        isolation_mask: Option<u8>,
        now: f64,
        settings: &Params,
    ) -> Vec<Frame> {
        if !self.configured {
            return Vec::new();
        }
        let stock = self.stock_ready(now);
        // Parked test: P, wheels still, not engaged, stock lamps dark.
        let parked = cs
            .get_gear_shifter()
            .unwrap_or(car_state::GearShifter::Unknown)
            == car_state::GearShifter::Park
            && cs.get_v_ego() == 0.
            && !engaged;
        let lamp_stock = self.lamp_ready(now);
        match test_plan(self.test_setting) {
            None => {
                self.test_armed = true;
                self.test_side = 0;
            }
            Some((side, cgw, lamp)) if self.test_armed => {
                self.test_armed = false;
                let ok = self.enabled()
                    && parked
                    && stock.is_some_and(|s| dark(&s))
                    && (!lamp || lamp_stock.is_some());
                self.status = if ok { "test_running" } else { "test_refused" };
                self.test_value = self.test_setting;
                if ok {
                    self.test_side = side;
                    self.test_cgw = cgw;
                    self.test_lamp = lamp;
                    self.test_started = now;
                    self.sent = 0;
                    self.lamp_sent = 0;
                } else {
                    let _ = settings.put(TEST_KEY, b"0");
                }
            }
            Some(_) => {}
        }
        if self.test_side != 0 {
            let running = now - self.test_started < TEST_LENGTH;
            let lamp_ok = !self.test_lamp || lamp_stock.is_some();
            match stock.filter(|_| running && parked && lamp_ok && self.enabled()) {
                Some(s) => {
                    return self.test_frames(&s, lamp_stock, now);
                }
                None => {
                    self.status = if running { "test_stopped" } else { "test_done" };
                    self.test_side = 0;
                    self.pulse_side = 0;
                    let _ = settings.put(TEST_KEY, b"0");
                    return Vec::new();
                }
            }
        }
        let side = self.direction;
        let Some(stock) = stock.filter(|_| matches!(side, 1 | 2) && self.enabled()) else {
            if self.pulse_side != 0 {
                self.status = "drive_end";
            }
            self.pulse_side = 0;
            return Vec::new();
        };
        // Our lamp must never read back as the driver's lever: journal the
        // ownership and send only after modeld isolated that side.
        if (side != self.journal_side || now - self.last_journal >= 0.1)
            && record_ownership(
                now,
                &json!({"time": now, "direction": side, "source": "classic_cgw"}),
            )
            .is_ok()
        {
            self.journal_side = side;
            self.last_journal = now;
        }
        if isolation_mask.is_none_or(|mask| mask & side == 0) {
            self.status = "drive_isolating";
            return Vec::new();
        }
        if self.pulse_side != side {
            self.sent = 0;
        }
        self.status = "drive_running";
        self.emit(&stock, side, now)
            .map(|f| {
                self.sent += 1;
                vec![f]
            })
            .unwrap_or_default()
    }

    /// carrot Kick `feedback`: acknowledge submitted frames to the worker.
    pub fn feedback(&mut self, now: f64, frames: &[Frame]) {
        let sent = self.request_id.is_some()
            && frames.iter().any(|f| {
                f.address == CGW1
                    && f.data.len() == 8
                    && match self.request_side {
                        1 => f.data[5] & 0x04 != 0,
                        2 => f.data[5] & 0x02 != 0,
                        _ => false,
                    }
            });
        if sent {
            if self.first_sent.is_none() {
                self.first_sent = Some(now);
            }
            if self.tapping && self.accepted_id != self.request_id {
                self.tap_until = now + 1.;
            }
            self.accepted_id.clone_from(&self.request_id);
            self.last_sent = now;
        } else if !fresh(self.last_sent, now, 0.2) {
            self.accepted_id = None;
        }
        if self.worker.is_some() && now >= self.feedback_at {
            let driver = self.driver_active(now);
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

    const IDLE: [u8; 8] = [0x03, 0x04, 0x41, 0x80, 0xc0, 0x00, 0x00, 0x04];

    #[test]
    fn frame_bits_match_the_stock_lever_and_lamp() {
        // IONIQ PHEV 0000000f seg 9: right lever = byte 5 0x02, right lamp = byte 7 0x40.
        assert_eq!(
            cgw_frame(&IDLE, 2, true).data,
            [0x03, 0x04, 0x41, 0x80, 0xc0, 0x02, 0x00, 0x44]
        );
        assert_eq!(
            cgw_frame(&IDLE, 2, false).data,
            [0x03, 0x04, 0x41, 0x80, 0xc0, 0x02, 0x00, 0x04]
        );
        assert_eq!(
            cgw_frame(&IDLE, 1, true).data,
            [0x03, 0x04, 0x49, 0x80, 0xc0, 0x04, 0x00, 0x04]
        );
    }

    #[test]
    fn lamp_frame_sets_one_side_bit() {
        // K5 DL3 2021: stock idle all zero; real flash byte 2 0x10 left / 0x40 right.
        assert_eq!(lamp_frame(&[0; 8], 1).data, [0, 0, 0x10, 0, 0, 0, 0, 0]);
        assert_eq!(lamp_frame(&[0; 8], 2).data, [0, 0, 0x40, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn test_values_map_to_side_and_messages() {
        assert_eq!(test_plan(0), None);
        assert_eq!(test_plan(1), Some((1, true, false)));
        assert_eq!(test_plan(2), Some((2, true, false)));
        assert_eq!(test_plan(3), Some((1, true, true)));
        assert_eq!(test_plan(4), Some((2, true, true)));
        assert_eq!(test_plan(5), Some((1, false, true)));
        assert_eq!(test_plan(6), Some((2, false, true)));
        assert_eq!(test_plan(7), None);
    }

    #[test]
    fn lamp_stock_with_a_flash_or_hazard_is_not_ready() {
        let mut k = CgwKick::new(true);
        let packet = |data: [u8; 8]| Packet {
            mono_time: 0,
            frames: vec![Frame {
                address: LAMP,
                bus: 0,
                data: data.to_vec(),
            }],
        };
        k.observe(&[packet([0; 8])], 1.0);
        assert!(k.lamp_ready(1.1).is_some());
        assert!(k.lamp_ready(1.5).is_none(), "older than 400 ms");
        k.observe(&[packet([0, 0, 0x50, 0, 0, 0, 0, 0])], 2.0);
        assert!(k.lamp_ready(2.1).is_none(), "hazard");
    }

    #[test]
    fn test_frames_send_cgw1_and_lamp_on_the_same_tick() {
        let mut k = CgwKick::new(true);
        k.test_side = 1;
        k.test_cgw = true;
        k.test_lamp = true;
        let frames = k.test_frames(&IDLE, Some([0; 8]), 10.);
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].address, CGW1);
        assert_eq!(frames[1].data, [0, 0, 0x10, 0, 0, 0, 0, 0]);
        assert!(
            k.test_frames(&IDLE, Some([0; 8]), 10.03).is_empty(),
            "60 ms tick"
        );
        k.test_cgw = false;
        let frames = k.test_frames(&IDLE, Some([0; 8]), 10.06);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].address, LAMP);
        assert_eq!((k.sent, k.lamp_sent), (1, 2));
    }

    #[test]
    fn driver_lever_or_hazard_is_not_idle() {
        assert!(idle(&IDLE));
        let mut lever = IDLE;
        lever[5] |= 0x02;
        assert!(!idle(&lever));
        let mut hazard = IDLE;
        hazard[4] |= 0x02;
        assert!(!idle(&hazard));
    }

    #[test]
    fn emits_every_60_ms_and_flashes_at_the_stock_rhythm() {
        let mut k = CgwKick::new(true);
        let mut lamps = Vec::new();
        let mut now = 10.;
        for _ in 0..140 {
            if let Some(f) = k.emit(&IDLE, 2, now) {
                lamps.push((now, f.data[7] & 0x40 != 0));
            }
            now += 0.01;
        }
        // 1.4 s at one frame per 60 ms
        assert!((22..=24).contains(&lamps.len()), "{}", lamps.len());
        assert!(lamps.windows(2).all(|w| w[1].0 - w[0].0 >= 0.055));
        assert!(lamps[0].1, "starts lit");
        let changes = lamps.windows(2).filter(|w| w[0].1 != w[1].1).count();
        assert_eq!(changes, 3, "0.35 s halves over 1.4 s");
    }

    #[test]
    fn a_long_hold_pauses_for_panda_to_rearm_then_continues() {
        let mut k = CgwKick::new(true);
        let mut now = 0.;
        let mut times = Vec::new();
        while now < 33. {
            if k.emit(&IDLE, 1, now).is_some() {
                times.push(now);
            }
            now += 0.01;
        }
        let gap = times.windows(2).map(|w| w[1] - w[0]).fold(0., f64::max);
        assert!(gap >= REARM - 0.011, "a quiet gap of at least 1 s: {gap}");
        let first_gap = times.windows(2).position(|w| w[1] - w[0] > 0.5).unwrap();
        assert!(
            times[first_gap] - times[0] < 30.,
            "inside panda's 30 s trial"
        );
        assert!(*times.last().unwrap() > 31., "continues after the rearm");
    }

    // joongyu01/carrot-wip-dev `cgw_blinkers` (tests/test_aprk_blinkers.py,
    // the cgw_step scenarios). panda's 5 s trial rules of my branch are not
    // ported: this panda allows 30 s, which `tick` already mirrors.

    use openpilot_cereal::log_capnp::{self, LaneChangeDirection, LaneChangeState};

    /// Both switches on, the lease held, a fresh idle stock frame every cycle.
    struct Bench {
        k: CgwKick,
        frame: u32,
        gear: car_state::GearShifter,
        stock: Option<[u8; 8]>,
    }

    fn model(
        state: LaneChangeState,
        direction: LaneChangeDirection,
        mask: u8,
    ) -> capnp::message::Builder<capnp::message::HeapAllocator> {
        let mut message = capnp::message::Builder::new_default();
        let mut meta = message
            .init_root::<log_capnp::model_data_v2::Builder<'_>>()
            .init_meta();
        meta.set_lane_change_state(state);
        meta.set_lane_change_direction(direction);
        meta.set_indicator_isolation_mask(mask);
        message
    }

    impl Bench {
        fn new() -> Self {
            let mut k = CgwKick::new(true);
            k.setting = true;
            k.onroad = true;
            k.kick_setting = true;
            k.output_ready = true;
            Self {
                k,
                frame: 1000,
                gear: car_state::GearShifter::Drive,
                stock: Some(IDLE),
            }
        }

        /// A pulse that is already running, as the driver's crossing starts it.
        fn crossing(&mut self, side: u8, frames: u32) {
            self.k.pulse.side = side;
            self.k.pulse.start = self.frame;
            self.k.pulse.end = self.frame + frames;
        }

        /// The CGW1 frames of `frames` cycles as (frame, data).
        fn run(
            &mut self,
            frames: u32,
            model: Option<&capnp::message::Builder<capnp::message::HeapAllocator>>,
            mut remote: u8,
        ) -> Vec<(u32, Vec<u8>)> {
            let mut message = capnp::message::Builder::new_default();
            message
                .init_root::<car_state::Builder<'_>>()
                .set_gear_shifter(self.gear);
            let cs = message
                .get_root_as_reader::<car_state::Reader<'_>>()
                .unwrap();
            let model = model.map(|m| {
                m.get_root_as_reader::<log_capnp::model_data_v2::Reader<'_>>()
                    .unwrap()
            });
            let mut out = Vec::new();
            for _ in 0..frames {
                let now = f64::from(self.frame) * 0.01;
                if let Some(stock) = self.stock {
                    self.k.stock = Some(stock);
                    self.k.stock_at = now;
                }
                self.k
                    .pulse_request(cs, model, self.frame, std::mem::take(&mut remote), now);
                // What `frames` does with the direction once modeld isolated it.
                if matches!(self.k.direction, 1 | 2) {
                    let stock = self.k.stock_ready(now).unwrap();
                    if let Some(f) = self.k.emit(&stock, self.k.direction, now) {
                        out.push((self.frame, f.data));
                    }
                } else {
                    self.k.pulse_side = 0;
                }
                self.frame += 1;
            }
            out
        }
    }

    /// Rising edges of a lamp bit.
    fn flashes(sent: &[(u32, Vec<u8>)], byte: usize, bit: u8) -> usize {
        let lamp: Vec<bool> = sent.iter().map(|(_, d)| d[byte] & bit != 0).collect();
        lamp.iter()
            .zip(std::iter::once(&false).chain(&lamp))
            .filter(|(now, was)| **now && !**was)
            .count()
    }

    #[test]
    fn the_pulse_forges_cgw1_like_the_parked_test() {
        let mut bench = Bench::new();
        assert!(bench.run(50, None, 0).is_empty(), "nobody crossing");
        let start = bench.frame;
        bench.crossing(3, kick_pulse::PULSE_FRAMES);
        let sent = bench.run(kick_pulse::PULSE_FRAMES + 20, None, 0);
        // 60 ms for the 1 s pulse
        let frames: Vec<u32> = sent.iter().map(|(f, _)| *f).collect();
        let expected: Vec<u32> = (start..start + kick_pulse::PULSE_FRAMES)
            .step_by(6)
            .collect();
        assert_eq!(frames, expected);
        for (frame, data) in &sent {
            assert_eq!((data[5] >> 1) & 3, 2, "left lever");
            assert_eq!(data[7] >> 6, 0, "right lamp untouched");
            // 0.35 s on / 0.35 s off from the kick
            assert_eq!(data[2] & 0x08 != 0, (frame - start) / 35 % 2 == 0);
            for i in [0, 1, 3, 4, 6] {
                assert_eq!(data[i], IDLE[i]);
            }
        }
        let mut bench = Bench::new();
        bench.crossing(4, 30);
        let sent = bench.run(30, None, 0);
        assert!(!sent.is_empty());
        assert!(sent
            .iter()
            .all(|(_, d)| (d[5] >> 1) & 3 == 1 && d[2] & 0x18 == IDLE[2] & 0x18));
    }

    #[test]
    fn the_pulse_yields_to_the_driver_and_needs_d() {
        // not in D: the pulse is cut
        let mut bench = Bench::new();
        bench.gear = car_state::GearShifter::Park;
        bench.crossing(3, 100);
        assert!(bench.run(30, None, 0).is_empty());
        // hazard: the pulse is over
        let mut bench = Bench::new();
        bench.crossing(3, 100);
        assert!(!bench.run(10, None, 0).is_empty());
        let mut hazard = IDLE;
        hazard[4] |= 0x02;
        bench.stock = Some(hazard);
        assert!(bench.run(10, None, 0).is_empty());
        assert_eq!(bench.k.pulse.end, 0);
        // the driver's own lever
        let mut bench = Bench::new();
        bench.crossing(4, 100);
        bench.run(10, None, 0);
        let mut lever = IDLE;
        lever[5] |= 0x04;
        bench.stock = Some(lever);
        assert!(bench.run(10, None, 0).is_empty());
        // no fresh stock frame to copy, or the lease lost: nothing sent
        let mut bench = Bench::new();
        bench.crossing(3, 100);
        bench.run(10, None, 0);
        bench.k.output_ready = false;
        assert!(bench.run(10, None, 0).is_empty());
    }

    #[test]
    fn counted_flashes_and_the_hold_follow_the_model_lane_change() {
        let off = model(LaneChangeState::Off, LaneChangeDirection::None, 0);
        let right = model(
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Right,
            2,
        );
        let finishing = model(
            LaneChangeState::LaneChangeFinishing,
            LaneChangeDirection::Right,
            2,
        );
        // mode 2: three flashes that outlast the change
        let mut bench = Bench::new();
        bench.k.model_mode = 2;
        bench.run(20, Some(&off), 0);
        let mut sent = bench.run(60, Some(&right), 0);
        sent.extend(bench.run(40, Some(&finishing), 0));
        sent.extend(bench.run(200, Some(&off), 0));
        assert_eq!(flashes(&sent, 7, 0x40), 3);
        // mode 0: held through 4 s of Starting, over with the change
        let mut bench = Bench::new();
        assert!(bench.run(20, Some(&off), 0).is_empty());
        let sent = bench.run(400, Some(&right), 0);
        assert_eq!(sent.len(), 400 / 6 + 1);
        assert!(sent.iter().all(|(_, d)| (d[5] >> 1) & 3 == 1));
        assert!(flashes(&sent, 7, 0x40) >= 5);
        assert!(bench.run(50, Some(&off), 0).is_empty(), "cancelled or done");
        // no mask bit for that side: no kick
        let unowned = model(
            LaneChangeState::LaneChangeStarting,
            LaneChangeDirection::Right,
            1,
        );
        let mut bench = Bench::new();
        bench.run(20, Some(&off), 0);
        assert!(bench.run(50, Some(&unowned), 0).is_empty());
    }

    #[test]
    fn a_remote_press_blinks_on_cgw1_in_park() {
        let mut bench = Bench::new();
        bench.gear = car_state::GearShifter::Park;
        let length = kick_pulse::REMOTE_FLASHES * kick_pulse::MODEL_FLASH_FRAMES;
        let sent = bench.run(length + 20, None, 4);
        assert_eq!(sent.len() as u32, length / 6);
        assert!(sent.iter().all(|(_, d)| (d[5] >> 1) & 3 == 1));
        assert_eq!(flashes(&sent, 7, 0x40), 3);
        assert!(bench.run(50, None, 0).is_empty());
    }

    #[test]
    fn without_canfd_blinker_kick_the_policy_request_stays() {
        let mut bench = Bench::new();
        bench.k.kick_setting = false;
        bench.k.direction = 2; // the policy worker's request
        bench.crossing(3, 100);
        let sent = bench.run(12, None, 3);
        assert_eq!(bench.k.direction, 2);
        assert!(sent.iter().all(|(_, d)| (d[5] >> 1) & 3 == 1));
        assert!(!bench.k.pulse.remote_pulse, "the press is not taken");
    }

    #[test]
    fn with_canfd_blinker_kick_no_policy_worker_runs() {
        // My branch's cgw_blinkers: kick_pulse alone, no worker or its journal.
        let temp = tempfile::tempdir().unwrap();
        let settings = Params::open(temp.path(), "d").unwrap();
        let subs = Subscribers::new(&crate::core::SERVICES, Default::default()).unwrap();
        let mut message = capnp::message::Builder::new_default();
        message
            .init_root::<car_state::Builder<'_>>()
            .set_gear_shifter(car_state::GearShifter::Drive);
        let cs = message
            .get_root_as_reader::<car_state::Reader<'_>>()
            .unwrap();
        let mut bench = Bench::new();
        let direction = bench.k.request(cs, 10., true, &subs, &settings).unwrap();
        assert!(bench.k.worker.is_none() && bench.k.record.is_none());
        assert_eq!(direction, 0);
    }
}
