//! Opt-in Hyundai CAN-FD SPAS indicator session with acknowledged ECU handoff.
//! Port of carrot's `opendbc/car/hyundai/spas.py`.
//!
//! No vehicle-name allowlist: exact ECAN contracts and advancing stock counters
//! are required. All timing is monotonic seconds. No sockets, params or threads.
use openpilot_can::Frame;
use std::collections::BTreeMap;

pub const SPAS: [(u32, usize); 2] = [(0x165, 24), (0x16a, 32)];
pub const APRK: u32 = 0x7b1;
pub const RESPONSE: u32 = 0x7b9;
pub const EXTENDED: [u8; 8] = [0x02, 0x10, 0x03, 0, 0, 0, 0, 0];
pub const PATCH_DISABLE: [u8; 8] = [0x03, 0x28, 0x83, 0x01, 0, 0, 0, 0];
/// Communication control disable, requesting a positive acknowledgement.
pub const DISABLE: [u8; 8] = [0x03, 0x28, 0x03, 0x01, 0, 0, 0, 0];
pub const ENABLE: [u8; 8] = [0x03, 0x28, 0x00, 0x01, 0, 0, 0, 0];
pub const DEFAULT: [u8; 8] = [0x02, 0x10, 0x01, 0, 0, 0, 0, 0];
pub const PRESENT: [u8; 8] = [0x02, 0x3e, 0x80, 0, 0, 0, 0, 0];

fn size(address: u32) -> Option<usize> {
    SPAS.iter()
        .find_map(|(a, size)| (*a == address).then_some(*size))
}

fn crc16_xmodem(mut crc: u16, byte: u8) -> u16 {
    crc ^= u16::from(byte) << 8;
    for _ in 0..8 {
        crc = if crc & 0x8000 != 0 {
            (crc << 1) ^ 0x1021
        } else {
            crc << 1
        };
    }
    crc
}

pub fn checksum(address: u32, data: &[u8]) -> u16 {
    let mut crc = 0;
    for &b in data.iter().skip(2) {
        crc = crc16_xmodem(crc, b);
    }
    for b in (address as u16).to_le_bytes() {
        crc = crc16_xmodem(crc, b);
    }
    crc ^ if data.len() == 24 { 0x819d } else { 0x9f5b }
}

/// Both SPAS messages have their exact lengths, as `size` reports them.
pub fn compatible_with(size: impl Fn(u32) -> Option<usize>) -> bool {
    SPAS.iter()
        .all(|(address, expected)| size(*address) == Some(*expected))
}

/// Neither SPAS message exists: a car without APRK (HDA1). Only the parked
/// no-stock trial (CanfdBlinkerTest 19/20) can run on it; the acknowledged
/// session needs stock frames and never starts.
pub fn absent_with(size: impl Fn(u32) -> Option<usize>) -> bool {
    SPAS.iter().all(|(address, _)| size(*address).is_none())
}

/// SPAS2 direction during a no-stock trial of `length` seconds. With no
/// stock APRK nothing returns BLINKER_CONTROL to 0, and the body controller
/// flashes the previously seen direction once on the next start (owner's
/// IONIQ 5 PE, 2026-11-16: right-then-left, left-then-right). Lead and end
/// with 0.2 s of zero frames, as a stock APRK would send.
pub fn solo_direction(
    elapsed: f64,
    length: f64,
    direction: Option<Direction>,
) -> Option<Direction> {
    if (SOLO_ZERO..length - SOLO_ZERO).contains(&elapsed) {
        direction
    } else {
        None
    }
}
const SOLO_ZERO: f64 = 0.2;

/// Panda (phase 11) revokes a driving lease at 30 s.
pub const SOLO_DRIVE_MAX: f64 = 29.5;
const SOLO_TAIL: f64 = 0.3;
/// Panda: a 0.5 s tail from its revocation, then 1 s before the next lease.
const SOLO_COOLDOWN: f64 = 1.5;
/// A lane change (or an input) may drop out this long without ending the
/// lease; a driver's lever, a side change or the limit end it at once.
const SOLO_GRACE: f64 = 0.3;

/// A turn lamp outlives the turn desire while the wheel is still turned this
/// far toward it, as a lever self-cancels only once the wheel comes back.
pub const HOLD_WHEEL_DEG: f64 = 45.;
/// Below this, with lateral control paused, the car is waiting (red light).
pub const HOLD_STOP_SPEED: f64 = 1.5;
/// Longest wait a stopped car keeps signalling for.
pub const HOLD_STOP_MAX: f64 = 120.;

/// Keeps the solo lamp lit after the model's lane change or turn desire
/// drops while the maneuver is not over (route 00000ccf): the car stopped at
/// a light in the turn lane (lateral control, and with it the desire, pauses
/// at a standstill), or the wheel still turned into the turn after the
/// navigation's turn point has passed. Never starts a lamp on its own.
#[derive(Debug)]
pub struct SignalHold {
    held: Option<(Direction, f64)>,
    /// A hold may begin only this soon after the model's desire was last
    /// seen (the desire and the lateral pause need not land on one frame).
    seed_until: f64,
}

impl Default for SignalHold {
    fn default() -> Self {
        Self {
            held: None,
            seed_until: f64::NEG_INFINITY,
        }
    }
}

impl SignalHold {
    /// `model`: the desire's direction. `lit`: the side being lit now.
    /// `stopped`: engaged, lateral paused, below `HOLD_STOP_SPEED`. `wheel`:
    /// steering angle, degrees, left positive. `driver`: lever or hazard.
    /// Returns the direction to light and whether it is a stopped hold.
    pub fn update(
        &mut self,
        now: f64,
        model: Option<Direction>,
        lit: Option<Direction>,
        stopped: bool,
        wheel: f64,
        driver: bool,
    ) -> (Option<Direction>, bool) {
        if driver {
            self.held = None;
            self.seed_until = f64::NEG_INFINITY;
            return (model, false);
        }
        if model.is_some() {
            self.held = None;
            self.seed_until = now + SOLO_GRACE;
            return (model, false);
        }
        let seed = lit
            .filter(|_| now < self.seed_until)
            .map(|side| (side, now));
        let Some((side, since)) = self.held.or(seed) else {
            return (None, false);
        };
        if now - since >= HOLD_STOP_MAX {
            self.held = None;
            self.seed_until = f64::NEG_INFINITY;
            return (None, false);
        }
        let turned = match side {
            Direction::Left => wheel > HOLD_WHEEL_DEG,
            Direction::Right => wheel < -HOLD_WHEEL_DEG,
        };
        if stopped || turned {
            self.held = Some((side, since));
            (Some(side), stopped)
        } else {
            self.held = None;
            (None, false)
        }
    }
}

/// Driving SPAS indicator for a car with no stock SPAS sender: the lamp
/// follows an automatic lane change until it completes, then ends with
/// zero-direction frames (see `solo_direction`).
#[derive(Default, Debug)]
pub struct SoloDrive {
    side: Option<Direction>,
    started: f64,
    tail_until: f64,
    cooldown_until: f64,
    next: f64,
    counter: [u8; 2],
    /// A lease reached SOLO_DRIVE_MAX; wait for the lane change to end.
    expired: bool,
    lost_since: Option<f64>,
    pub status: &'static str,
    /// Why the last lease ended.
    pub ended: &'static str,
}

impl SoloDrive {
    /// `want`: the lane change direction while one is under way. `allowed`:
    /// fresh, healthy inputs (`reason` says which failed). `driver`: the
    /// driver's lever or hazard, which ends a lease at once. Returns the side
    /// of a newly started lease (to record lamp ownership) and the frames.
    pub fn update(
        &mut self,
        now: f64,
        want: Option<Direction>,
        allowed: bool,
        driver: bool,
        reason: &'static str,
        bus: u8,
    ) -> (Option<Direction>, Vec<Frame>) {
        if want.is_none() {
            self.expired = false;
        }
        let go = allowed && !driver && want.is_some() && !self.expired;
        let mut started = None;
        if let Some(side) = self.side {
            let timed_out = now - self.started >= SOLO_DRIVE_MAX;
            let switched = want.is_some() && want != Some(side);
            if go && want == Some(side) && !timed_out {
                self.lost_since = None;
            } else {
                let since = *self.lost_since.get_or_insert(now);
                if driver || timed_out || switched || now - since >= SOLO_GRACE {
                    self.expired |= timed_out;
                    self.ended = if driver {
                        "driver"
                    } else if timed_out {
                        "limit"
                    } else if switched {
                        "side"
                    } else {
                        reason
                    };
                    self.side = None;
                    self.lost_since = None;
                    self.tail_until = now + SOLO_TAIL;
                    self.cooldown_until = self.tail_until + SOLO_COOLDOWN;
                    self.status = "tail";
                }
            }
        } else if go && now >= self.cooldown_until {
            self.side = want;
            self.started = now;
            self.next = now;
            self.lost_since = None;
            self.status = "active";
            started = want;
        }
        if self.side.is_none() && now >= self.tail_until {
            if self.status == "tail" {
                self.status = "idle";
            }
            return (started, Vec::new());
        }
        if now < self.next {
            return (started, Vec::new());
        }
        // At least 20 ms apart: Panda refuses frames closer than 15 ms, and
        // USB batching can bring two closer together than they were sent.
        self.next = now + 0.02;
        let frames = SPAS
            .iter()
            .enumerate()
            .map(|(i, (address, _))| {
                let counter = self.counter[i];
                self.counter[i] = counter.wrapping_add(1);
                frame(*address, counter, self.side, bus)
            })
            .collect();
        (started, frames)
    }

    /// The side of the open lease.
    pub fn side(&self) -> Option<Direction> {
        self.side
    }

    /// Let a lease that reached `SOLO_DRIVE_MAX` start again after its
    /// cooldown (a long wait at a light), instead of waiting for `want` to end.
    pub fn renew(&mut self) {
        self.expired = false;
    }

    /// Sending: a lease or its tail.
    pub fn busy(&self) -> bool {
        self.side.is_some() || self.status == "tail"
    }
}

/// Both SPAS messages exist on `bus` with their exact lengths.
pub fn compatible(fingerprint: &BTreeMap<u8, BTreeMap<u32, usize>>, bus: u8) -> bool {
    SPAS.iter().all(|(address, size)| {
        fingerprint
            .get(&bus)
            .and_then(|messages| messages.get(address))
            == Some(size)
    })
}

/// carrot 9f212fae5 `stalks.py`: the classic lever and the Carnival one.
pub const CLASSIC_STALK: u32 = 0x3c1;
pub const ALT_STALK: u32 = 0x417;

/// carrot `stalk_address`: the independent lever input, bound at fingerprint
/// time (never switched during an output request).
pub fn stalk_address(size: impl Fn(u32) -> Option<usize>) -> Option<u32> {
    [CLASSIC_STALK, ALT_STALK]
        .into_iter()
        .find(|&address| size(address) == Some(8))
}

/// carrot `decode_stalk`: `(direction mask, one-touch mask)`, `None` for an
/// invalid frame. 0x417 uses the same CRC8 (poly 0x1D) with xor-out 0x30.
pub fn decode_stalk(address: u32, data: &[u8]) -> Option<(u8, u8)> {
    if data.len() != 8 {
        return None;
    }
    let xor = match address {
        CLASSIC_STALK => 0,
        ALT_STALK => 0x55,
        _ => return None,
    };
    if data[0] != super::spas_signals::lever_crc(&data[1..]) ^ xor {
        return None;
    }
    if address == ALT_STALK {
        let direction = u8::from(data[5] & 4 != 0) | (u8::from(data[5] & 16 != 0) << 1);
        let tap = u8::from(data[7] & 1 != 0) | (u8::from(data[7] & 4 != 0) << 1);
        if tap & !direction != 0 {
            return None;
        }
        Some((direction, tap))
    } else {
        let direction = u8::from(data[3] & 0x40 != 0) | (u8::from(data[4] & 1 != 0) << 1);
        let tap = u8::from(data[4] & 0x10 != 0) | (u8::from(data[4] & 0x40 != 0) << 1);
        Some((direction, tap))
    }
}

/// carrot `kick_compatible`: panda's Kick output uses ECAN0/ACAN1 on the
/// camera-SCC harness, and an independent, recognized lever input (0x3C1 or,
/// carrot 9f212fae5, 0x417) is required for driver priority.
pub fn kick_compatible_with(
    size: impl Fn(u32) -> Option<usize>,
    bus: u8,
    camera_scc: bool,
) -> bool {
    camera_scc && bus % 4 == 0 && compatible_with(&size) && stalk_address(&size).is_some()
}

/// No stock SPAS sender at all on ECAN (no APRK: Niro HEV 2nd gen, the
/// owner's IONIQ 5 PE). The lever is not used on this path.
pub fn kick_no_stock_with(
    size: impl Fn(u32) -> Option<usize>,
    bus: u8,
    camera_scc: bool,
) -> bool {
    camera_scc && bus.is_multiple_of(4) && absent_with(&size)
}

/// The Kick's stock SPAS contract with no 0x3C1 lever message at all on
/// ECAN (Tucson HDA1). A 0x3C1 of any other size is not this case.
pub fn kick_no_lever_with(
    size: impl Fn(u32) -> Option<usize>,
    bus: u8,
    camera_scc: bool,
) -> bool {
    // A recognized 0x417 lever makes it the verified-lever Kick instead.
    camera_scc
        && bus.is_multiple_of(4)
        && compatible_with(&size)
        && size(CLASSIC_STALK).is_none()
        && stalk_address(&size).is_none()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    Left,
    Right,
}

pub fn frame(address: u32, counter: u8, direction: Option<Direction>, bus: u8) -> Frame {
    let mut data = vec![0; size(address).unwrap_or(0)];
    if data.len() > 16 {
        data[2] = counter;
    }
    if address == 0x16a {
        data[16] = match direction {
            None => 0,
            Some(Direction::Left) => 0x60,
            Some(Direction::Right) => 0x80,
        };
    }
    if data.len() >= 2 {
        let crc = checksum(address, &data).to_le_bytes();
        data[..2].copy_from_slice(&crc);
    }
    Frame { address, data, bus }
}

#[derive(Clone, Copy, Debug)]
struct Stock {
    stamp: f64,
    counter: i32,
    consecutive: u32,
}
impl Default for Stock {
    fn default() -> Self {
        Self {
            stamp: f64::NEG_INFINITY,
            counter: -1,
            consecutive: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Idle,
    Failed,
    Extended,
    Disable,
    Quiet,
    Active,
    RestoreEnable,
    RestoreDefault,
    RestoreStock,
}
impl State {
    pub fn name(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Failed => "failed",
            Self::Extended => "extended",
            Self::Disable => "disable",
            Self::Quiet => "quiet",
            Self::Active => "active",
            Self::RestoreEnable => "restore_enable",
            Self::RestoreDefault => "restore_default",
            Self::RestoreStock => "restore_stock",
        }
    }
    fn restoring(self) -> bool {
        matches!(
            self,
            Self::RestoreEnable | Self::RestoreDefault | Self::RestoreStock
        )
    }
}

pub struct Session {
    pub bus: u8,
    stock: [Stock; 2],
    pub state: State,
    pub reason: String,
    changed: f64,
    started: f64,
    next_send: f64,
    keepalive: f64,
    duration: f64,
    request: Option<String>,
    previous: Option<String>,
    direction: Option<Direction>,
    counter: u8,
    reply: Option<(f64, Vec<u8>)>,
    last_update: Option<f64>,
    restore_attempts: u32,
    pub restore_ack: bool,
    pub stock_resumed: bool,
    pub stock_direction: Option<u8>,
}

fn index(address: u32) -> Option<usize> {
    SPAS.iter().position(|(a, _)| *a == address)
}

pub struct Update<'a> {
    pub healthy: bool,
    pub request: Option<&'a str>,
    pub direction: Option<Direction>,
    pub duration: f64,
    pub driver_override: bool,
}

impl Session {
    pub fn new(bus: u8) -> Self {
        Self {
            bus,
            stock: [Stock::default(); 2],
            state: State::Idle,
            reason: String::new(),
            changed: 0.,
            started: 0.,
            next_send: 0.,
            keepalive: 0.,
            duration: 300.,
            request: None,
            previous: None,
            direction: None,
            counter: 0,
            reply: None,
            last_update: None,
            restore_attempts: 0,
            restore_ack: false,
            stock_resumed: false,
            stock_direction: None,
        }
    }

    pub fn observe(&mut self, address: u32, bus: u8, data: &[u8], now: f64) {
        if bus != self.bus {
            return;
        }
        if let Some(i) = index(address) {
            let valid = Some(data.len()) == size(address)
                && data.len() >= 3
                && u16::from_le_bytes([data[0], data[1]]) == checksum(address, data);
            if !valid {
                if address == 0x16a {
                    self.stock_direction = None;
                }
                self.stock[i].consecutive = 0;
                if !matches!(self.state, State::Idle | State::Failed) && !self.state.restoring() {
                    self.reason = "stock_contract".into();
                }
                return;
            }
            let st = &mut self.stock[i];
            st.consecutive = if (0. ..0.1).contains(&(now - st.stamp))
                && i32::from(data[2]) == (st.counter + 1).rem_euclid(256)
            {
                (st.consecutive + 1).min(20)
            } else {
                1
            };
            st.stamp = now;
            st.counter = i32::from(data[2]);
            if address == 0x16a {
                self.stock_direction = Some(data[16] >> 5);
            }
            if self.state == State::Active {
                self.reason = "stock_conflict".into();
            }
        } else if address == RESPONSE && data.len() == 8 {
            // Only short positive responses advance the state.
            let n = usize::from(data[0]);
            if (2..=7).contains(&n) {
                self.reply = Some((now, data[1..1 + n].to_vec()));
            }
        }
    }

    /// No stock SPAS sender: neither message valid for 1 s (HDA1 cars
    /// without APRK). Panda's `hyundai_spas_stock_absent` uses the same bound.
    pub fn stock_absent(&self, now: f64) -> bool {
        self.stock
            .iter()
            .all(|s| !(0. ..1.).contains(&(now - s.stamp)))
    }

    /// Advancing CRC-valid frames in a row of stock `address`.
    pub fn stock_consecutive(&self, address: u32) -> u32 {
        index(address).map_or(0, |i| self.stock[i].consecutive)
    }

    /// A stale stock frame breaks its run (carrot `stock[address].consecutive = 0`).
    pub fn break_stock(&mut self, address: u32) {
        if let Some(i) = index(address) {
            self.stock[i].consecutive = 0;
        }
    }

    pub fn stock_ready(&self, now: f64) -> bool {
        self.stock
            .iter()
            .all(|s| s.consecutive >= 10 && (0. ..0.1).contains(&(now - s.stamp)))
    }

    fn acknowledged(&self, prefix: &[u8]) -> bool {
        self.reply
            .as_ref()
            .is_some_and(|(at, body)| self.changed <= *at && body.starts_with(prefix))
    }

    fn enter(&mut self, state: State, now: f64) {
        self.state = state;
        self.changed = now;
        self.reply = None;
    }

    fn uds(&self, data: [u8; 8]) -> Frame {
        Frame {
            address: APRK,
            data: data.to_vec(),
            bus: self.bus,
        }
    }

    fn restore(&mut self, now: f64, reason: &str) -> Vec<Frame> {
        self.reason = reason.into();
        self.restore_attempts = 1;
        self.restore_ack = false;
        self.stock_resumed = false;
        self.enter(State::RestoreEnable, now);
        vec![self.uds(ENABLE)]
    }

    pub fn update(&mut self, now: f64, input: Update<'_>) -> Vec<Frame> {
        let continuous = self
            .last_update
            .is_some_and(|last| (0. ..0.2).contains(&(now - last)));
        self.last_update = Some(now);
        let request = input.request.map(str::to_owned);
        let changed_request = request != self.previous;
        self.previous = request.clone();
        let allowed = input.healthy
            && continuous
            && !input.driver_override
            && input.direction.is_some()
            && request
                .as_ref()
                .is_some_and(|r| !r.is_empty() && r.len() <= 100);
        match self.state {
            State::Idle => {
                if changed_request && allowed && self.stock_ready(now) {
                    self.request = request;
                    self.direction = input.direction;
                    self.started = now;
                    self.duration = input.duration.clamp(0.1, 300.);
                    self.reason.clear();
                    self.enter(State::Extended, now);
                    return vec![self.uds(EXTENDED)];
                }
                return Vec::new();
            }
            // No automatic reacquisition after a failed restore; a held
            // request is never replayed.
            State::Failed => return Vec::new(),
            state if state.restoring() => return self.restoring(now),
            _ => {}
        }
        if !allowed
            || request != self.request
            || input.direction != self.direction
            || now - self.started >= self.duration
            || !self.reason.is_empty()
        {
            let reason = if input.driver_override {
                "driver_override".to_owned()
            } else if !self.reason.is_empty() {
                self.reason.clone()
            } else {
                "request_ended".to_owned()
            };
            return self.restore(now, &reason);
        }
        if self
            .reply
            .as_ref()
            .is_some_and(|(at, body)| *at >= self.changed && body.first() == Some(&0x7f))
        {
            return self.restore(now, "ecu_rejected");
        }
        match self.state {
            State::Extended => {
                if self.acknowledged(&[0x50, 0x03]) {
                    self.enter(State::Disable, now);
                    return vec![self.uds(DISABLE)];
                }
                if now - self.changed >= 0.4 {
                    return self.restore(now, "session_timeout");
                }
            }
            State::Disable => {
                if self.acknowledged(&[0x68, 0x03]) {
                    self.enter(State::Quiet, now);
                } else if now - self.changed >= 0.4 {
                    return self.restore(now, "disable_timeout");
                }
            }
            State::Quiet => {
                if now - self.changed >= 0.1 && self.stock.iter().all(|s| now - s.stamp >= 0.1) {
                    self.counter = ((self.stock[1].counter + 1).rem_euclid(256)) as u8;
                    self.enter(State::Active, now);
                    self.next_send = now;
                    self.keepalive = now + 1.;
                } else if now - self.changed >= 0.4 {
                    return self.restore(now, "ecu_not_quiet");
                }
            }
            _ => {}
        }
        if self.state == State::Active {
            let mut sends = Vec::new();
            if now >= self.keepalive {
                sends.push(self.uds(PRESENT));
                self.keepalive = now + 1.;
            }
            if now >= self.next_send {
                for (address, _) in SPAS {
                    sends.push(frame(address, self.counter, self.direction, self.bus));
                }
                self.counter = self.counter.wrapping_add(1);
                self.next_send = now + 0.02;
            }
            return sends;
        }
        Vec::new()
    }

    fn restoring(&mut self, now: f64) -> Vec<Frame> {
        match self.state {
            State::RestoreEnable => {
                if self.acknowledged(&[0x68, 0x00]) || now - self.changed >= 0.4 {
                    self.restore_ack = self.acknowledged(&[0x68, 0x00]);
                    self.enter(State::RestoreDefault, now);
                    return vec![self.uds(DEFAULT)];
                }
            }
            State::RestoreDefault => {
                if self.acknowledged(&[0x50, 0x01]) {
                    self.restore_ack = true;
                    self.enter(State::RestoreStock, now);
                } else if now - self.changed >= 0.4 {
                    self.enter(State::RestoreStock, now);
                }
            }
            _ => {
                if self.stock_ready(now) {
                    self.stock_resumed = true;
                    if self.restore_ack {
                        self.request = None;
                        self.direction = None;
                        self.enter(State::Idle, now);
                        return Vec::new();
                    }
                }
            }
        }
        if now - self.changed >= 1. {
            if self.restore_attempts >= 3 {
                self.enter(State::Failed, now);
                self.reason = "restore_unconfirmed".into();
            } else {
                self.restore_attempts += 1;
                self.enter(State::RestoreEnable, now);
                return vec![self.uds(ENABLE)];
            }
        }
        Vec::new()
    }

    pub fn started(&self) -> f64 {
        self.started
    }
    /// The counter that follows each stock frame's last received counter.
    pub fn next_counters(&self) -> [u8; 2] {
        self.stock.map(|s| ((s.counter + 1).rem_euclid(256)) as u8)
    }
    pub fn request(&self) -> Option<&str> {
        self.request.as_deref()
    }
    pub fn direction(&self) -> Option<Direction> {
        self.direction
    }
    #[cfg(test)]
    fn set_started(&mut self, value: f64) {
        self.started = value;
    }
}

/// Contributor wire sequence for the parked patch test; the caller owns the
/// parked guards. No response or stock-silence condition is added here.
pub struct PatchSequence {
    pub bus: u8,
    state: u8,
    started_frame: u64,
}
impl PatchSequence {
    pub fn new(bus: u8) -> Self {
        Self {
            bus,
            state: 0,
            started_frame: 0,
        }
    }
    pub fn active(&self) -> bool {
        self.state != 0
    }
    pub fn step(
        &mut self,
        controller_frame: u64,
        want: bool,
        make_spas: impl FnOnce(u64) -> Vec<Frame>,
    ) -> Vec<Frame> {
        let uds = |data: [u8; 8]| Frame {
            address: APRK,
            data: data.to_vec(),
            bus: self.bus,
        };
        if !want {
            let sends = if self.state != 0 {
                vec![uds(DEFAULT)]
            } else {
                Vec::new()
            };
            self.state = 0;
            return sends;
        }
        if self.state == 0 {
            self.state = 1;
            self.started_frame = controller_frame;
            return vec![uds(EXTENDED)];
        }
        if self.state == 1 {
            if controller_frame.saturating_sub(self.started_frame) >= 5 {
                self.state = 2;
                return vec![uds(PATCH_DISABLE)];
            }
            return Vec::new();
        }
        let mut sends = if controller_frame.is_multiple_of(100) {
            vec![uds(PRESENT)]
        } else {
            Vec::new()
        };
        if controller_frame.is_multiple_of(2) {
            sends.extend(make_spas(controller_frame));
        }
        sends
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod stalk_tests {
    use super::*;

    fn hex(text: &str) -> Vec<u8> {
        (0..text.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&text[i..i + 2], 16).unwrap())
            .collect()
    }

    /// carrot 9f212fae5 `test_carnival_stalks.py`: stock Carnival RX bytes.
    #[test]
    fn carnival_lever_frames_decode_and_classic_layout_rejects_them() {
        for (data, expected) in [
            ("8210000700000000", (0, 0)),
            ("4f20000700040001", (1, 1)),
            ("3050000700100004", (2, 2)),
            ("2300000700100000", (2, 0)),
            ("8a60000700000000", (0, 0)),
        ] {
            assert_eq!(decode_stalk(ALT_STALK, &hex(data)), Some(expected), "{data}");
            assert_eq!(decode_stalk(CLASSIC_STALK, &hex(data)), None, "{data}");
        }
        let neutral = hex("8210000700000000");
        assert_eq!(decode_stalk(ALT_STALK, &neutral[..7]), None);
        assert_eq!(decode_stalk(0x413, &neutral), None);
        let mut detent = neutral.clone();
        detent[7] = 1;
        detent[0] = super::super::spas_signals::lever_crc(&detent[1..]) ^ 0x55;
        assert_eq!(decode_stalk(ALT_STALK, &detent), None, "a tap needs its direction");
    }

    #[test]
    fn classic_lever_has_priority() {
        let both = |a| match a {
            CLASSIC_STALK | ALT_STALK => Some(8),
            _ => None,
        };
        assert_eq!(stalk_address(both), Some(CLASSIC_STALK));
        let wrong = |a| match a {
            CLASSIC_STALK => Some(24),
            ALT_STALK => Some(32),
            _ => None,
        };
        assert_eq!(stalk_address(wrong), None);
    }
}
