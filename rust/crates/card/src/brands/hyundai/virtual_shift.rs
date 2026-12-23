//! Virtual gears on the regen paddles (`VirtualShiftTest`, 0 = off by default).
//!
//! Both paddles held for half a second switch the engine mode on, in D, and off
//! again. Both tapped change between D, where the gearbox shifts by itself
//! (`Gearbox::automatic`, in the revs of `VirtualShiftRange`), and the paddles.
//! One paddle shifts at once; out of D it only borrows the gearbox (`Who`). The
//! gear and the revs go to carState (virtualGear, virtualRpm and so on) for the
//! screen and the sound, and the paddles are no longer PaddleMode's. While
//! openpilot is engaged it drives as in Carrot cruise, with these differences:
//! - Foot off: it never pushes and slows at least as this engine would
//!   (`HyundaiJerk::check_cruise`). Slowing more for a car or a light stays.
//! - A shift is felt because of what a held paddle always did: ACCMode 0 while it
//!   is down and 0.3 s on (`paddle_hold`). The car falls back to its own regen
//!   and is caught again. That needs i-PEDAL. D makes the same gap by itself, for
//!   every upshift.
//! - The cluster warns about a paddle that it sees while SCC is on. Cut within 5 ms
//!   it did in 17 % of the presses, 10 ms later in 55 %, never cut in 74 %, and with
//!   SCC off in none of 80 (12-22 and 12-23). So the car does not get to see them:
//!   panda sends each such frame again at once without the paddle (`hides_paddles`),
//!   and takes a warning that comes all the same back in the same way
//!   (`CANFD_HIDE_PADDLES`). `controller_fd` still cuts SCC at once.
//! - Gas down: two ways to make a paddle's upshift felt take turns (`Kind`), and
//!   SCC is off at the redline.
//!
//! Without openpilot engaged there is only the screen and the sound. The mode is
//! off at start-up and with the setting off. It goes on in any gear and stays on
//! through all of them: the owner first tried it in P (12-22). In P and N the
//! pedal revs the engine freely, which the car itself ignores there. A car
//! without 0x1CF paddles behind a camera SCC never gets past `supported`.
use super::{
    config::CarConfig,
    flags as f,
    lead::Lead,
    parameters::setting_int,
    state::State,
    state_fields::float32,
    virtual_engine::{self as engine, Gearbox},
    Error,
};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::{
    car_control,
    car_state::{self, button_event::Type, GearShifter},
};
use openpilot_engine_sound::gears::Gears;
use openpilot_params::Params;

/// Cycles (10 ms) a paddle still counts as pressed after its bit is gone. Fast taps
/// are only 0.06 to 0.13 s apart (12-16, 12-22), so a short press ends almost at
/// once. A held one was seen to read 0 for 0.1-0.2 s (11-03, `paddle_hold`).
const TAP_BRIDGE: u8 = 3;
const HOLD_BRIDGE: u8 = 20;
const HOLD: u16 = 30;
/// Cycles between the press edges of two paddles that belong together. The owner's
/// were at most 6 apart in 24 presses (12-22).
const TOGETHER: u16 = 20;
/// Both paddles held this long: the mode goes on or off. Taps were 5 to 34 long.
const LONG: u16 = 50;
/// A paddle in D has the gearbox for this long after the last shift.
const LOAN: u16 = 1000;
/// Below this (km/h) the car stands, and the gearbox takes over again.
const STANDS: f64 = 1.;
/// Cycles D waits from one shift to the next.
const PAUSE: u16 = 50;
/// Cycles the foot has to be on the pedal before D shifts up. The first touch does not
/// say yet how far it goes down, and such a shift was often taken back at once.
const SETTLED: u16 = 50;
/// Of the way to the pedal in one cycle, for D: it follows a push at once, and
/// lifting the foot in 1.5 s, so that letting go does not shift up.
const PUSHED: f64 = 0.2;
const LIFTED: f64 = 0.007;
/// The gap of D's upshift: a paddle tapped for 0.1 s and what follows it.
const GAP: u8 = 40;
/// The car answers a shift about 0.2 s after the press. Only then the revs start
/// to move, and reach the new gear's within `MOVE`.
const ANSWER: u8 = 20;
const MOVE: u8 = 18;
/// Out of gear, rpm in one cycle at most: 0.7 s from idle to the redline and
/// 1.4 s back.
const RISE: f64 = 100.;
const FALL: f64 = 45.;
/// SCC comes back below this once the redline switched it off.
const REDLINE_OUT: f64 = 6500.;

/// The paddles as the steering wheel itself sends them (0x1CF).
struct Wheel {
    bus: u8,
    counter: Option<u8>,
    left: bool,
    right: bool,
    /// 0x10A MOTOR_TORQUE_ESTIMATE (Nm), only for the log line.
    torque: i16,
}

impl Wheel {
    /// Another node on the owner's car presses paddles and buttons too. Its frame
    /// comes right behind the wheel's with the same counter, which the wheel never
    /// repeats, and is not the driver (route 5a, 12-20).
    fn observe(&mut self, packets: &[Packet]) {
        for frame in packets.iter().flat_map(|packet| &packet.frames) {
            if frame.bus != self.bus {
                continue;
            }
            match (frame.address, frame.data.as_slice()) {
                (0x1cf, data) if data.len() == 8 => {
                    let counter = data[1] >> 4;
                    if self.counter != Some(counter) {
                        self.left = data[3] & 0x08 != 0;
                        self.right = data[3] & 0x02 != 0;
                    }
                    self.counter = Some(counter);
                }
                (0x10a, data) if data.len() == 32 => {
                    // 14 bit, two's complement, 0.1 Nm.
                    let raw = i16::from_le_bytes([data[24], data[25] & 0x3f]) << 2;
                    self.torque = (raw >> 2) / 10;
                }
                _ => {}
            }
        }
    }
}

struct Paddle {
    down: u8,
    /// Cycles since the press edge.
    since: u16,
}

impl Paddle {
    const UP: Self = Self {
        down: 0,
        since: u16::MAX,
    };

    /// True on the press edge.
    fn update(&mut self, pressed: bool) -> bool {
        let edge = pressed && self.down == 0;
        self.since = if edge {
            0
        } else {
            self.since.saturating_add(1)
        };
        self.down = match pressed {
            true if self.since > HOLD => HOLD_BRIDGE,
            true => TAP_BRIDGE,
            false => self.down.saturating_sub(1),
        };
        edge
    }
}

/// Who shifts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Who {
    /// D.
    Gearbox,
    /// The driver, who touched a paddle in D: for so many more cycles, or until
    /// the car stands.
    Loan(u16),
    /// The driver, until both paddles are tapped again.
    Driver,
}

struct Sample {
    left: bool,
    right: bool,
    /// The mode is possible: the setting is on.
    on: bool,
    /// P or N.
    free: bool,
    kph: f64,
    /// The pedal, 0 to 1. 0 with the foot off.
    gas: f64,
    /// `VirtualShiftRange`.
    range: u8,
}

/// What happened in this cycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Press {
    None,
    /// Both paddles held: the mode went on or off.
    Both,
    /// Both paddles tapped: from D to the paddles or back.
    Tap,
    Up,
    Down,
    /// The second paddle came: what the first one did is taken back.
    Back,
    /// The engine cannot take this shift.
    Refused,
    /// D shifted.
    Climb,
    Drop,
}

/// Paddles, speed and pedal to mode and gear, one call a cycle.
struct Shifter {
    left: Paddle,
    right: Paddle,
    /// 0 = engine mode off.
    gear: u8,
    who: Who,
    /// `gear` and `who` before the paddle that is down now.
    before: (u8, Who),
    /// Cycles for which both bits have been set; None once both paddles are up.
    both: Option<u16>,
    /// The pedal as D sees it, how long the foot has been on it, and cycles since the
    /// last shift.
    pedal: f64,
    foot: u16,
    rest: u16,
    /// Paddle events kept back until the other paddle can no longer follow.
    waiting: Vec<(bool, Type)>,
    waited: u16,
}

impl Shifter {
    fn new() -> Self {
        Self {
            left: Paddle::UP,
            right: Paddle::UP,
            gear: 0,
            who: Who::Gearbox,
            before: (0, Who::Gearbox),
            both: None,
            pedal: 0.,
            foot: 0,
            rest: 0,
            waiting: Vec::new(),
            waited: 0,
        }
    }

    fn idle(&self) -> bool {
        self.gear == 0 && self.both.is_none() && self.waiting.is_empty()
    }

    fn update(&mut self, sample: &Sample, gearbox: &Gearbox) -> Press {
        if self.left.down == 0 && self.right.down == 0 {
            self.before = (self.gear, self.who);
        }
        let left = self.left.update(sample.left);
        let right = self.right.update(sample.right);
        let down = [self.left.down > 0, self.right.down > 0];
        if !sample.on {
            self.gear = 0;
        }
        let gear = self.gear;
        let press = if let Some(cycles) = self.both {
            self.gesture(cycles, down, sample, gearbox)
        } else if left && down[1] || right && down[0] {
            // One of the two is always a little early: its shift is taken back.
            let early = if left { &self.right } else { &self.left };
            if early.since <= TOGETHER && sample.on {
                (self.gear, self.who) = self.before;
            }
            self.both = Some(1);
            Press::Back
        } else if gear > 0 && (left || right) {
            if self.who != Who::Driver {
                self.who = Who::Loan(LOAN);
            }
            let next = if right {
                gearbox.upshift(sample.kph, gear)
            } else {
                gearbox.downshift(sample.kph, gear)
            };
            self.gear = next.unwrap_or(gear);
            match next {
                None => Press::Refused,
                Some(_) if right => Press::Up,
                Some(_) => Press::Down,
            }
        } else {
            self.automatic(sample, gearbox)
        };
        if gearbox.lugs(sample.kph, self.gear) {
            self.gear -= 1;
        }
        self.rest = if self.gear == gear {
            self.rest.saturating_add(1)
        } else {
            0
        };
        press
    }

    /// Both paddles are down, or were a moment ago.
    fn gesture(
        &mut self,
        cycles: u16,
        down: [bool; 2],
        sample: &Sample,
        gearbox: &Gearbox,
    ) -> Press {
        if down == [false; 2] {
            self.both = None;
            if cycles >= LONG || self.gear == 0 {
                return Press::None;
            }
            self.who = match self.who {
                Who::Gearbox => Who::Driver,
                Who::Loan(_) | Who::Driver => Who::Gearbox,
            };
            return Press::Tap;
        }
        // Only while both bits are set: a bridged tap must not become a long press.
        // On to one more than `LONG`, for one switch a press.
        let held = (cycles + u16::from(sample.left && sample.right)).min(LONG + 1);
        self.both = Some(held);
        if held != LONG || held == cycles {
            return Press::None;
        }
        self.who = Who::Gearbox;
        self.gear = if self.gear == 0 && sample.on {
            gearbox.entry_gear(sample.kph)
        } else {
            0
        };
        Press::Both
    }

    /// No paddle: D shifts, and takes a borrowed gearbox back.
    fn automatic(&mut self, sample: &Sample, gearbox: &Gearbox) -> Press {
        let change = sample.gas - self.pedal;
        self.pedal += change * if change > 0. { PUSHED } else { LIFTED };
        self.foot = if sample.gas > 0. {
            self.foot.saturating_add(1)
        } else {
            0
        };
        if let Who::Loan(cycles) = self.who {
            self.who = match cycles.saturating_sub(1) {
                0 => Who::Gearbox,
                _ if sample.kph < STANDS => Who::Gearbox,
                cycles => Who::Loan(cycles),
            };
        }
        if self.gear == 0 || self.who != Who::Gearbox || sample.free || self.rest < PAUSE {
            return Press::None;
        }
        let (gear, foot) = (self.gear, self.foot > SETTLED);
        self.gear = gearbox.automatic(sample.kph, gear, self.pedal, foot, sample.range);
        match self.gear.cmp(&gear) {
            std::cmp::Ordering::Greater => Press::Climb,
            std::cmp::Ordering::Less => Press::Drop,
            std::cmp::Ordering::Equal => Press::None,
        }
    }

    /// The paddle events that still reach PaddleMode: none in the engine mode or
    /// of a both-paddle press, else each one 0.2 s later. Without the wait the
    /// first paddle of the pair would already stop or switch off the cruise.
    fn pass(&mut self, events: Vec<(bool, Type)>) -> Vec<(bool, Type)> {
        if self.gear > 0 || self.both.is_some() {
            self.waiting.clear();
            return Vec::new();
        }
        if self.waiting.is_empty() {
            self.waited = 0;
        }
        self.waiting.extend(events);
        self.waited = self.waited.saturating_add(1);
        if self.waited > TOGETHER {
            std::mem::take(&mut self.waiting)
        } else {
            Vec::new()
        }
    }
}

/// A paddle's upshift with the gas down: SCC then only says "override" and the
/// pedal drives. Two ways to make it felt take turns, from A at every start of the
/// mode. In 41 upshifts with a still pedal (12-22 and 12-23) both jolted by 0.2 to
/// 1.6 m/s2 and had 75 to 94 % of the torque back after 2 s. A third, 0.3 s of ACCMode
/// 1 with -1.5 m/s2 and no gap, was hardly felt and is gone. D only makes A, which
/// asks the car for nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    /// The held-paddle gap, then override again.
    A = 1,
    /// The gap, then 0.4 s of ACCMode 1 asking for the acceleration from before.
    B = 2,
}

impl Kind {
    fn next(self) -> Self {
        match self {
            Self::A => Self::B,
            Self::B => Self::A,
        }
    }
}

const PUSH: std::ops::RangeInclusive<f64> = 0.3..=1.2;
const PUSH_CYCLES: u16 = 40;
/// B gives up if the paddle keeps SCC away this long after the press.
const PUSH_LATE: u16 = 100;
const PUSH_KPH: f64 = 100.;
/// How far the pedal may come up against the press before the push ends.
const PUSH_GAS: f64 = 0.05;
/// The letter stays on the screen and the car is watched this long.
const TRIAL_CYCLES: u16 = 200;

struct Trial {
    kind: Kind,
    /// D made this shift. It is measured for the log; the letter is not shown.
    gearbox: bool,
    /// Cycles since the press, and cycles with a request.
    cycles: u16,
    asked: u16,
    /// Why no request follows any more.
    end: Option<&'static str>,
    gas: f64,
    accel: f64,
    note: String,
    /// Acceleration and torque: at the press, lowest within 1 s, after 1.5 s.
    low: (f64, i16),
    later: (f64, i16),
    torque: i16,
}

/// What the rest of the car says in this cycle.
struct Situation<'a> {
    engaged: bool,
    /// The pedal, 0 to 1. 0 with the foot off.
    gas: f64,
    brake: bool,
    kph: f64,
    accel: f64,
    planner: f64,
    fcw: bool,
    /// Both leads of a fresh, valid radarState (vision leads included).
    leads: Option<&'a [Lead]>,
    /// The held-paddle gap is over.
    paddles_up: bool,
}

/// More than a second of travel away and more than four seconds to contact.
fn room(lead: &Lead, kph: f64) -> bool {
    !lead.status || (lead.d_rel > kph / 3.6 && lead.d_rel > 4. * (-lead.v_rel).max(0.))
}

impl Trial {
    /// Why B may not push, or not any longer. Every limit is checked in every
    /// cycle; the first one that fails ends the push for good.
    fn no_push(&self, i: &Situation<'_>) -> Option<&'static str> {
        [
            (self.asked < PUSH_CYCLES, "done"),
            (self.asked > 0 || self.cycles <= PUSH_LATE, "late"),
            (i.gas >= self.gas - PUSH_GAS, "pedal up"),
            // Only at the press: with the gas down the planner's target follows
            // aEgo (6b seg 3, 54 seg 50), so a good shift shock turns it negative
            // and it says nothing about a lead.
            (self.cycles > 1 || i.planner >= 0., "planner"),
            (!i.fcw, "fcw"),
            (i.kph <= PUSH_KPH, "speed"),
            (i.leads.is_some(), "radar"),
            (
                i.leads
                    .is_none_or(|leads| leads.iter().all(|lead| room(lead, i.kph))),
                "lead",
            ),
        ]
        .into_iter()
        .find_map(|(ok, reason)| (!ok).then_some(reason))
    }

    /// The acceleration to ask for in this cycle.
    fn update(&mut self, i: &Situation<'_>, redline: bool, torque: i16) -> Option<f64> {
        self.cycles += 1;
        if self.cycles <= 100 {
            self.low = (self.low.0.min(i.accel), self.low.1.min(torque));
        }
        if self.cycles <= 150 {
            self.later = (i.accel, torque);
        }
        if self.end.is_some() {
            return None;
        }
        self.end = [
            (i.engaged, "cruise off"),
            (!i.brake, "brake"),
            (i.gas > 0., "foot off"),
            (!redline, "redline"),
        ]
        .into_iter()
        .find_map(|(ok, reason)| (!ok).then_some(reason))
        .or_else(|| match self.kind {
            Kind::A => i.paddles_up.then_some("done"),
            Kind::B => self.no_push(i),
        });
        let request = match self.kind {
            _ if self.end.is_some() => None,
            Kind::A => None,
            Kind::B => i
                .paddles_up
                .then(|| self.accel.clamp(*PUSH.start(), *PUSH.end())),
        };
        self.asked += u16::from(request.is_some());
        request
    }

    /// A push that was not allowed to start felt like A, and the screen says so.
    fn letter(&self) -> Kind {
        if self.kind == Kind::B && self.end.is_some() && self.asked == 0 {
            Kind::A
        } else {
            self.kind
        }
    }

    fn report(&self) -> String {
        format!(
            "trial={:?}{} {} accel={:+.2} low={:+.2} later={:+.2} torque={}/{}/{} asked={} end={}",
            self.kind,
            if self.gearbox { " D" } else { "" },
            self.note,
            self.accel,
            self.low.0,
            self.later.0,
            self.torque,
            self.low.1,
            self.later.1,
            self.asked,
            self.end.unwrap_or("next shift"),
        )
    }
}

/// What the cruise message has to do differently in this cycle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Orders {
    /// ACCMode 0 at the redline.
    pub cut: bool,
    /// ACCMode 1 with this acceleration against the pressed pedal.
    pub request: Option<f64>,
}

pub struct VirtualShift {
    supported: bool,
    on: bool,
    refresh: u8,
    shifter: Shifter,
    gearbox: Gearbox,
    range: u8,
    wheel: Wheel,
    /// The gap is D's own: no paddle is down.
    own_gap: bool,
    /// The revs shown in the last cycle, how far they are still away from those of
    /// the gear, and for how many cycles.
    rpm: f64,
    away: (f64, u8),
    /// P or N in the last cycle.
    free: bool,
    kph: f64,
    /// openpilot was engaged in the last cycle.
    engaged: bool,
    redline: bool,
    next: Kind,
    trial: Option<Trial>,
    logged: (u8, bool),
}

impl VirtualShift {
    pub fn new(config: &CarConfig) -> Self {
        Self {
            supported: config.flags & f::CANFD != 0
                && config.flags & f::CAMERA_SCC != 0
                && config.longitudinal
                && config.button_message() == "CRUISE_BUTTONS",
            on: false,
            refresh: 0,
            shifter: Shifter::new(),
            gearbox: Gearbox::default(),
            range: 1,
            wheel: Wheel {
                bus: config.bus.ecan,
                counter: None,
                left: false,
                right: false,
                torque: 0,
            },
            own_gap: false,
            rpm: 0.,
            away: (0., 0),
            free: false,
            kph: 0.,
            engaged: false,
            redline: false,
            next: Kind::A,
            trial: None,
            logged: (0, false),
        }
    }

    /// The engine mode is on.
    pub fn active(&self) -> bool {
        self.shifter.gear > 0
    }

    /// The car must not see the paddles now: here they shift gears, and while SCC is on
    /// it answers each with a warning in the cluster. Also while both are down, so that
    /// the end of a long press is not one for the car. With the mode off they stay the
    /// car's, in cruise too: the left one held is its own strong regen. There panda only
    /// takes the warning back.
    pub fn hides_paddles(&self) -> bool {
        self.on && (self.active() || self.shifter.both.is_some())
    }

    /// Deceleration (m/s2, positive) openpilot adds with the foot off.
    pub fn engine_brake(&self) -> Option<f64> {
        self.active()
            .then(|| self.gearbox.brake(self.kph, self.shifter.gear))
    }

    pub fn observe(&mut self, packets: &[Packet]) {
        if self.supported {
            self.wheel.observe(packets);
        }
    }

    /// Screen and sound read the same revs, so the glide of a shift is made here.
    /// `free`: P or N, where the engine turns only itself.
    fn revs(&mut self, before: u8, pressed: bool, free: bool, gas: f64) -> f64 {
        let gear = self.shifter.gear;
        let engages = std::mem::replace(&mut self.free, free) && !free;
        if gear == 0 {
            return 0.;
        }
        if free {
            let revs = self.rpm.max(engine::IDLE);
            return revs + ((engine::free_rpm(gas) - revs) * 0.1).clamp(-FALL, RISE);
        }
        let target = self.gearbox.rpm(self.kph, gear, gas);
        if before == 0 {
            self.away = (0., 0);
        } else if gear != before || engages {
            let wait = if pressed { ANSWER } else { 0 };
            self.away = (self.rpm - target, MOVE + wait);
        }
        self.away.1 = self.away.1.saturating_sub(1);
        target + self.away.0 * f64::from(self.away.1.min(MOVE)) / f64::from(MOVE)
    }

    fn orders(&mut self, i: &Situation<'_>) -> Orders {
        let revs = self.gearbox.wheel_rpm(self.kph, self.shifter.gear);
        self.engaged = i.engaged;
        self.redline = self.active()
            && i.engaged
            && i.gas > 0.
            && (revs >= engine::REDLINE || (self.redline && revs >= REDLINE_OUT));
        let (redline, torque) = (self.redline, self.wheel.torque);
        Orders {
            cut: redline,
            request: self
                .trial
                .as_mut()
                .and_then(|trial| trial.update(i, redline, torque)),
        }
    }
}

/// The speed the car shows, but without its whole-km/h steps.
fn shown_kph(cs: car_state::Reader<'_>) -> f64 {
    let ratio = f64::from(cs.get_v_clu_ratio());
    f64::from(cs.get_v_ego()) * 3.6 / if ratio > 0.5 { ratio } else { 1. }
}

/// `VirtualShiftGears`; without one, or with a wrong one, the Avante N's.
fn gearbox(settings: &Params) -> Result<Gearbox, Error> {
    let text = settings.get("VirtualShiftGears")?.unwrap_or_default();
    let gears = std::str::from_utf8(&text).ok().and_then(Gears::parse);
    Ok(gears.as_ref().map(Gearbox::new).unwrap_or_default())
}

fn log(state: &mut State, message: &str) {
    state.inputs.diagnostics.logs.push(crate::core::VehicleLog {
        level: crate::query::DiagnosticLevel::Info,
        message: format!("hyundai_virtual_shift {message}"),
    });
}

/// After the button events of the cycle: sets the virtual fields of carState and
/// returns the events that remain for the cruise.
pub fn update(
    state: &mut State,
    mut ret: car_state::Builder<'_>,
    events: Vec<(bool, Type)>,
) -> Result<Vec<(bool, Type)>, Error> {
    if !state.virtual_shift.supported {
        return Ok(events);
    }
    let shift = &mut state.virtual_shift;
    if shift.refresh == 0 {
        shift.on = setting_int(&state.settings, "VirtualShiftTest")? > 0;
        if shift.on {
            shift.gearbox = gearbox(&state.settings)?;
        }
    }
    // Five times a second: the gap button changes it (`carrot_command`).
    if shift.on && shift.refresh % 20 == 0 {
        let text = state.settings.get("VirtualShiftRange")?.unwrap_or_default();
        let range = std::str::from_utf8(&text)
            .ok()
            .and_then(|text| text.trim().parse().ok());
        shift.range = range.map_or(1, |range: u8| range.min(2));
    }
    shift.refresh = (shift.refresh + 1) % 100;
    if !shift.on && shift.shifter.idle() {
        // Exactly as without this module, apart from the paddles' memory.
        shift.shifter.left.update(shift.wheel.left);
        shift.shifter.right.update(shift.wheel.right);
        return Ok(events);
    }
    let cs = ret.reborrow_as_reader();
    let (kph, gas) = (shown_kph(cs), f64::from(cs.get_gas()));
    let lever = cs.get_gear_shifter()?;
    let free = matches!(lever, GearShifter::Park | GearShifter::Neutral);
    shift.kph = kph;
    let before = shift.shifter.gear;
    let foot = cs.get_gas_pressed();
    let sample = Sample {
        left: shift.wheel.left,
        right: shift.wheel.right,
        on: shift.on,
        free,
        kph,
        gas: if foot { gas } else { 0. },
        range: shift.range,
    };
    let press = shift.shifter.update(&sample, &shift.gearbox);
    let gear = shift.shifter.gear;
    let auto = gear > 0 && shift.shifter.who == Who::Gearbox;
    let felt = matches!(press, Press::Up | Press::Down | Press::Climb);
    shift.rpm = shift.revs(before, felt, free, gas);
    let rpm = shift.rpm;
    shift.own_gap &= state.paddle_hold > 0 && state.paddle == 0;
    if shift.own_gap && !foot {
        // Off the pedal the cruise may have to brake at once.
        state.paddle_hold = 0;
    }
    let mut report = None;
    match press {
        Press::None | Press::Refused => {}
        Press::Back => {
            // Its trial was none, and that way still has its turn.
            if let Some(trial) = shift.trial.take_if(|trial| trial.cycles <= TOGETHER) {
                shift.next = trial.kind;
            }
        }
        Press::Both => {
            shift.next = Kind::A;
            report = shift.trial.take();
        }
        Press::Tap | Press::Drop => report = shift.trial.take(),
        Press::Up | Press::Down | Press::Climb => {
            report = shift.trial.take();
            let climb = press == Press::Climb;
            if (climb || press == Press::Up) && shift.engaged && foot {
                let kind = if climb { Kind::A } else { shift.next };
                let accel = f64::from(cs.get_a_ego());
                let torque = shift.wheel.torque;
                shift.trial = Some(Trial {
                    kind,
                    gearbox: climb,
                    cycles: 0,
                    asked: 0,
                    end: None,
                    gas,
                    accel,
                    note: format!("gear={gear} kph={kph:.1} gas={:.0}", gas * 100.),
                    low: (accel, torque),
                    later: (accel, torque),
                    torque,
                });
                if climb {
                    // With the foot down SCC only overrides: no braking is lost.
                    state.paddle_hold = state.paddle_hold.max(GAP);
                    shift.own_gap = true;
                } else {
                    shift.next = kind.next();
                }
            }
        }
    }
    let over = gear == 0 || lever != GearShifter::Drive;
    if shift
        .trial
        .as_ref()
        .is_some_and(|trial| over || trial.cycles >= TRIAL_CYCLES)
    {
        report = shift.trial.take();
    }
    let letter = match &shift.trial {
        Some(trial) if !trial.gearbox => trial.letter() as u8,
        _ => 0,
    };
    let (paddles, mut events): (Vec<_>, Vec<_>) = events
        .into_iter()
        .partition(|(_, kind)| matches!(kind, Type::PaddleLeft | Type::PaddleRight));
    events.extend(shift.shifter.pass(paddles));
    let changed = (gear, auto) != shift.logged;
    shift.logged = (gear, auto);
    let (engaged, range) = (shift.engaged, shift.range);
    if changed {
        let gas = gas * 100.;
        log(
            state,
            &format!(
                "gear={gear} rpm={rpm:.0} kph={kph:.1} gas={gas:.0} engaged={engaged} auto={auto} range={range}"
            ),
        );
    }
    if let Some(trial) = report {
        log(state, &trial.report());
    }
    ret.set_virtual_gear(gear);
    ret.set_virtual_rpm(float32(rpm)?);
    ret.set_virtual_shift_trial(letter);
    ret.set_virtual_shift_auto(auto);
    ret.set_virtual_shift_range(range);
    Ok(events)
}

/// Once a control cycle, before the cruise message is built. `leads`: `None`
/// without a fresh, valid radarState.
pub fn orders(
    state: &mut State,
    cc: car_control::Reader<'_>,
    leads: Option<&[Lead]>,
) -> Result<Orders, Error> {
    if !state.virtual_shift.active() {
        state.virtual_shift.engaged = cc.get_enabled();
        state.virtual_shift.redline = false;
        return Ok(Orders::default());
    }
    let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
    let situation = Situation {
        engaged: cc.get_enabled(),
        gas: if cs.get_gas_pressed() {
            f64::from(cs.get_gas())
        } else {
            0.
        },
        brake: cs.get_brake_pressed(),
        kph: state.virtual_shift.kph,
        accel: f64::from(cs.get_a_ego()),
        planner: f64::from(cc.get_actuators()?.get_a_target()),
        fcw: cc.get_hud_control()?.get_visual_alert()?
            == car_control::h_u_d_control::VisualAlert::Fcw,
        leads,
        paddles_up: state.paddle_hold == 0,
    };
    Ok(state.virtual_shift.orders(&situation))
}

#[cfg(test)]
mod tests;
