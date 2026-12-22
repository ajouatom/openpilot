//! Virtual gears on the regen paddles (`VirtualShiftTest`, 0 = off by default).
//!
//! Both paddles within 0.2 s switch the engine mode on, and off again. In it the
//! paddles shift a virtual gear (carState.virtualGear and virtualRpm, for screen
//! and sound) and are no longer PaddleMode's. While openpilot is engaged it drives
//! as in Carrot cruise, with these differences:
//! - Foot off: it never pushes and slows at least as this engine would
//!   (`HyundaiJerk::check_cruise`). Slowing more for a car or a light stays.
//! - A shift is felt because of what a held paddle always did: ACCMode 0 while it
//!   is down and 0.3 s on (`paddle_hold`). The car falls back to its own regen
//!   and is caught again (four of four such gaps in routes 4d, 5f and 54). That
//!   needs i-PEDAL; a refused shift keeps SCC on.
//! - Gas down: three ways to make an upshift felt take turns (`Kind`), and SCC is
//!   off at the redline.
//!
//! Without openpilot engaged there is only the screen and the sound. The mode is
//! off at start-up and with the setting off. It goes on in any gear and stays on
//! through all of them: the owner first tried it in P (12-22). In P and N the
//! pedal revs the engine freely, which the car itself ignores there. A car
//! without 0x1CF paddles behind a camera SCC never gets past `supported`.
use super::{
    config::CarConfig, flags as f, lead::Lead, parameters::setting_int, state::State,
    state_fields::float32, virtual_engine as engine, Error,
};
use openpilot_can::Packet;
use openpilot_cereal::car_capnp::{
    car_control,
    car_state::{self, button_event::Type, GearShifter},
};

/// Cycles (10 ms) a paddle still counts as pressed after its bit is gone: held
/// paddles were seen to read 0 for 0.1-0.2 s (11-03, `paddle_hold`).
const BRIDGE: u8 = 20;
/// Cycles between the two press edges of a both-paddle press.
const TOGETHER: u16 = 20;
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
        self.down = if pressed {
            BRIDGE
        } else {
            self.down.saturating_sub(1)
        };
        self.since = if edge {
            0
        } else {
            self.since.saturating_add(1)
        };
        edge
    }
}

struct Sample {
    left: bool,
    right: bool,
    /// The mode is possible: the setting is on.
    on: bool,
    kph: f64,
}

/// What the press edge of this cycle did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Press {
    None,
    /// The mode went on or off.
    Both,
    Up,
    Down,
    /// The engine cannot take this shift.
    Refused,
}

/// Paddles to mode and gear, one call a cycle.
struct Shifter {
    left: Paddle,
    right: Paddle,
    /// 0 = engine mode off.
    gear: u8,
    /// Both paddles went down together and are not both up yet.
    gesture: bool,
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
            gesture: false,
            waiting: Vec::new(),
            waited: 0,
        }
    }

    fn idle(&self) -> bool {
        self.gear == 0 && !self.gesture && self.waiting.is_empty()
    }

    fn update(&mut self, sample: &Sample) -> Press {
        let left = self.left.update(sample.left);
        let right = self.right.update(sample.right);
        let mut press = Press::None;
        if !sample.on {
            self.gear = 0;
        }
        if self.gesture {
            self.gesture = self.left.down > 0 || self.right.down > 0;
        } else if (left && self.right.since <= TOGETHER) || (right && self.left.since <= TOGETHER) {
            self.gesture = true;
            self.gear = if self.gear == 0 && sample.on {
                engine::entry_gear(sample.kph)
            } else {
                0
            };
            press = Press::Both;
        } else if self.gear > 0 && (left || right) {
            let next = if right {
                engine::upshift(sample.kph, self.gear)
            } else {
                engine::downshift(sample.kph, self.gear)
            };
            press = match next {
                None => Press::Refused,
                Some(_) if right => Press::Up,
                Some(_) => Press::Down,
            };
            self.gear = next.unwrap_or(self.gear);
        }
        if engine::lugs(sample.kph, self.gear) {
            self.gear -= 1;
        }
        press
    }

    /// The paddle events that still reach PaddleMode: none in the engine mode or
    /// of a both-paddle press, else each one 0.2 s later. Without the wait the
    /// first paddle of the pair would already stop or switch off the cruise.
    fn pass(&mut self, events: Vec<(bool, Type)>) -> Vec<(bool, Type)> {
        if self.gear > 0 || self.gesture {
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

/// An upshift with the gas down: SCC then only says "override" and the pedal
/// drives. Which of these can be felt, and gives the power back, is what the
/// first drives have to show. They take turns, from A at every start of the mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    /// The held-paddle gap, then override again.
    A = 1,
    /// The gap, then 0.4 s of ACCMode 1 asking for the acceleration from before.
    B = 2,
    /// No gap: 0.3 s of ACCMode 1 asking for -1.5 m/s2.
    C = 3,
}

impl Kind {
    fn next(self) -> Self {
        match self {
            Self::A => Self::B,
            Self::B => Self::C,
            Self::C => Self::A,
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
const PULL: f64 = -1.5;
const PULL_CYCLES: u16 = 30;
/// The letter stays on the screen and the car is watched this long.
const TRIAL_CYCLES: u16 = 200;

struct Trial {
    kind: Kind,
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
            Kind::C => (self.asked >= PULL_CYCLES).then_some("done"),
        });
        let request = match self.kind {
            _ if self.end.is_some() => None,
            Kind::A => None,
            Kind::B => i
                .paddles_up
                .then(|| self.accel.clamp(*PUSH.start(), *PUSH.end())),
            Kind::C => Some(PULL),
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
            "trial={:?} {} accel={:+.2} low={:+.2} later={:+.2} torque={}/{}/{} asked={} end={}",
            self.kind,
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
    wheel: Wheel,
    /// The held-paddle gap applies to the press at hand.
    gap: bool,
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
    logged: u8,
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
            wheel: Wheel {
                bus: config.bus.ecan,
                counter: None,
                left: false,
                right: false,
                torque: 0,
            },
            gap: true,
            rpm: 0.,
            away: (0., 0),
            free: false,
            kph: 0.,
            engaged: false,
            redline: false,
            next: Kind::A,
            trial: None,
            logged: 0,
        }
    }

    /// The engine mode is on.
    pub fn active(&self) -> bool {
        self.shifter.gear > 0
    }

    /// Whether a held paddle switches SCC to ACCMode 0, as it does without this
    /// module. Not for a shift the engine refused, nor for trial C.
    pub fn gap(&self) -> bool {
        self.gap || !self.active()
    }

    /// Deceleration (m/s2, positive) openpilot adds with the foot off.
    pub fn engine_brake(&self) -> Option<f64> {
        self.active()
            .then(|| engine::brake(self.kph, self.shifter.gear))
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
        let target = engine::rpm(self.kph, gear, gas);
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
        let revs = engine::wheel_rpm(self.kph, self.shifter.gear);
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
    if state.virtual_shift.refresh == 0 {
        state.virtual_shift.on = setting_int(&state.settings, "VirtualShiftTest")? > 0;
    }
    let shift = &mut state.virtual_shift;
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
    let press = shift.shifter.update(&Sample {
        left: shift.wheel.left,
        right: shift.wheel.right,
        on: shift.on,
        kph,
    });
    let gear = shift.shifter.gear;
    shift.rpm = shift.revs(before, press != Press::None, free, gas);
    let rpm = shift.rpm;
    // Each press decides for itself. One that is not the driver's (`Wheel`) shifts
    // nothing and opens the gap as it always did.
    shift.gap |= state.paddle_hold == 0;
    let mut report = None;
    match press {
        Press::None => {}
        Press::Refused => shift.gap = false,
        Press::Both => {
            shift.gap = true;
            shift.next = Kind::A;
            report = shift.trial.take();
        }
        Press::Up | Press::Down => {
            shift.gap = true;
            report = shift.trial.take();
            if press == Press::Up && shift.engaged && cs.get_gas_pressed() {
                let accel = f64::from(cs.get_a_ego());
                let torque = shift.wheel.torque;
                shift.gap = shift.next != Kind::C;
                shift.trial = Some(Trial {
                    kind: shift.next,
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
                shift.next = shift.next.next();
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
    let letter = shift.trial.as_ref().map_or(0, |trial| trial.letter() as u8);
    let (paddles, mut events): (Vec<_>, Vec<_>) = events
        .into_iter()
        .partition(|(_, kind)| matches!(kind, Type::PaddleLeft | Type::PaddleRight));
    events.extend(shift.shifter.pass(paddles));
    let changed = gear != shift.logged;
    shift.logged = gear;
    let engaged = shift.engaged;
    if changed {
        let gas = gas * 100.;
        log(
            state,
            &format!("gear={gear} rpm={rpm:.0} kph={kph:.1} gas={gas:.0} engaged={engaged}"),
        );
    }
    if let Some(trial) = report {
        log(state, &trial.report());
    }
    ret.set_virtual_gear(gear);
    ret.set_virtual_rpm(float32(rpm)?);
    ret.set_virtual_shift_trial(letter);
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
