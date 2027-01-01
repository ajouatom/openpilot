//! carrot `tesla_controls.py`: functions put on the right wheel and the right lever.
//! Receive only. The car's own functions of both stay.
use crate::brands::hyundai::parameters::setting_int;
use openpilot_can::Packet;
use openpilot_params::Params;

const HOLD_NS: i64 = 600_000_000;
const FRESH_NS: i64 = 250_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Lane,
    Gap,
    CarrotCruise,
    AlwaysLateral,
    ExperimentalMode,
}

/// What a finished gesture asks for; `side` is -1 left and 1 right, or the lever's detent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gesture {
    pub action: Action,
    pub side: i8,
}

/// Armed by a positive release, so that what is held at the start fires nothing.
#[derive(Default)]
struct Hold {
    armed: bool,
    side: i8,
    start: i64,
    last: i64,
    tap_allowed: bool,
}

impl Hold {
    /// `(side, held)` of a finished tap, or of a hold as it gets long enough.
    fn feed(
        &mut self,
        stamp: i64,
        side: Option<i8>,
        stalk: bool,
        tap_allowed: bool,
    ) -> Option<(i8, bool)> {
        if side.is_none() || !(1..=FRESH_NS).contains(&(stamp - self.last)) {
            self.armed = false;
            self.side = 0;
        }
        self.last = stamp;
        let side = side?;
        if side == 0 {
            let tap =
                self.armed && self.side != 0 && self.tap_allowed && stamp - self.start < HOLD_NS;
            let previous = std::mem::take(&mut self.side);
            self.armed = true;
            return tap.then_some((previous, false));
        }
        if self.armed {
            if self.side == 0 {
                self.side = side;
                self.start = stamp;
                self.tap_allowed = tap_allowed;
            } else if stalk && (side == 2 || self.side == 2) {
                // A full press passes through the first detent on both edges.
                self.side = 2;
            } else if side != self.side {
                self.armed = false;
            } else if stamp - self.start >= HOLD_NS {
                self.armed = false;
                return Some((side, true));
            }
        }
        None
    }
}

#[derive(Default)]
pub struct Gestures {
    /// Of the wheel, `[left, right]`.
    tap: [Option<Action>; 2],
    hold: [Option<Action>; 2],
    /// Of the lever, `[half, full]`, and its first detent held.
    lever_tap: [Option<Action>; 2],
    lever_hold: Option<Action>,
    wheel: Hold,
    lever: Hold,
    counter: Option<u8>,
    engaged_since: i64,
    last: i64,
}

impl Gestures {
    /// The eight settings, in the order of carrot's `wheel, stalk, *WHEEL_KEYS, *STALK_KEYS`.
    /// `None`: nothing is assigned.
    pub fn new(
        [wheel, lever, left, right, left_hold, right_hold, half, full]: [i32; 8],
    ) -> Option<Self> {
        if [wheel, lever, left, right, left_hold, right_hold, half, full] == [0; 8] {
            return None;
        }
        let wheel_action = |value| match value {
            1 => Some(Action::Lane),
            2 => Some(Action::Gap),
            3 => Some(Action::CarrotCruise),
            _ => None,
        };
        let shared = if matches!(wheel, 1 | 2) { wheel } else { 0 };
        let hold = |own: i32| wheel_action(if own == 0 { shared } else { own - 1 });
        let lever_action = |value| match value {
            1 => Some(Action::Gap),
            2 => Some(Action::CarrotCruise),
            _ => None,
        };
        Some(Self {
            tap: [wheel_action(left), wheel_action(right)],
            hold: [hold(left_hold), hold(right_hold)],
            lever_tap: [lever_action(half), lever_action(full)],
            lever_hold: match lever {
                1 => Some(Action::AlwaysLateral),
                2 => Some(Action::ExperimentalMode),
                3 => Some(Action::CarrotCruise),
                _ => None,
            },
            ..Self::default()
        })
    }

    pub fn load(settings: &Params) -> Option<Self> {
        Self::new(
            [
                "TeslaWheelHoldAction",
                "TeslaStalkHoldAction",
                "TeslaWheelLeftTap",
                "TeslaWheelRightTap",
                "TeslaWheelLeftHold",
                "TeslaWheelRightHold",
                "TeslaStalkHalfTap",
                "TeslaStalkFullTap",
            ]
            .map(|key| setting_int(settings, key).unwrap_or(0)),
        )
    }

    pub fn reset(&mut self) {
        self.wheel.armed = false;
        self.lever.armed = false;
        self.engaged_since = 0;
        self.last = 0;
        self.counter = None;
    }

    /// The gesture finished in these packets; none when two did at once.
    pub fn observe(&mut self, packets: &[Packet], now: i64, engaged: bool) -> Option<Gesture> {
        if !engaged || !(1..=FRESH_NS).contains(&(now - self.last)) {
            self.engaged_since = 0;
        }
        if engaged && self.engaged_since == 0 {
            self.engaged_since = now;
        }
        self.last = now;
        let wheel = self.tap.iter().chain(&self.hold).any(Option::is_some);
        let lever = self.lever_hold.is_some() || self.lever_tap.iter().any(Option::is_some);
        let mut found = None;
        let mut count = 0;
        for packet in packets {
            let stamp = packet.mono_time as i64;
            if !(0..=FRESH_NS).contains(&(now - stamp)) {
                continue;
            }
            for frame in packet.frames.iter().filter(|f| f.bus == 1) {
                let data = frame.data.as_slice();
                let (side, action) = if wheel && frame.address == 0x3c2 {
                    if data.len() == 8 && data[0] & 3 == 0 {
                        continue;
                    }
                    let Some((side, held)) =
                        self.wheel.feed(stamp, wheel_position(data), false, true)
                    else {
                        continue;
                    };
                    let assigned = if held { &self.hold } else { &self.tap };
                    (side, assigned[usize::from(side > 0)])
                } else if lever && frame.address == 0x229 {
                    let position = self.lever_position(data);
                    let eligible =
                        self.engaged_since != 0 && stamp - self.engaged_since >= 500_000_000;
                    let Some((side, held)) = self.lever.feed(stamp, position, true, eligible)
                    else {
                        continue;
                    };
                    let tap = self.lever_tap[usize::from(side == 2)].filter(|_| eligible);
                    (side, if held { self.lever_hold } else { tap })
                } else {
                    continue;
                };
                if let Some(action) = action {
                    found = Some(Gesture { action, side });
                    count += 1;
                }
            }
        }
        found.filter(|_| count == 1)
    }

    fn lever_position(&mut self, data: &[u8]) -> Option<i8> {
        let &[_, position, status] = data else {
            return None;
        };
        let counter = position & 15;
        let previous = self.counter.replace(counter);
        if status & 3 != 0 || previous.is_some_and(|last| counter.wrapping_sub(last) & 15 != 1) {
            return None;
        }
        match position >> 4 & 7 {
            0 => Some(0),
            3 => Some(1),
            4 => Some(2),
            _ => None,
        }
    }
}

fn wheel_position(data: &[u8]) -> Option<i8> {
    let d = <[u8; 8]>::try_from(data).ok()?;
    if d[0] & 0x7b != 0x29 || d[2] & 63 != 0 || d[3] & 63 != 0 || d[4] & 15 != 0 {
        return None;
    }
    match d[1] {
        0x55 => Some(0),
        0x56 => Some(-1),
        0x59 => Some(1),
        _ => None,
    }
}

#[cfg(test)]
mod tests;
