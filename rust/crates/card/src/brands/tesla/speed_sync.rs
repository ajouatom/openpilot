//! carrot `speed_sync.py`: RES/SET of the ring remote ask the car for another set speed.
//! DI_state, not a transmitted packet, confirms a change.
use super::state::State;
use openpilot_can::{Frame, Packet};
use openpilot_cereal::car_capnp::{car_control, car_params, car_state};

const MS: i64 = 1_000_000;
const TOKENS: u32 = 30;

/// One press of the ring while the set speed is the car's own.
#[derive(Clone, Copy, Debug)]
pub struct Press {
    /// Units of the car's display: 1, -1, or 5, -5 for the next multiple of five.
    pub ticks: i32,
    /// openpilot drives the speed, from a fresh carControl.
    pub active: bool,
    pub metric: bool,
    pub minimum: f64,
    pub maximum: f64,
}

pub fn selected(cp: car_params::Reader<'_>) -> bool {
    cp.get_brand().is_ok_and(|brand| brand == "tesla")
        && cp
            .get_car_fingerprint()
            .is_ok_and(|car| car == "TESLA_MODEL_3" || car == "TESLA_MODEL_Y")
        && cp.get_pcm_cruise()
        && cp.get_openpilot_longitudinal_control()
        && !(cp.get_passive() || cp.get_dashcam_only() || cp.get_not_car())
        && cp.get_flags() & super::HAS_VEHICLE_BUS != 0
        && cp.get_flags() & super::SPEED_SYNC != 0
        && cp.get_safety_configs().is_ok_and(|configs| {
            configs.len() == 1
                && configs.get(0).get_safety_param() & (1 | super::SAFETY_SPEED_SYNC)
                    == 1 | super::SAFETY_SPEED_SYNC
        })
}

fn neutral_wheel(data: &[u8]) -> Option<[u8; 8]> {
    <[u8; 8]>::try_from(data).ok().filter(|d| {
        d[0] & 3 == 1
            && d[0] & 0x78 == 0x28
            && d[1] == 0x55
            && d[2] & 63 == 0
            && d[3] & 63 == 0
            && d[4] & 15 == 0
    })
}

fn ui_frame(template: [u8; 3], step: u8, counter: u8) -> Frame {
    let a = template[0] & 0xf8 | step;
    let b = template[1] & 0xf0 | counter & 15;
    Frame {
        address: 0x213,
        data: vec![a, b, a.wrapping_add(b).wrapping_add(0x15)],
        bus: 1,
    }
}

struct Pending {
    sent: i64,
    ticks: i32,
    /// Sent as the screen's own command; the wheel is its fallback.
    primary: bool,
}

/// All times are ns on the clock of the CAN packets.
#[derive(Default)]
pub struct SpeedSync {
    wheel: Option<[u8; 8]>,
    ui: Option<[u8; 3]>,
    counter: Option<u8>,
    /// The set speed the car reports, in the units of its display.
    native: Option<f64>,
    units: Option<u8>,
    wheel_ns: i64,
    ui_ns: i64,
    di_ns: i64,
    last_ns: i64,
    request: Option<(i64, i32)>,
    pending: Option<Pending>,
    release: Option<(i64, Frame)>,
    /// Changes sent of the last half minute: `TOKENS` less what is left.
    spent: u32,
    refill_ns: i64,
    ui_counter: u8,
    block_until: i64,
    pub status: String,
    pub status_ns: i64,
}

impl SpeedSync {
    fn report(&mut self, reason: &str, stamp: i64) {
        reason.clone_into(&mut self.status);
        self.status_ns = stamp;
    }

    fn waits(&self) -> bool {
        self.pending.is_some() || self.request.is_some()
    }

    fn cancel(&mut self, stamp: i64, reason: &str) {
        if self.waits() {
            self.report(reason, stamp);
        }
        self.pending = None;
        self.request = None;
        self.block_until = self.block_until.max(stamp + 600 * MS);
    }

    pub fn observe(&mut self, packets: &[Packet]) {
        for packet in packets {
            let stamp = packet.mono_time as i64;
            for frame in &packet.frames {
                let data = frame.data.as_slice();
                match (frame.bus, frame.address) {
                    (193, 0x213 | 0x3c2) => self.cancel(stamp, "CAN rejected"),
                    (1, 0x3c2) => {
                        if data.len() == 8 && data[0] & 3 == 0 {
                            continue;
                        }
                        self.wheel = neutral_wheel(data).filter(|_| stamp > self.wheel_ns);
                        if self.wheel.is_none() {
                            self.cancel(stamp, "wheel busy/invalid");
                        }
                        self.wheel_ns = stamp;
                    }
                    (1, 0x213) => {
                        self.ui = <[u8; 3]>::try_from(data).ok().filter(|d| {
                            stamp > self.ui_ns
                                && d[2] == d[0].wrapping_add(d[1]).wrapping_add(0x15)
                                && d[0] & 7 == 0
                        });
                        if let Some(ui) = self.ui {
                            self.ui_counter = ui[1] & 15;
                        } else {
                            self.release = None;
                            self.cancel(stamp, "UI busy/invalid");
                        }
                        self.ui_ns = stamp;
                    }
                    (0, 0x286) => self.feedback(data, stamp),
                    _ => (),
                }
            }
        }
    }

    fn feedback(&mut self, data: &[u8], stamp: i64) {
        let sum = |d: &[u8]| d[1..].iter().fold(0x88u8, |sum, b| sum.wrapping_add(*b));
        if stamp <= self.di_ns || data.len() != 8 || data[0] != sum(data) {
            self.native = None;
            self.cancel(stamp, "invalid feedback");
            return;
        }
        let counter = data[1] & 15;
        let previous = self.counter.replace(counter);
        self.di_ns = stamp;
        let units = data[3] & 1;
        let speed = f64::from(u16::from(data[2]) << 1 | u16::from(data[1] >> 7)) / 2.;
        if previous.is_some_and(|last| counter.wrapping_sub(last) & 15 != 1)
            || !matches!(data[1] >> 4 & 7, 2 | 4)
            || matches!(data[3] >> 1 & 15, 3 | 4 | 9)
            || !(1. < speed && speed < 254.)
            || self.units.is_some_and(|last| last != units)
        {
            self.native = None;
            self.cancel(stamp, "invalid cruise state");
        } else {
            if self.native != Some(speed) {
                if self.waits() {
                    let unit = if units == 1 { "km/h" } else { "mph" };
                    self.report(&format!("DI changed: {speed} {unit}"), stamp);
                }
                self.pending = None;
                self.request = None;
            }
            self.native = Some(speed);
        }
        self.units = Some(units);
    }

    fn di_fresh(&self, now: i64) -> bool {
        (0..=250 * MS).contains(&(now - self.di_ns))
    }

    pub fn submit(&mut self, press: &Press, now: i64) {
        if !press.active {
            self.report("longitudinal inactive/invalid", now);
            return;
        }
        if self.waits() {
            return;
        }
        let Some(native) = self.native.filter(|_| self.di_fresh(now)) else {
            self.report("no fresh DI", now);
            return;
        };
        if self.units != Some(u8::from(press.metric)) {
            self.report("units mismatch", now);
            return;
        }
        if now < self.block_until {
            self.report("input blocked", now);
            return;
        }
        let single = native + f64::from(press.ticks);
        let target = match press.ticks {
            5 => ((native / 5.).floor() + 1.) * 5.,
            -5 => ((native - 0.5) / 5.).floor() * 5.,
            _ => single,
        };
        let scale = if press.metric { 1. } else { 1.609344 };
        if [target, single]
            .iter()
            .all(|speed| (press.minimum..=press.maximum).contains(&(speed * scale)))
        {
            self.request = Some((now, press.ticks));
            self.report("queued", now);
        } else {
            self.report("speed out of range", now);
        }
    }

    /// The frame to send in this cycle. `allowed` and `pedal`: see `allowed`.
    pub fn update(&mut self, allowed: bool, pedal: bool, now: i64) -> Option<Frame> {
        let wheel = self
            .wheel
            .filter(|_| (0..=150 * MS).contains(&(now - self.wheel_ns)));
        let gap = self.last_ns != 0 && !(0..=100 * MS).contains(&(now - self.last_ns));
        self.last_ns = now;
        let safe = allowed && self.native.is_some() && self.di_fresh(now) && !gap;
        let wheel = wheel.filter(|_| safe);
        if wheel.is_none() {
            let reason = if now - self.di_ns > 250 * MS {
                "stale DI"
            } else if self.wheel.is_none() || now - self.wheel_ns > 150 * MS {
                "wheel unavailable"
            } else if pedal {
                "driver override"
            } else {
                "control unavailable"
            };
            self.cancel(now, reason);
        }
        if let Some((sent, frame)) = self.release.take() {
            return (0..=100 * MS).contains(&(now - sent)).then_some(frame);
        }
        let mut data = wheel?;
        if now < self.block_until {
            return None;
        }
        if self.spent == 0 {
            self.refill_ns = now;
        } else if now >= self.refill_ns + 1050 * MS {
            self.spent -= 1;
            self.refill_ns = now;
        }
        let (ticks, fallback) = if let Some(Pending {
            sent,
            ticks,
            primary,
        }) = self.pending
        {
            if now - sent < 1000 * MS {
                return None;
            }
            self.pending = None;
            if !primary || now - sent > 1100 * MS || self.di_ns <= sent + 800 * MS {
                self.report("no DI change", now);
                return None;
            }
            (ticks, true)
        } else {
            let (stamp, ticks) = self.request?;
            if !(0..=100 * MS).contains(&(now - stamp)) {
                self.request = None;
                self.report("request expired", now);
                return None;
            }
            (ticks, false)
        };
        if self.spent >= TOKENS {
            self.request = None;
            self.report("rate limited", now);
            return None;
        }
        let ui = self.ui.filter(|ui| {
            !fallback && ui[0] & 8 != 0 && (0..=1150 * MS).contains(&(now - self.ui_ns))
        });
        let frame = if let Some(ui) = ui {
            // Not beside the screen's own message, which comes every 500 ms.
            let phase = (now - self.ui_ns) % (500 * MS);
            if !(20 * MS..475 * MS).contains(&phase) {
                return None;
            }
            let step = match ticks {
                1 => 1,
                5 => 2,
                -1 => 3,
                _ => 4,
            };
            let frame = ui_frame(ui, step, self.ui_counter + 1);
            self.ui_counter = (self.ui_counter + 2) & 15;
            self.release = Some((now, ui_frame(ui, 0, self.ui_counter)));
            frame
        } else {
            data[3] = data[3] & 0xc0 | ticks as u8 & 63;
            Frame {
                address: 0x3c2,
                data: data.to_vec(),
                bus: 1,
            }
        };
        self.request = None;
        self.pending = Some(Pending {
            sent: now,
            ticks,
            primary: ui.is_some(),
        });
        let sent = match (ui.is_some(), fallback) {
            (true, _) => "UI: waiting for DI",
            (false, true) => "wheel fallback: waiting for DI",
            (false, false) => "wheel: waiting for DI",
        };
        self.report(sent, now);
        self.block_until = now + 20 * MS;
        self.spent += 1;
        Some(frame)
    }

    /// Whether the car may be asked now, and whether a pedal is pressed.
    pub fn allowed(
        cc: car_control::Reader<'_>,
        state: &State,
    ) -> Result<(bool, bool), super::Error> {
        let cs = state.out.get_root_as_reader::<car_state::Reader<'_>>()?;
        let pedal = cs.get_gas_pressed() || cs.get_brake_pressed();
        let allowed = cc.get_enabled()
            && cc.get_long_active()
            && !cc.get_cruise_control()?.get_cancel()
            && cs.get_can_valid()
            && !cs.get_can_timeout()
            && cs.get_gear_shifter() == Ok(car_state::GearShifter::Drive)
            && cs.get_cruise_state()?.get_enabled()
            && !(pedal
                || cs.get_standstill()
                || cs.get_acc_faulted()
                || cs.get_stock_aeb()
                || cs.get_stock_fcw()
                || cs.get_esp_disabled()
                || cs.get_esp_active()
                || cs.get_vehicle_sensors_invalid()
                || cs.get_door_open()
                || cs.get_seatbelt_unlatched()
                || cs.get_steer_fault_permanent()
                || cs.get_steer_fault_temporary()
                || cs.get_invalid_lkas_setting()
                || state.extras.summon);
        Ok((allowed, pedal))
    }
}

#[cfg(test)]
mod tests;
