//! carrot navi_carnival.py (319483d29): the stock 5W navigation of a Carnival. Receive only:
//! a bump or a camera ahead is guessed for the log line, never for speed, distance or ATC.
use super::super::Error;
use openpilot_can::parser::Parser;
use std::collections::{BTreeMap, VecDeque};

pub const MESSAGES: [&str; 3] = ["KA4_5W_SHORT", "KA4_5W_EVENT", "KA4_5W_STATUS"];
const SHORT: u32 = 0x4af;
const EVENT: u32 = 0x4b2;
const STATUS: u32 = 0x4df;
const STANDARD_PROFILES: [u32; 9] = [
    0x4be, 0x4b8, 0x4ba, 0x4b7, 0x4b0, 0x4bf, 0x4b9, 0x4b5, 0x4de,
];
const LIVE_STATUS: [u8; 8] = [0, 0, 8, 0, 0, 0, 0, 0];
const MS: u64 = 1_000_000;

/// Only the event codes seen on this variant, coded as in 0x4BE. 0: a bump.
fn preview_kph(value: f64) -> Option<u32> {
    [(6., 0), (113., 30), (177., 50), (209., 60)]
        .iter()
        .find(|(code, _)| *code == value)
        .map(|(_, kph)| *kph)
}

/// A standard navigation profile is on the bus.
pub fn standard(pt: &Parser) -> bool {
    STANDARD_PROFILES
        .iter()
        .any(|address| pt.raw.get(address).is_some_and(|raw| raw.len() == 8))
}

fn stamp(pt: &Parser, address: u32) -> u64 {
    pt.states
        .get(&address)
        .and_then(|state| state.timestamps.back().copied())
        .unwrap_or(0)
}

fn within(now: u64, time: u64, age: u64) -> bool {
    now >= time && now - time <= age
}

#[derive(Default)]
pub struct CarnivalNavi {
    last_rx: BTreeMap<u32, u64>,
    /// By (address, profile): the frame that waits for its repeat, and its time.
    pending: BTreeMap<(u32, u32), (Vec<u8>, u64)>,
    accepted: BTreeMap<(u32, u32), u32>,
    last_profile: u64,
    /// (odometer, camera speed or 0 for a bump).
    events: VecDeque<(f64, u32)>,
}

impl CarnivalNavi {
    fn receive(&mut self, pt: &Parser, address: u32, odometer: f64) -> Result<(), Error> {
        let now = pt.last_update;
        let stamp = stamp(pt, address);
        let last = self.last_rx.get(&address).copied().unwrap_or(0);
        if stamp <= last || !within(now, stamp, 120 * MS) {
            return Ok(());
        }
        self.last_rx.insert(address, stamp);
        let name = MESSAGES[usize::from(address == EVENT)];
        let value = |signal: &str| pt.signal(name, signal);
        let (offset, sequence) = (value("OFFSET")?, value("SEQUENCE")?);
        // 1 and 16 are the only profiles below.
        let profile = match value("PROFILE")? {
            1. if address == SHORT => 1,
            16. => 16,
            _ => return Ok(()),
        };
        if offset > 2000. || sequence > 3. {
            return Ok(());
        }
        let mut speed = 0;
        if address == SHORT {
            if value("FORMAT")? != 4.
                || value("HEADER")? != 192.
                || profile == 1 && (value("VALUE_1")? != 0. || value("VALUE_0")? % 2. != 0.)
            {
                return Ok(());
            }
        } else {
            match preview_kph(value("VALUE")?) {
                Some(kph) if value("FORMAT")? == 5. => speed = kph,
                _ => return Ok(()),
            }
        }
        // Each update comes three times, 40 ms apart. Two receipts are needed, and a frozen
        // sequence neither moves the horizon nor renews it.
        let key = (address, profile);
        let sequence = sequence as u32;
        let data = pt.raw.get(&address).ok_or(Error::Numeric)?;
        let first = match self.pending.get(&key) {
            Some((before, first)) if before == data && stamp - first <= 120 * MS => *first,
            _ => {
                self.pending.insert(key, (data.clone(), stamp));
                return Ok(());
            }
        };
        if stamp - first < 15 * MS || self.accepted.get(&key) == Some(&sequence) {
            return Ok(());
        }
        self.accepted.insert(key, sequence);
        self.last_profile = stamp;
        if address == EVENT {
            if offset == 0. {
                self.events.clear();
            } else {
                if self.events.len() == 32 {
                    self.events.pop_front();
                }
                self.events.push_back((odometer + offset, speed));
            }
        }
        Ok(())
    }

    /// (navigation available, log line). `mode` is VehicleNaviCanControl.
    pub fn update(
        &mut self,
        pt: &Parser,
        odometer: f64,
        mode: i32,
    ) -> Result<(bool, String), Error> {
        let now = pt.last_update;
        // Other cars share this 5 Hz word: it tells freshness, never a route or a turn.
        let live = pt.raw.get(&STATUS).is_some_and(|raw| *raw == LIVE_STATUS)
            && within(now, stamp(pt, STATUS), 1000 * MS);
        if !live || (self.last_profile != 0 && !within(now, self.last_profile, 60_000 * MS)) {
            self.pending.clear();
            self.accepted.clear();
            self.last_profile = 0;
            self.events.clear();
            if !live {
                return Ok((false, String::new()));
            }
        }
        for address in [SHORT, EVENT] {
            if pt.states.contains_key(&address) {
                self.receive(pt, address, odometer)?;
            }
        }
        if self.last_profile == 0 {
            return Ok((false, String::new()));
        }
        let mut hints = Vec::new();
        for camera in [false, true] {
            if !(mode == 1 || mode == 2 && camera) {
                continue;
            }
            let nearest = self
                .events
                .iter()
                .filter(|(target, speed)| *target > odometer && (*speed != 0) == camera)
                .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            if let Some((target, speed)) = nearest {
                let label = if camera {
                    format!("CAM {speed}")
                } else {
                    "BUMP".to_owned()
                };
                let distance = (target - odometer).round_ties_even().max(1.);
                hints.push(format!("{label}? ~{distance}m"));
            }
        }
        let line = if hints.is_empty() {
            String::new()
        } else {
            format!("5W {}", hints.join(" / "))
        };
        Ok((true, line))
    }
}
