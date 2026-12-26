//! The existing board controller owns authentication, indicator output and updates.
//! Only exchange discovery preferences and a redacted view of its local reports.
use super::{Failure, Storage, address, directory, now, publish, read};
use carrot_protocol::bluetooth::{B1Lamps, B1Status};
use rustix::{
    fs::{AtFlags, Mode, OFlags, openat, unlinkat},
    io::Errno,
};
use serde_json::{Value, json};
use std::fs::File;

const SETUP: &str = "b1-discovery.json";
const ENROLLED: &str = "b1-monitor.json";

fn fresh(report: &Value) -> bool {
    report["time"]
        .as_f64()
        .is_some_and(|stamp| (0.0..2.0).contains(&(now() - stamp)))
}

// Read the daemon's existing signal without touching the radio or acquiring a writer.
pub(crate) fn require_stationary(runtime: &std::path::Path) -> Result<(), Failure> {
    let path = runtime.join("status.json");
    // The daemon keeps replacing this file, which can interrupt one read.
    let status = read(&path).or_else(|_| read(&path))?.unwrap_or_default();
    if !fresh(&status)
        || status["stationary"] != true
        || !matches!(status.get("stopped"), None | Some(Value::Bool(false)))
    {
        return Err(Failure::Conflict);
    }
    Ok(())
}

impl Storage {
    pub(in crate::bluetooth) fn b1_status(&self) -> Result<B1Status, Failure> {
        let setup = read(&self.config.with_file_name(SETUP))?.unwrap_or_default();
        let enrollment = read(&self.config.with_file_name(ENROLLED))?.unwrap_or_default();
        let selected = setup["selected"].as_str().and_then(|s| address(s).ok());
        let enrolled = enrollment["address"]
            .as_str()
            .and_then(|s| address(s).ok())
            .filter(|_| {
                enrollment["key"].as_str().is_some_and(|key| {
                    key.len() == 64 && key.bytes().all(|b| b.is_ascii_hexdigit())
                })
            });
        let mut firmware = "waiting";
        let mut lamps = None;
        let state = if let Some(mac) = &enrolled {
            let receipt = read(&self.config.with_file_name("b1-update.json"))
                .ok()
                .flatten()
                .unwrap_or_default();
            if receipt["mac"] == mac.as_str() {
                firmware = match receipt["status"].as_str() {
                    Some("current") => "current",
                    Some("attempt") => "attempt",
                    Some("uploaded") => "uploaded",
                    _ => "waiting",
                };
            }
            let badge = read(&self.runtime.with_file_name("carrot-b1-link.json"))
                .ok()
                .flatten()
                .unwrap_or_default();
            if fresh(&badge) && !matches!(badge["state"].as_str(), Some("auth" | "updating")) {
                lamps = badge["lamps"].as_u64().map(|bits| B1Lamps {
                    left: bits & 1 != 0,
                    right: bits & 2 != 0,
                });
            }
            badge["state"]
                .as_str()
                .filter(|state| {
                    fresh(&badge)
                        && matches!(
                            *state,
                            "auth"
                                | "missing"
                                | "ready"
                                | "sending"
                                | "waiting"
                                | "driver_override"
                                | "error"
                                | "updating"
                        )
                })
                .unwrap_or("offline")
                .to_owned()
        } else if setup["disabled"] == true {
            "disabled".into()
        } else if selected.is_some() {
            "pending".into()
        } else {
            "idle".into()
        };
        Ok(B1Status {
            address: enrolled,
            selected,
            state,
            firmware: firmware.into(),
            lamps,
        })
    }

    pub(in crate::bluetooth) fn select_b1(
        &self,
        mac: &str,
        register: bool,
    ) -> Result<B1Status, Failure> {
        let runtime = self.writer()?;
        require_stationary(&self.runtime)?;
        // Coordinate with the updater's exclusive flock. Preserve its lock file,
        // pending seed and receipt even when the user forgets the enrollment.
        let flags =
            OFlags::RDONLY | OFlags::CREATE | OFlags::CLOEXEC | OFlags::NOFOLLOW | OFlags::NONBLOCK;
        let lock = File::from(
            openat(&runtime, "b1-ota.lock", flags, Mode::RUSR | Mode::WUSR)
                .map_err(|_| Failure::Unavailable)?,
        );
        if !lock.metadata().is_ok_and(|meta| meta.is_file()) {
            return Err(Failure::Unavailable);
        }
        lock.try_lock_shared().map_err(|_| Failure::Conflict)?;
        let current = self.b1_status()?;
        // An old dialog must not clear or replace another tab's enrollment.
        let target = current.address.as_deref().or(current.selected.as_deref());
        if target.is_some_and(|previous| previous != mac) {
            return Err(Failure::Conflict);
        }
        let setup = self.config.with_file_name(SETUP);
        if register {
            // A retry must never erase a claim completed by the board owner.
            if target.is_none() {
                publish(&setup, &json!({"selected": mac}))?;
            }
            return self.b1_status();
        }
        if target.is_none() {
            return Ok(current);
        }
        let dir = directory(self.config.parent().ok_or(Failure::Unavailable)?)?;
        publish(&setup, &json!({"disabled": true}))?;
        match unlinkat(&dir, ENROLLED, AtFlags::empty()) {
            Ok(()) => dir.sync_all().map_err(|_| Failure::Unavailable)?,
            Err(Errno::NOENT) => (),
            Err(_) => return Err(Failure::Unavailable),
        }
        self.b1_status()
    }
}
