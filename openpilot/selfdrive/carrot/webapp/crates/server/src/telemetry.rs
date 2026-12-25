//! Bounded, read-only projection supplied by a trusted host. No vehicle connection
//! or synthetic data is created by the standalone HTTP server.
use carrot_protocol::stream::{Reading, StateSample, StateTopic};
use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
    time::Duration,
};
use tokio::time::Instant;

#[cfg(target_os = "linux")]
mod receiver;
#[cfg(unix)]
mod signals;

#[derive(Clone, Default)]
pub struct Telemetry {
    slots: Arc<Mutex<BTreeMap<StateTopic, Option<Entry>>>>,
    #[cfg(target_os = "linux")]
    manager: Arc<Mutex<signals::Manager>>,
    // Local cereal timestamps share CLOCK_BOOTTIME, including suspended time.
    // Independent hosts can instead supply relative timestamps via publish().
    boot_ns: Option<fn() -> u64>,
}

struct Entry {
    source_ns: u64,
    received_ns: u64,
    arrived: Instant,
    valid: bool,
    reading: Reading,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Fresh,
    Stale,
    Warning { until_age_ms: u64 },
}

impl Entry {
    fn age(&self, now: Instant, boot_ns: Option<u64>) -> Duration {
        match boot_ns {
            Some(ns) => Duration::from_nanos(ns.saturating_sub(self.source_ns)),
            None => {
                Duration::from_nanos(self.received_ns - self.source_ns)
                    + now.duration_since(self.arrived)
            }
        }
    }

    fn phase(&self, age_ms: u64, ttl_ms: u64) -> Phase {
        if age_ms < ttl_ms {
            return Phase::Fresh;
        }
        // Legacy web_sound measures silence from receipt. Keep the source TTL
        // for display and never turn an already expired delivery into an alarm.
        if self.valid && matches!(self.reading, Reading::SelfdriveState { enabled: true, .. }) {
            const WARNING_MS: u64 = 10_000;
            let transit_ms = (self.received_ns - self.source_ns) / 1_000_000;
            let start = transit_ms + ttl_ms;
            let until_age_ms = start + WARNING_MS;
            if transit_ms < ttl_ms && age_ms > start && age_ms < until_age_ms {
                return Phase::Warning { until_age_ms };
            }
        }
        Phase::Stale
    }
}

// Source stamps, not packet counts. Coalescing is independent of delivery sequence.
#[derive(Default)]
pub(crate) struct View(Vec<(StateTopic, u64, Phase)>);

impl Telemetry {
    pub fn new(topics: &[StateTopic]) -> Self {
        Self {
            slots: Arc::new(Mutex::new(topics.iter().map(|t| (*t, None)).collect())),
            #[cfg(target_os = "linux")]
            manager: Arc::default(),
            boot_ns: None,
        }
    }

    pub(crate) fn topics(&self) -> Vec<StateTopic> {
        self.slots.lock().unwrap().keys().copied().collect()
    }

    /// Both stamps are from the same boot clock. Reject duplicates even if the
    /// older sample has expired, so a retry cannot refresh a dead sensor.
    pub fn publish(
        &self,
        source_ns: u64,
        received_ns: u64,
        valid: bool,
        mut reading: Reading,
    ) -> bool {
        if source_ns > received_ns || self.boot_ns.is_some_and(|now| received_ns > now()) {
            return false;
        }
        match &mut reading {
            Reading::Device {
                cpu_temp_c,
                device_type,
                ..
            } if cpu_temp_c.len() > 32 || device_type.len() > 32 => return false,
            Reading::Obd {
                connected: false,
                tires,
                batt_temp_max,
                pack_voltage,
                pack_power,
                avail_discharge_power,
                avail_charge_power,
            } => {
                *tires = Vec::new();
                *batt_temp_max = None;
                *pack_voltage = None;
                *pack_power = None;
                *avail_discharge_power = None;
                *avail_charge_power = None;
            }
            Reading::Obd { tires, .. } if tires.len() > 4 => return false,
            Reading::RoadCamera {
                timestamp_sof,
                timestamp_eof,
                ..
            } => {
                let (Some(sof), Some(eof)) = (frame_time(timestamp_sof), frame_time(timestamp_eof))
                else {
                    return false;
                };
                if sof > eof || eof > source_ns {
                    return false;
                }
            }
            Reading::LiveCalibration { rpy_calib, .. }
                if !rpy_calib.iter().all(|v| v.is_finite()) =>
            {
                return false;
            }
            reading if !reading.is_drawable() => return false,
            _ => {}
        }
        let mut slots = self.slots.lock().unwrap();
        let Some(slot) = slots.get_mut(&reading.topic()) else {
            return false;
        };
        if slot
            .as_ref()
            .is_some_and(|old| source_ns <= old.source_ns || received_ns < old.received_ns)
        {
            return false;
        }
        *slot = Some(Entry {
            source_ns,
            received_ns,
            arrived: Instant::now(),
            valid,
            reading,
        });
        true
    }

    pub(crate) fn snapshot(
        &self,
        topics: &[StateTopic],
        view: &mut View,
        force: bool,
    ) -> Option<Vec<StateSample>> {
        let slots = self.slots.lock().unwrap();
        let now = Instant::now();
        let boot_ns = self.boot_ns.map(|clock| clock());
        let entries = || {
            topics.iter().filter_map(|&topic| {
                let entry = slots.get(&topic)?.as_ref()?;
                let age = entry.age(now, boot_ns);
                let age_ms = age.as_millis() as u64;
                // Ten periods for periodic sensors. UI and CarrotMan have no
                // declared rate. Keep the web sound selfdrive timeout at 5s.
                let ttl_ms = match topic {
                    StateTopic::CarState | StateTopic::ControlsState | StateTopic::CarControl => {
                        100
                    }
                    StateTopic::RoadCameraState
                    | StateTopic::ModelV2
                    | StateTopic::RadarState
                    | StateTopic::LongitudinalPlan => 500,
                    StateTopic::LiveCalibration => 2500,
                    StateTopic::UiDebug | StateTopic::CarrotMan | StateTopic::Accelerometer => 1000,
                    StateTopic::DeviceState | StateTopic::ObdData | StateTopic::SelfdriveState => {
                        5000
                    }
                };
                Some((topic, entry, age_ms, ttl_ms, entry.phase(age_ms, ttl_ms)))
            })
        };
        let stamps = || entries().map(|(t, e, _, _, phase)| (t, e.source_ns, phase));
        if !force && stamps().eq(view.0.iter().copied()) {
            return None;
        }
        view.0.clear();
        view.0.extend(stamps());
        Some(
            entries()
                .map(|(topic, e, age_ms, ttl_ms, phase)| {
                    let stale = phase != Phase::Fresh;
                    StateSample {
                        topic,
                        source_monotonic_time: e.source_ns.to_string(),
                        received_monotonic_ms: e.received_ns / 1_000_000,
                        age_ms,
                        ttl_ms,
                        valid: e.valid,
                        stale,
                        warning_until_age_ms: match phase {
                            Phase::Warning { until_age_ms } => Some(until_age_ms),
                            _ => None,
                        },
                        payload: (e.valid && !stale).then(|| e.reading.clone()),
                    }
                })
                .collect(),
        )
    }
}

fn frame_time(value: &str) -> Option<u64> {
    if value.len() > 20 || value.starts_with(['0', '+']) {
        return None;
    }
    value.parse().ok()
}
