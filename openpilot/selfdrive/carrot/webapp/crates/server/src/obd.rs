//! Read the daemon's latest snapshot. Only an explicit ECU watch or catalog
//! read writes to its queue. The BLE link belongs exclusively to obdd.
mod catalog;
mod queue;

use carrot_platform::Params;
use carrot_protocol::obd::{ObdReply, ObdRequest, ObdStatus, ObdTire, ObdWatch};
use queue::Queue;
use serde_json::Value;
use std::{path::PathBuf, sync::Arc};
use tokio::sync::Mutex;

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub(crate) enum Failure {
    Invalid,
    Conflict,
    Missing,
    Timeout,
    Unavailable,
}

#[derive(Clone)]
pub struct Obd(Arc<Host>);

struct Host {
    queue: Queue,
    writable: bool,
    reads: Mutex<()>,
    watches: Mutex<()>,
}

struct Snapshot {
    address: String,
    onroad: bool,
    live: Option<Value>,
}

impl Obd {
    /// The caller supplies obdd's directory (/dev/shm/obd_diag on the device).
    pub fn new(root: PathBuf, writable: bool) -> Self {
        Self(Arc::new(Host {
            queue: Queue::new(root),
            writable,
            reads: Mutex::new(()),
            watches: Mutex::new(()),
        }))
    }

    pub(crate) fn writable(&self) -> bool {
        self.0.writable
    }

    async fn snapshot(&self, params: Params) -> Result<Snapshot, Failure> {
        let (address, onroad) = tokio::task::spawn_blocking(move || {
            Ok::<_, carrot_platform::ReadError>((params.obd_address()?, params.obd_onroad()?))
        })
        .await
        .map_err(|_| Failure::Unavailable)?
        .map_err(|_| Failure::Unavailable)?;
        // obdd may still be publishing the previous dongle while the selection changes.
        let live = if address.is_empty() {
            None
        } else {
            self.0.queue.live().await?.filter(|v| {
                // obdd derives mac from the GATT device path. A paired Classic
                // adapter uses RFCOMM and publishes an explicit empty string.
                match v["mac"].as_str() {
                    Some("") => v["connected"] != true || v["state"] == "polling",
                    Some(mac) => mac.eq_ignore_ascii_case(&address),
                    None => false,
                }
            })
        };
        Ok(Snapshot {
            address,
            onroad,
            live,
        })
    }

    pub(crate) async fn status(&self, params: Params) -> Result<ObdStatus, Failure> {
        Ok(self.snapshot(params).await?.status(""))
    }

    pub(crate) async fn watch(
        &self,
        params: Params,
        input: ObdWatch,
    ) -> Result<ObdStatus, Failure> {
        if !self.writable() {
            return Err(Failure::Unavailable);
        }
        if input.owner.len() != 32
            || !input
                .owner
                .bytes()
                .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
        {
            return Err(Failure::Invalid);
        }
        let _guard = self.0.watches.lock().await;
        if input.ecu.is_empty() {
            // Ending this view's watch must work even after the adapter drops out.
            self.0.queue.watch(&input.owner, None).await?;
            return self.status(params).await;
        }
        let ecu = catalog::watch(&input.ecu)?;
        let snapshot = self.snapshot(params).await?;
        snapshot.connected()?;
        self.0.queue.watch(&input.owner, Some(ecu)).await?;
        Ok(snapshot.status(&input.ecu))
    }

    pub(crate) async fn ask(&self, params: Params, input: ObdRequest) -> Result<ObdReply, Failure> {
        if !self.writable() {
            return Err(Failure::Unavailable);
        }
        // Do not queue work behind a slow or unanswered adapter request.
        let _guard = self.0.reads.try_lock().map_err(|_| Failure::Conflict)?;
        let snapshot = self.snapshot(params).await?;
        let live = snapshot.connected()?;
        let ecu = catalog::request(&input.ecu, &input.req, text(live, "profile"))?;
        self.0.queue.ask(ecu, &input.req).await
    }
}

fn text<'a>(sample: &'a Value, field: &str) -> &'a str {
    sample[field].as_str().unwrap_or_default()
}

fn series(sample: &Value, key: &str, limit: usize) -> Vec<Option<f64>> {
    sample[key]
        .as_array()
        .into_iter()
        .flatten()
        .take(limit)
        .map(Value::as_f64)
        .collect()
}

impl Snapshot {
    fn connected(&self) -> Result<&Value, Failure> {
        self.live
            .as_ref()
            .filter(|live| live["connected"] == true)
            .ok_or(Failure::Conflict)
    }

    fn status(self, watching: &str) -> ObdStatus {
        let mut status = ObdStatus {
            address: self.address,
            onroad: self.onroad,
            ecus: catalog::catalog(),
            ident: catalog::ident(),
            quick_ident: catalog::quick_ident(),
            ..Default::default()
        };
        let Some(live) = self.live else { return status };
        status.running = true;
        status.connected = live["connected"] == true;
        status.state = match text(&live, "state") {
            state @ ("radio" | "searching" | "connecting" | "polling" | "off" | "waiting") => state,
            state if state.starts_with("error:") => "error",
            _ => "",
        }
        .into();
        if !text(&live, "lastError").is_empty() || status.state == "error" {
            status.last_error = "link".into();
        }
        status.dongle = text(&live, "dongle")
            .chars()
            .filter(|c| !c.is_control())
            .take(248)
            .collect();
        status.qps = live["qps"].as_f64().filter(|qps| *qps >= 0.0);
        if !status.connected {
            return status;
        }
        if let profile @ ("ev" | "ice") = text(&live, "profile") {
            status.profile = profile.into();
            status.mode01 = catalog::mode01(profile);
        }
        if !watching.is_empty() {
            status.watching = watching.into();
            status.rows = catalog::watched_rows(watching, &live);
        }
        // Retain null slots. Removing a missing block would renumber every later cell.
        status.cells = series(&live, "cellVoltages", 192);
        status.temperatures = series(&live, "moduleTemps", 16);
        status.deterioration = series(&live, "moduleDeterioration", 32);
        if let Some(wheels) = live["tires"].as_array()
            && let Ok(tires) = wheels
                .iter()
                .take(4)
                .map(|wheel| {
                    let [psi, temperature] = serde_json::from_value::<[f64; 2]>(wheel.clone())?;
                    Ok::<_, serde_json::Error>(ObdTire { psi, temperature })
                })
                .collect::<Result<Vec<_>, _>>()
        {
            status.tires = tires;
        }
        for key in MEASUREMENTS {
            if let Some(value) = live[*key].as_f64() {
                status.values.insert((*key).into(), value);
            }
        }
        status
    }
}

// Numeric measurements published by obd/decode.py, excluding internal timestamps and raw frames.
const MEASUREMENTS: &[&str] = &[
    "socBms",
    "socDisplay",
    "soh",
    "packCurrent",
    "packVoltage",
    "packPower",
    "requestedChargeCurrent",
    "availChargePower",
    "availDischargePower",
    "remainingEnergy",
    "battTempMax",
    "battTempMin",
    "battHeaterTemp",
    "cellVoltageMax",
    "cellVoltageMin",
    "cellVoltageMaxNo",
    "cellVoltageMinNo",
    "auxBatteryVoltage",
    "isolationKohm",
    "cumChargeAh",
    "cumDischargeAh",
    "cumEnergyCharged",
    "cumEnergyDischarged",
    "operatingHours",
    "motorRpmRear",
    "motorRpmFront",
    "motorTorque",
    "mcuTemp",
    "dcLinkVoltage",
    "inverterCapVoltage",
    "indoorTemp",
    "outdoorTemp",
    "engineRpm",
    "coolantTemp",
    "engineLoad",
    "intakeAirTemp",
    "fuelLevel",
    "controlModuleVoltage",
    "ambientAirTemp",
    "deteriorationMinCellNo",
    "deteriorationMaxCellNo",
    "deteriorationMin",
    "deteriorationMax",
];
