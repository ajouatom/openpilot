//! The Carrot Web OBD tool's file queue (obd/obdd.py serve, watched, live), served between polls:
//! req_<id>.json -> res_<id>.json (one diag::check()-ed request each), watch.json (the ECU whose DIDs the open tab
//! wants, dropped after WATCH_TTL_S without a rewrite), live.json (snapshot + raw DIDs + link stats, ~1 Hz).
use crate::{
    decode::Key,
    diag_decode::{dids, hex, round},
    obdd::Snapshot,
};
use serde_json::{json, Map, Value};
use std::{
    collections::BTreeMap,
    fs,
    path::Path,
    time::{SystemTime, UNIX_EPOCH},
};

pub const WATCH_TTL_S: f64 = 30.0;
/// Watched-tab DIDs read per cycle, oldest first (the dongle does ~1.9 queries/s).
pub const EXTRA_PER_CYCLE: usize = 2;

/// Wall-clock seconds: live.json's freshness across processes, and what watch.json's mtime is.
pub fn wall() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |elapsed| elapsed.as_secs_f64())
}

/// `.name.tmp`, then renamed over `name`.
pub fn write(dir: &Path, name: &str, value: &Value) -> std::io::Result<()> {
    let temporary = dir.join(format!(".{name}.tmp"));
    fs::write(&temporary, serde_json::to_vec(value)?)?;
    fs::rename(temporary, dir.join(name))
}

/// The oldest request: ids are time-ordered, so the smallest req_<id>.json name.
pub fn oldest(dir: &Path) -> Option<String> {
    let names = fs::read_dir(dir)
        .ok()?
        .filter_map(|entry| entry.ok()?.file_name().into_string().ok());
    names
        .filter(|name| name.starts_with("req_") && name.ends_with(".json"))
        .min()
}

/// A request's ECU and command; the wrong types are refused in diag.check's words.
pub fn fields(request: &Value) -> Result<(u16, String), String> {
    let ecu = request.get("ecu").unwrap_or(&Value::Null);
    let Some(address) = ecu.as_u64().and_then(|ecu| u16::try_from(ecu).ok()) else {
        return Err(format!("unknown ECU {ecu}"));
    };
    match request.get("req").and_then(Value::as_str) {
        Some(req) => Ok((address, req.to_owned())),
        None => Err("request must be hex text".into()),
    }
}

/// The ECU-data tab's heartbeat -> that ECU's known DIDs; nothing once the tab stops rewriting watch.json.
pub fn watched(dir: &Path) -> Vec<Key> {
    let path = dir.join("watch.json");
    let Ok(modified) = fs::metadata(&path).and_then(|meta| meta.modified()) else {
        return Vec::new();
    };
    let age = SystemTime::now()
        .duration_since(modified)
        .unwrap_or_default();
    if age.as_secs_f64() > WATCH_TTL_S {
        return Vec::new();
    }
    let ecu = fs::read(&path)
        .ok()
        .and_then(|bytes| serde_json::from_slice::<Value>(&bytes).ok())
        .and_then(|watch| watch.get("ecu")?.as_u64())
        .and_then(|ecu| u16::try_from(ecu).ok());
    ecu.map_or_else(Vec::new, |ecu| {
        dids(ecu).iter().map(|did| (ecu, *did)).collect()
    })
}

/// What the web tool shows next to the snapshot.
pub struct Stats<'a> {
    pub qps: f64,
    pub last_error: &'a str,
    /// The link's (name, MAC).
    pub dongle: &'a (String, String),
}

/// live.json: the snapshot as decode.py names it (unknown values left out, NaN in a list as null) without raw,
/// the link stats, and every DID read with its age.
pub fn live(
    snapshot: &Snapshot,
    latest: &BTreeMap<Key, (Vec<u8>, f64)>,
    now: f64,
    stats: &Stats<'_>,
) -> Value {
    let values = &snapshot.values;
    let mut out = Map::new();
    for (name, value) in &values.numbers {
        out.insert((*name).into(), json!(value));
    }
    let lists = [
        ("moduleTemps", &values.module_temps),
        ("cellVoltages", &values.cell_voltages),
        ("moduleDeterioration", &values.module_deterioration),
    ];
    for (name, list) in lists.into_iter().filter(|(_, list)| !list.is_empty()) {
        out.insert(name.into(), json!(list));
    }
    if !values.tires.is_empty() {
        out.insert("tires".into(), json!(values.tires));
    }
    let dids: Map<String, Value> = latest
        .iter()
        .map(|((ecu, did), (payload, at))| {
            let age = round(now - at, 1);
            (format!("{ecu:03X}:{did:04X}"), json!([hex(payload), age]))
        })
        .collect();
    for (name, value) in [
        ("state", json!(snapshot.state)),
        ("connected", json!(snapshot.connected)),
        ("profile", json!(snapshot.profile)),
        ("tiresMonoTime", json!(snapshot.tires_mono_time)),
        ("time", json!(wall())),
        ("qps", json!(round(stats.qps, 2))),
        ("lastError", json!(stats.last_error)),
        ("dongle", json!(stats.dongle.0)),
        ("mac", json!(stats.dongle.1)),
        ("dids", Value::Object(dids)),
    ] {
        out.insert(name.into(), value);
    }
    Value::Object(out)
}
