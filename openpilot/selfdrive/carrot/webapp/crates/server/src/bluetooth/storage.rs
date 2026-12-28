//! Shared files for the Python HID daemon. Only the daemon writes command journals.
mod b1;
use super::{Failure, address, valid_address};
pub(crate) use b1::require_stationary;
use carrot_platform::{
    ReadError, lock_exclusive,
    transfer::{Transfer, TransferError},
};
use carrot_protocol::bluetooth::RemoteConfig;
use rustix::{
    fs::{AtFlags, Mode, OFlags, open, openat, renameat, unlinkat},
    time::{ClockId, clock_gettime},
};
use serde_json::{Value, json};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, File},
    io::Write,
    path::{Path, PathBuf},
    time::Duration,
};

const LIMIT: u64 = 256 * 1024;
const SESSION: f64 = 120.0;
type Devices = BTreeMap<String, RemoteConfig>;

pub(super) struct Storage {
    config: PathBuf,
    runtime: PathBuf,
}

pub(super) fn now() -> f64 {
    // Python time.monotonic(), excluding time spent suspended.
    let t = clock_gettime(ClockId::Monotonic);
    t.tv_sec as f64 + t.tv_nsec as f64 / 1e9
}

fn token_base(token: &str) -> Option<&str> {
    let base = token
        .strip_suffix("@long")
        .or_else(|| token.strip_suffix("@double"))
        .unwrap_or(token);
    let digits =
        |s: &str, max| (1..=max).contains(&s.len()) && s.bytes().all(|b| b.is_ascii_digit());
    let valid = if let Some(code) = base.strip_prefix("key:") {
        digits(code, 4) && code.parse::<u16>().is_ok_and(|n| n <= 767)
    } else if let Some(coords) = base.strip_prefix("tap:") {
        coords
            .split_once(':')
            .is_some_and(|(x, y)| digits(x, 5) && digits(y, 5))
    } else {
        matches!(
            base,
            "up" | "down"
                | "left"
                | "right"
                | "center"
                | "1"
                | "2"
                | "swipe:x+"
                | "swipe:x-"
                | "swipe:y+"
                | "swipe:y-"
        )
    };
    valid.then_some(base)
}

fn valid_action(action: &str) -> bool {
    matches!(
        action,
        "none"
            | "laneLeft"
            | "laneRight"
            | "blinkerLeft"
            | "blinkerRight"
            | "paddleDecel"
            | "carrotCruise"
            | "hazard"
            | "hazardFast"
            | "bvmLeft"
            | "bvmRight"
    ) || matches!(
        action.strip_suffix("Long").unwrap_or(action),
        "accelCruise" | "decelCruise" | "gapAdjustCruise" | "lfaButton" | "cancel"
    )
}

fn validate(mut config: RemoteConfig) -> Result<RemoteConfig, Failure> {
    if !matches!(config.profile.as_str(), "generic" | "yiser-j6") || config.mapping.len() > 192 {
        return Err(Failure::Invalid);
    }
    let mut buttons = BTreeSet::new();
    for (token, action) in &config.mapping {
        buttons.insert(token_base(token).ok_or(Failure::Invalid)?);
        if buttons.len() > 64 || !valid_action(action) {
            return Err(Failure::Invalid);
        }
    }
    config.name = config.name.chars().take(80).collect();
    Ok(config)
}

fn decode(mac: &str, mut raw: Value) -> Result<RemoteConfig, Failure> {
    let device = raw.as_object_mut().ok_or(Failure::Unavailable)?;
    device.entry("name").or_insert_with(|| json!(mac));
    device.entry("enabled").or_insert(Value::Bool(false));
    device.entry("mapping").or_insert_with(|| json!({}));
    // Older profiles predate the gesture switches. Explicit false must win.
    if !device.contains_key("gestures") {
        let mapping = device["mapping"].as_object().ok_or(Failure::Unavailable)?;
        let assigned = |suffix: &str| {
            mapping
                .iter()
                .any(|(k, v)| k.ends_with(suffix) && v != "none")
        };
        let gestures = json!({"double": assigned("@double"), "long": assigned("@long")});
        device.insert("gestures".into(), gestures);
    }
    // Serde also accepts a struct from a positional sequence, unlike the daemon.
    if !device["gestures"].is_object() {
        return Err(Failure::Unavailable);
    }
    device.retain(|key, _| {
        matches!(
            key.as_str(),
            "name" | "enabled" | "profile" | "mapping" | "gestures"
        )
    });
    let config = serde_json::from_value(raw).map_err(|_| Failure::Unavailable)?;
    validate(config).map_err(|_| Failure::Unavailable)
}

fn read(path: &Path) -> Result<Option<Value>, Failure> {
    let root = path.parent().ok_or(Failure::Unavailable)?;
    let name = path
        .file_name()
        .and_then(|s| s.to_str())
        .ok_or(Failure::Unavailable)?;
    let transfer = match Transfer::open(root, name, LIMIT) {
        Ok(transfer) => transfer,
        Err(TransferError::Source(ReadError::MissingFile)) => return Ok(None),
        Err(_) => return Err(Failure::Unavailable),
    };
    let mut bytes = Vec::new();
    transfer
        .copy_to(&mut bytes, |_| true)
        .map_err(|_| Failure::Unavailable)?;
    // The daemon renames without a sync, so a power cut can leave a new file empty.
    if bytes.is_empty() {
        return Ok(None);
    }
    serde_json::from_slice(&bytes)
        .map(Some)
        .map_err(|_| Failure::Unavailable)
}

fn directory(path: &Path) -> Result<File, Failure> {
    fs::create_dir_all(path).map_err(|_| Failure::Unavailable)?;
    let flags = OFlags::RDONLY | OFlags::DIRECTORY | OFlags::CLOEXEC | OFlags::NOFOLLOW;
    open(path, flags, Mode::empty())
        .map(File::from)
        .map_err(|_| Failure::Unavailable)
}

fn publish(path: &Path, value: &Value) -> Result<(), Failure> {
    let bytes = serde_json::to_vec(value).map_err(|_| Failure::Unavailable)?;
    if bytes.len() as u64 > LIMIT {
        return Err(Failure::Unavailable);
    }
    let dir = directory(path.parent().ok_or(Failure::Unavailable)?)?;
    let name = path.file_name().ok_or(Failure::Unavailable)?;
    let temp = format!(
        ".bluetooth-{:016x}.tmp",
        getrandom::u64().map_err(|_| Failure::Unavailable)?
    );
    let flags = OFlags::WRONLY | OFlags::CREATE | OFlags::EXCL | OFlags::CLOEXEC;
    let mut file = File::from(
        openat(&dir, &temp, flags, Mode::RUSR | Mode::WUSR).map_err(|_| Failure::Unavailable)?,
    );
    let result = (|| -> std::io::Result<()> {
        file.write_all(&bytes)?;
        file.sync_all()?;
        renameat(&dir, &temp, &dir, name)?;
        dir.sync_all()
    })();
    if result.is_err() {
        let _ = unlinkat(&dir, &temp, AtFlags::empty());
    }
    result.map_err(|_| Failure::Unavailable)
}

impl Storage {
    pub(super) fn new(config: PathBuf, runtime: PathBuf) -> Self {
        Self { config, runtime }
    }

    // Serialize read-modify-write operations across web server workers.
    fn writer(&self) -> Result<File, Failure> {
        let dir = directory(&self.runtime)?;
        lock_exclusive(&dir, Duration::from_secs(2)).map_err(|_| Failure::Unavailable)?;
        Ok(dir)
    }

    fn load(&self) -> Result<(Value, Devices), Failure> {
        let mut doc = read(&self.config)?.unwrap_or_else(|| json!({}));
        let fields = doc.as_object_mut().ok_or(Failure::Unavailable)?;
        let devices = fields
            .entry("devices")
            .or_insert_with(|| json!({}))
            .as_object_mut()
            .ok_or(Failure::Unavailable)?;
        if devices.len() > 16 {
            return Err(Failure::Unavailable);
        }
        let mut configs = Devices::new();
        for (key, raw) in std::mem::take(devices) {
            let mac = address(&key).map_err(|_| Failure::Unavailable)?;
            configs.insert(mac.clone(), decode(&mac, raw.clone())?);
            if devices.insert(mac, raw).is_some() {
                return Err(Failure::Unavailable);
            }
        }
        Ok((doc, configs))
    }

    pub(super) fn configs(&self) -> Result<Devices, Failure> {
        Ok(self.load()?.1)
    }

    pub(super) fn save(&self, mac: &str, config: RemoteConfig) -> Result<(), Failure> {
        let mac = address(mac)?;
        let config = validate(config)?;
        let _lock = self.writer()?;
        let (mut doc, devices) = self.load()?;
        if devices.len() >= 16 && !devices.contains_key(&mac) {
            return Err(Failure::Invalid);
        }
        doc["version"] = json!(1);
        doc["devices"][&mac] = json!(config);
        publish(&self.config, &doc)?;
        self.cancel_pending(&mac)
    }

    pub(super) fn forget(&self, mac: &str) -> Result<(), Failure> {
        let mac = address(mac)?;
        let _lock = self.writer()?;
        self.end(Some(&mac))?;
        let (mut doc, _) = self.load()?;
        if doc["devices"]
            .as_object_mut()
            .ok_or(Failure::Unavailable)?
            .remove(&mac)
            .is_some()
        {
            doc["version"] = json!(1);
            publish(&self.config, &doc)?;
        }
        Ok(())
    }

    fn cancel_pending(&self, mac: &str) -> Result<(), Failure> {
        let path = self.runtime.join("cancelled.json");
        let mut cancelled = read(&path)?.unwrap_or_else(|| json!({}));
        cancelled
            .as_object_mut()
            .ok_or(Failure::Unavailable)?
            .insert(mac.into(), json!(now()));
        publish(&path, &cancelled)
    }

    fn end(&self, mac: Option<&str>) -> Result<(), Failure> {
        if let Some(target) = mac {
            self.cancel_pending(target)?;
        }
        let path = self.runtime.join("learn.json");
        let session = read(&path)?.unwrap_or(Value::Null);
        let learning = session["address"].as_str().filter(|s| valid_address(s));
        if let Some(target) = learning.filter(|s| mac.is_none_or(|m| m == *s)) {
            if mac.is_none() {
                self.cancel_pending(target)?;
            }
            publish(&path, &json!({}))?;
        }
        Ok(())
    }

    pub(super) fn cancel(&self, mac: &str) -> Result<(), Failure> {
        let mac = address(mac)?;
        let _lock = self.writer()?;
        self.end(Some(&mac))
    }

    pub(super) fn stop_learning(&self) -> Result<(), Failure> {
        let _lock = self.writer()?;
        self.end(None)
    }

    pub(super) fn learn(&self, mac: &str, enabled: bool) -> Result<(), Failure> {
        let mac = address(mac)?;
        let lock = self.writer()?;
        if !self.configs()?.contains_key(&mac) {
            return Err(Failure::Missing);
        }
        if !enabled {
            return self.end(Some(&mac));
        }
        let start = now();
        let until = start + SESSION;
        publish(
            &self.runtime.join("learn.json"),
            &json!({"address": mac, "until": until}),
        )?;
        self.cancel_pending(&mac)?;
        drop(lock);
        // The daemon looks for a session every 0.25 s, and until then a press drives the car.
        // The page says that it does not as soon as this returns.
        while now() - start < 1.0
            && self
                .daemon()
                .is_some_and(|state| !taken(&state, &mac, until))
        {
            std::thread::sleep(Duration::from_millis(20));
        }
        Ok(())
    }

    /// What the running daemon last wrote.
    fn daemon(&self) -> Option<Value> {
        let state = read(&self.runtime.join("status.json")).ok().flatten()?;
        (state["stopped"] != true && (0.0..2.0).contains(&(now() - state["time"].as_f64()?)))
            .then_some(state)
    }

    pub(super) fn runtime(&self) -> (Option<String>, Option<String>) {
        let Some(session) = read(&self.runtime.join("learn.json")).ok().flatten() else {
            return (None, None);
        };
        let (Some(mac), Some(until)) = (session["address"].as_str(), session["until"].as_f64())
        else {
            return (None, None);
        };
        if !valid_address(mac) || !(0.0..SESSION).contains(&(now() - (until - SESSION))) {
            return (None, None);
        }
        let button = self.daemon().and_then(|state| learned(&state, mac, until));
        (Some(mac.into()), button)
    }
}

/// Whether the daemon keeps the presses of this session from the car.
fn taken(state: &Value, mac: &str, until: f64) -> bool {
    let session = &state["learning"];
    session["address"] == mac
        && session["until"]
            .as_f64()
            .is_some_and(|end| (end - until).abs() <= 1e-9)
}

fn learned(state: &Value, mac: &str, until: f64) -> Option<String> {
    let stamp = state["time"].as_f64()?;
    let start = until - SESSION;
    if !taken(state, mac, until) {
        return None;
    }
    let event = state["last_events"]
        .get(mac)
        .unwrap_or(&state["last_event"]);
    let token = event["button"].as_str()?;
    (event["address"] == mac
        && event["reason"] == "test"
        && event["emitted"] == false
        && (start..=stamp).contains(&event["time"].as_f64()?)
        && token_base(token).is_some())
    .then(|| token.to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::{PermissionsExt, symlink};

    const A: &str = "AA:BB:CC:DD:EE:01";
    const B: &str = "AA:BB:CC:DD:EE:02";

    struct Fixture(PathBuf);

    impl Fixture {
        fn new() -> Self {
            let root = std::env::temp_dir().join(format!("bt-{:016x}", getrandom::u64().unwrap()));
            fs::create_dir(&root).unwrap();
            Self(root)
        }

        fn storage(&self) -> Storage {
            Storage::new(self.0.join("bluetooth.json"), self.0.join("runtime"))
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) {
            fs::remove_dir_all(&self.0).unwrap();
        }
    }

    fn config() -> RemoteConfig {
        decode(
            A,
            json!({"profile": "generic", "mapping": {"key:30@long": "blinkerLeft", "key:31": "hazard",
                "key:32": "hazardFast", "key:33": "bvmLeft", "key:34@long": "bvmRight"}}),
        )
        .unwrap()
    }

    #[test]
    fn changing_one_remote_preserves_legacy_peers_and_command_journals() {
        let root = Fixture::new();
        let store = root.storage();
        let peer = json!({"profile": "yiser-j6", "mapping": {"1@double": "cancelLong", "2@long": "none"}, "other": 1});
        publish(
            &store.config,
            &json!({"devices": {(B): peer}, "other": true}),
        )
        .unwrap();
        let journal = store.runtime.join("cruise.json");
        let commands = json!({"events": [{"address": A}, {"address": B}]});
        publish(&journal, &commands).unwrap();
        let mut first = config();
        first.gestures.long = false;
        store.save(&A.to_ascii_lowercase(), first.clone()).unwrap();
        let devices = store.configs().unwrap();
        assert_eq!(devices[A], first);
        assert!(devices[B].gestures.double && !devices[B].gestures.long);
        assert_eq!(
            fs::metadata(&store.config).unwrap().permissions().mode() & 0o777,
            0o600
        );
        store.cancel(B).unwrap();
        store.forget(A).unwrap();
        let doc = read(&store.config).unwrap().unwrap();
        assert_eq!(doc["devices"], json!({(B): peer}));
        assert_eq!(doc["other"], true);
        let cutoffs = read(&store.runtime.join("cancelled.json"))
            .unwrap()
            .unwrap();
        assert!(cutoffs[A].is_number() && cutoffs[B].is_number());
        assert_eq!(read(&journal).unwrap(), Some(commands));
    }

    #[test]
    fn invalid_settings_never_replace_an_existing_config() {
        let root = Fixture::new();
        let store = root.storage();
        let mut remote = config();
        remote.mapping = (0..64)
            .flat_map(|n| {
                ["", "@double", "@long"]
                    .map(move |suffix| (format!("key:{n}{suffix}"), "none".to_owned()))
            })
            .collect();
        store.save(A, remote.clone()).unwrap();
        let saved = fs::read(&store.config).unwrap();
        remote.mapping.remove("key:0@long");
        remote.mapping.insert("key:767".into(), "cancel".into());
        assert!(matches!(store.save(A, remote), Err(Failure::Invalid)));
        for (token, action) in [
            ("key:768", "none"),
            ("key:+1", "none"),
            ("tap:1:234567", "none"),
            ("up@long@double", "none"),
            ("swipe:x+", "laneLeftLong"),
            ("1", "unknown"),
        ] {
            let mut bad = config();
            bad.mapping.insert(token.into(), action.into());
            assert!(matches!(store.save(A, bad), Err(Failure::Invalid)));
        }
        assert_eq!(fs::read(&store.config).unwrap(), saved);
        let malformed =
            json!({"devices": {(A): {"profile":"generic", "gestures":{"long":1,"double":false}}}});
        publish(&store.config, &malformed).unwrap();
        assert!(matches!(store.save(B, config()), Err(Failure::Unavailable)));
        assert_eq!(read(&store.config).unwrap(), Some(malformed));
        let linked = root.0.join("linked");
        symlink(&store.config, &linked).unwrap();
        assert!(matches!(read(&linked), Err(Failure::Unavailable)));
    }

    #[test]
    fn files_emptied_by_a_power_cut_count_as_missing() {
        let root = Fixture::new();
        let store = root.storage();
        for name in ["bluetooth.json", "b1-discovery.json", "b1-monitor.json"] {
            fs::write(root.0.join(name), "").unwrap();
        }
        assert!(store.configs().unwrap().is_empty());
        assert_eq!(store.b1_status().unwrap().state, "idle");
        store.save(A, config()).unwrap();
        assert_eq!(store.configs().unwrap()[A], config());
    }

    #[test]
    fn learning_starts_when_the_daemon_holds_the_presses_back() {
        let root = Fixture::new();
        let store = root.storage();
        store.save(A, config()).unwrap();
        let status = store.runtime.join("status.json");
        let driving = || json!({"time": now(), "learning": {}});
        publish(&status, &driving()).unwrap();
        std::thread::scope(|scope| {
            scope.spawn(|| {
                std::thread::sleep(Duration::from_millis(250));
                let session = read(&store.runtime.join("learn.json")).unwrap();
                publish(&status, &json!({"time": now(), "learning": session})).unwrap();
            });
            store.learn(A, true).unwrap();
            let session = read(&store.runtime.join("learn.json")).unwrap().unwrap();
            assert_eq!(read(&status).unwrap().unwrap()["learning"], session);
        });
        // A daemon that never answers does not hold the page for long.
        publish(&status, &driving()).unwrap();
        let start = now();
        store.learn(A, true).unwrap();
        assert!((1.0..2.0).contains(&(now() - start)));
    }

    #[test]
    fn learning_requires_a_fresh_matching_test_and_stops_immediately() {
        let root = Fixture::new();
        let store = root.storage();
        assert!(matches!(store.learn(A, true), Err(Failure::Missing)));
        store.save(A, config()).unwrap();
        let start = now();
        store.learn(A, true).unwrap();
        let saved = now();
        let pending = (Some(A.to_owned()), None);
        assert_eq!(store.runtime(), pending);
        let session = read(&store.runtime.join("learn.json")).unwrap().unwrap();
        let until = session["until"].as_f64().unwrap();
        // The write may block on filesystem sync. Measure from the call,
        // not from a later read of the session and runtime files.
        assert!((start + 120.0..=saved + 120.0).contains(&until));
        let status = store.runtime.join("status.json");
        let stamp = now();
        let event = json!({"time": stamp, "address": A, "button":"tap:25:500@double", "reason":"test", "emitted":false});
        let state = json!({"time":stamp, "learning": session, "last_events": {(A):event}});
        publish(&status, &state).unwrap();
        assert_eq!(
            store.runtime(),
            (Some(A.into()), Some("tap:25:500@double".into()))
        );
        for (field, wrong) in [
            ("reason", json!("sent")),
            ("emitted", json!(true)),
            ("address", json!(B)),
            ("time", json!(until - SESSION - 1.0)),
            ("button", json!("key:999")),
        ] {
            let mut bad = state.clone();
            bad["last_events"][A][field] = wrong;
            assert_eq!(learned(&bad, A, until), None);
        }
        let mut stale = state.clone();
        stale["time"] = json!(stamp - 3.0);
        publish(&status, &stale).unwrap();
        assert_eq!(store.runtime(), pending);
        store.cancel(B).unwrap();
        assert_eq!(store.runtime().0.as_deref(), Some(A));
        store.learn(A, false).unwrap();
        assert_eq!(store.runtime(), (None, None));
        store.learn(A, true).unwrap();
        assert_eq!(store.runtime(), pending);
        store.stop_learning().unwrap();
        assert_eq!(store.runtime(), (None, None));
        store.learn(A, true).unwrap();
        store.cancel(A).unwrap();
        assert_eq!(store.runtime(), (None, None));
    }
}
