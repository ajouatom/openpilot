//! Verify the actual listener before accepting a trial release.
use carrot_platform::BRIGHTNESS_KEY;
use carrot_protocol::{Capabilities, Health, PROTOCOL_VERSION, settings::SettingValue};
use rustix::fs::{Mode, OFlags, open, openat};
use serde::{
    Deserialize,
    de::{DeserializeOwned, IgnoredAny},
};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::File,
    io::{self, Read},
    net::SocketAddr,
    path::Path,
    time::{Duration, Instant},
};

const BUDGET: Duration = Duration::from_secs(2);
const MAX_PAGE: u64 = 8 * 1024 * 1024;

pub(super) async fn check(
    addr: SocketAddr,
    build: &str,
    dir: &Path,
    brightness: bool,
) -> io::Result<()> {
    let probe = Probe {
        addr,
        deadline: Instant::now() + BUDGET,
    };
    let build = build.to_owned();
    let dir = dir.to_owned();
    // The manager can serve the requests on this same current-thread runtime.
    let task = tokio::task::spawn_blocking(move || probe.verify(&build, &dir, brightness));
    tokio::time::timeout(BUDGET, task)
        .await
        .map_err(|_| io::ErrorKind::TimedOut)?
        .map_err(io::Error::other)?
}

struct Probe {
    addr: SocketAddr,
    deadline: Instant,
}

impl Probe {
    fn get(&self, path: &str, mime: &str, limit: u64) -> io::Result<Vec<u8>> {
        let remaining = self
            .deadline
            .checked_duration_since(Instant::now())
            .ok_or(io::ErrorKind::TimedOut)?;
        let agent: ureq::Agent = ureq::Agent::config_builder()
            .proxy(None)
            .max_redirects(0)
            .timeout_global(Some(remaining))
            .build()
            .into();
        let mut response = agent
            .get(format!("http://{}{path}", self.addr))
            .call()
            .map_err(io::Error::other)?;
        if response.status() != 200 || response.body().mime_type() != Some(mime) {
            return Err(io::Error::other(format!("unexpected response at {path}")));
        }
        response
            .body_mut()
            .with_config()
            .limit(limit)
            .read_to_vec()
            .map_err(io::Error::other)
    }

    fn json<T: DeserializeOwned>(&self, path: &str, limit: u64) -> io::Result<T> {
        Ok(serde_json::from_slice(&self.get(
            path,
            "application/json",
            limit,
        )?)?)
    }

    fn verify(&self, build: &str, dir: &Path, brightness: bool) -> io::Result<()> {
        let health: Health = self.json("/api/v1/health", 4096)?;
        if health.server_build_id != build {
            return Err(io::Error::other("trial build mismatch"));
        }
        let caps = self.json("/api/v1/capabilities", 16 * 1024)?;
        check_capabilities(&caps, build, brightness)?;
        self.pages(dir)?;
        let settings: Snapshot = self.json("/api/v1/settings/snapshot", 2 * 1024 * 1024)?;
        if !settings.usable(brightness) {
            return Err(io::Error::other("trial settings mismatch"));
        }
        let status: Value = self.json("/api/v1/system/status", 64 * 1024)?;
        // A missing or expired vehicle signal must not cause a web rollback.
        match status["runtime"]["state"].as_str() {
            Some("unavailable" | "invalid" | "stale" | "live") => Ok(()),
            _ => Err(io::Error::other("missing trial runtime status")),
        }
    }

    fn pages(&self, dir: &Path) -> io::Result<()> {
        let flags = OFlags::RDONLY | OFlags::CLOEXEC | OFlags::NONBLOCK | OFlags::NOFOLLOW;
        let root = open(dir.join("static"), flags | OFlags::DIRECTORY, Mode::empty())?;
        for (path, name) in [("/settings", "index.html"), ("/intro", "intro.html")] {
            let file = File::from(openat(&root, name, flags | OFlags::NOCTTY, Mode::empty())?);
            let meta = file.metadata()?;
            if !meta.is_file() || !(1..=MAX_PAGE).contains(&meta.len()) {
                return Err(io::Error::other(format!("invalid packaged {name}")));
            }
            let mut expected = Vec::new();
            file.take(meta.len() + 1).read_to_end(&mut expected)?;
            if expected.len() as u64 != meta.len()
                || self.get(path, "text/html", meta.len() + 1)? != expected
            {
                return Err(io::Error::other(format!("trial page mismatch at {path}")));
            }
        }
        Ok(())
    }
}

fn check_capabilities(caps: &Capabilities, build: &str, brightness: bool) -> io::Result<()> {
    // Use the same pinned contract as release verification. Preview is a read
    // that takes a backup in the POST body. No other POST is needed in a trial.
    let schema: Value = serde_json::from_slice(include_bytes!("../../../../schemas/openapi.json"))?;
    let mut allowed: BTreeSet<_> = schema["paths"]
        .as_object()
        .ok_or_else(|| io::Error::other("missing trial API paths"))?
        .values()
        .filter_map(|route| route["get"]["operationId"].as_str())
        .collect();
    allowed.insert("preview_backup");
    if brightness {
        allowed.insert("update_setting");
    }
    let has = |name: &str| caps.supported_features.iter().any(|f| f == name);
    if caps.server_build_id != build
        || caps.protocol_version != PROTOCOL_VERSION
        || !has("settings_snapshot")
        || !has("system_status")
        || has("update_setting") != brightness
        || caps
            .supported_features
            .iter()
            .any(|f| !allowed.contains(f.as_str()))
    {
        return Err(io::Error::other("trial capability mismatch"));
    }
    Ok(())
}

#[derive(Deserialize)]
struct Snapshot {
    items: BTreeMap<String, IgnoredAny>,
    values: BTreeMap<String, SettingValue>,
    #[serde(default)]
    versions: BTreeMap<String, String>,
    #[serde(default)]
    can_customize: bool,
}

impl Snapshot {
    fn usable(&self, brightness: bool) -> bool {
        if self.can_customize
            || self.values.is_empty()
            || self.values.keys().any(|key| !self.items.contains_key(key))
        {
            return false;
        }
        if !brightness {
            return self.versions.is_empty();
        }
        self.versions.len() == 1
            && self
                .versions
                .get(BRIGHTNESS_KEY)
                .is_some_and(|s| !s.is_empty())
            && matches!(
                self.values.get(BRIGHTNESS_KEY),
                Some(SettingValue::Number(_))
            )
    }
}

#[test]
fn writable_features_and_individual_versions_must_match_the_trial() {
    let mut caps = Capabilities {
        server_build_id: "test".into(),
        protocol_version: PROTOCOL_VERSION,
        supported_features: vec![
            "settings_snapshot".into(),
            "system_status".into(),
            "preview_backup".into(),
        ],
    };
    let mut settings: Snapshot = serde_json::from_value(serde_json::json!({
        "items": { (BRIGHTNESS_KEY): {} },
        "values": { (BRIGHTNESS_KEY): 37 },
    }))
    .unwrap();
    assert!(check_capabilities(&caps, "test", false).is_ok());
    assert!(settings.usable(false));
    assert!(!settings.usable(true));
    caps.supported_features.push("update_setting".into());
    settings.versions.insert(BRIGHTNESS_KEY.into(), "v1".into());
    assert!(check_capabilities(&caps, "test", true).is_ok());
    assert!(settings.usable(true));
    assert!(check_capabilities(&caps, "test", false).is_err());
    assert!(!settings.usable(false));
    settings.versions.insert("other".into(), "v2".into());
    caps.supported_features.push("update_preferences".into());
    assert!(!settings.usable(true));
    assert!(check_capabilities(&caps, "test", true).is_err());
}
