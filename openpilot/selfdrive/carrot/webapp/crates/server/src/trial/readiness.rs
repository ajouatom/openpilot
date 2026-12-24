//! Verify the actual listener before accepting a trial release.
use carrot_platform::BRIGHTNESS_KEY;
use carrot_protocol::{Capabilities, Health, PROTOCOL_VERSION, settings::SettingValue};
use rustix::fs::{Mode as FileMode, OFlags, open, openat};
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

// A verdict here retires a release for good. Boot shares the small cores with the
// build, so only a server that does not answer at all may run out of time.
const BUDGET: Duration = Duration::from_secs(20);
const MAX_PAGE: u64 = 8 * 1024 * 1024;

/// Writers of a device release. An operation missing here refuses the release.
const PREVIEW: &[&str] = &[
    "remote_branches",
    "save_update_remote",
    "check_update",
    "commit_history",
    "apply_update",
    "submit_update",
    "manage_setting_profile",
    "apply_setting_profile",
    "restore_backup",
    "save_settings_baseline",
    "set_setting_favorite",
    "update_setting",
    "update_setting_unit",
    "import_setting_units",
    "update_preferences",
    "reset_upload_preference",
    "update_upload_target",
    "test_upload_target",
    "preview_log_upload",
    "start_log_upload",
    "retry_log_upload",
    "delete_screen_recording",
    "record_job_notice",
    "mark_dashcam_recent",
    "cancel_job",
    "clear_finished_jobs",
    "save_update_policy",
    "update_stock_setting",
    "refresh_stock_network",
    "select_vehicle",
    "complete_intro",
    "request_recording",
    "save_mapbox",
    "check_mapbox",
    "preview_ssh_keys",
    "change_ssh_keys",
    "save_destination",
    "search_destination",
    "select_model",
    "retry_model",
    "preview_power",
    "apply_power",
    "export_steering_summary",
    "run_diagnostic",
    "capture_tmux",
    "save_tmux",
    "send_tmux",
    "sync_clock",
    "pair_device",
    "refresh_setting_popular_values",
    "change_bluetooth",
    "watch_obd_ecu",
    "request_obd_read",
    "assistant_proof",
    "assistant_move",
    "run_terminal_command",
];

/// Once the owner has closed the readers, not even these may be offered.
const LIVE_READS: &[&str] = &[
    "navi_state",
    "navi_media",
    "navi_status",
    "road_video",
    "driver_camera",
    "read_camera_status",
];
const LIVE: &[&str] = &[
    "navi_diagnostic",
    "create_drive_stream",
    "control_camera_test",
    "create_camera_report",
    "send_camera_report",
];

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Mode {
    ReadOnly,
    Brightness,
    /// `live` follows the switch in live.rs.
    Preview {
        live: bool,
    },
}

pub(super) async fn check(addr: SocketAddr, build: &str, dir: &Path, mode: Mode) -> io::Result<()> {
    let probe = Probe {
        addr,
        deadline: Instant::now() + BUDGET,
    };
    let build = build.to_owned();
    let dir = dir.to_owned();
    // The manager can serve the requests on this same current-thread runtime.
    let task = tokio::task::spawn_blocking(move || probe.verify(&build, &dir, mode));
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

    fn verify(&self, build: &str, dir: &Path, mode: Mode) -> io::Result<()> {
        let health: Health = self.json("/api/v1/health", 4096)?;
        if health.server_build_id != build {
            return Err(io::Error::other("trial build mismatch"));
        }
        let caps = self.json("/api/v1/capabilities", 16 * 1024)?;
        check_capabilities(&caps, build, mode)?;
        self.pages(dir)?;
        let settings: Snapshot = self.json("/api/v1/settings/snapshot", 2 * 1024 * 1024)?;
        if !settings.usable(mode) {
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
        let root = open(
            dir.join("static"),
            flags | OFlags::DIRECTORY,
            FileMode::empty(),
        )?;
        for (path, name) in [("/settings", "index.html"), ("/intro", "intro.html")] {
            let file = File::from(openat(
                &root,
                name,
                flags | OFlags::NOCTTY,
                FileMode::empty(),
            )?);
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

fn check_capabilities(caps: &Capabilities, build: &str, mode: Mode) -> io::Result<()> {
    // Only an explicitly approved preview may advertise device writes.
    let schema: Value = serde_json::from_slice(include_bytes!("../../../../schemas/openapi.json"))?;
    let mut allowed: BTreeSet<_> = schema["paths"]
        .as_object()
        .ok_or_else(|| io::Error::other("missing trial API paths"))?
        .values()
        .filter_map(|route| route["get"]["operationId"].as_str())
        .collect();
    allowed.insert("preview_backup");
    match mode {
        Mode::ReadOnly => {}
        Mode::Brightness => {
            allowed.insert("update_setting");
        }
        Mode::Preview { live } => {
            allowed.extend(PREVIEW);
            // Queue readers and camera sessions have a switch of their own.
            if live {
                allowed.extend(LIVE);
            } else {
                allowed.retain(|name| !LIVE_READS.contains(name));
            }
        }
    }
    let preview = matches!(mode, Mode::Preview { .. });
    let has = |name: &str| caps.supported_features.iter().any(|f| f == name);
    if caps.server_build_id != build
        || caps.protocol_version != PROTOCOL_VERSION
        || !has("settings_snapshot")
        || !has("system_status")
        || has("update_setting") != (mode != Mode::ReadOnly)
        || (preview
            && ![
                "update_status",
                "check_update",
                "commit_history",
                "submit_update",
                "update_preferences",
            ]
            .into_iter()
            .all(has))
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
    fn usable(&self, mode: Mode) -> bool {
        if matches!(mode, Mode::Preview { .. }) {
            // An unconfigured car may have a catalog but no values yet.
            return !self.items.is_empty()
                && self.values.keys().all(|key| self.items.contains_key(key))
                && self
                    .versions
                    .iter()
                    .all(|(key, version)| self.items.contains_key(key) && !version.is_empty());
        }
        if self.can_customize
            || self.values.is_empty()
            || self.values.keys().any(|key| !self.items.contains_key(key))
        {
            return false;
        }
        if mode == Mode::ReadOnly {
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
    assert!(check_capabilities(&caps, "test", Mode::ReadOnly).is_ok());
    assert!(settings.usable(Mode::ReadOnly));
    assert!(!settings.usable(Mode::Brightness));
    caps.supported_features.push("update_setting".into());
    settings.versions.insert(BRIGHTNESS_KEY.into(), "v1".into());
    assert!(check_capabilities(&caps, "test", Mode::Brightness).is_ok());
    assert!(settings.usable(Mode::Brightness));
    assert!(check_capabilities(&caps, "test", Mode::ReadOnly).is_err());
    assert!(!settings.usable(Mode::ReadOnly));
    settings.versions.insert("other".into(), "v2".into());
    caps.supported_features.push("update_preferences".into());
    assert!(!settings.usable(Mode::Brightness));
    assert!(check_capabilities(&caps, "test", Mode::Brightness).is_err());
}

#[test]
fn every_writer_has_a_decision_and_live_features_follow_their_switch() {
    // Not offered by a device release. Move a name to PREVIEW with its source.
    const HELD: &[&str] = &[
        "assistant_connection",
        "assistant_drive",
        "assistant_settings",
        "assistant_tools",
        "preview_backup", // allowed in every mode
    ];
    let schema: Value =
        serde_json::from_slice(include_bytes!("../../../../schemas/openapi.json")).unwrap();
    let writers: BTreeSet<_> = schema["paths"]
        .as_object()
        .unwrap()
        .values()
        .flat_map(|route| route.as_object().unwrap())
        .filter(|(method, _)| *method != "get")
        .map(|(_, operation)| operation["operationId"].as_str().unwrap())
        .collect();
    let decided: Vec<_> = [PREVIEW, LIVE, HELD].concat();
    assert_eq!(writers, decided.iter().copied().collect());
    assert_eq!(writers.len(), decided.len());

    let mut caps = Capabilities {
        server_build_id: "test".into(),
        protocol_version: PROTOCOL_VERSION,
        supported_features: ["settings_snapshot", "system_status", "update_status"]
            .iter()
            .chain(PREVIEW)
            .map(|name| (*name).to_owned())
            .collect(),
    };
    let accepts = |caps: &_, live| check_capabilities(caps, "test", Mode::Preview { live }).is_ok();
    assert!(accepts(&caps, false) && accepts(&caps, true));
    for name in LIVE.iter().chain(LIVE_READS) {
        caps.supported_features.push((*name).to_owned());
        assert!(!accepts(&caps, false) && accepts(&caps, true), "{name}");
        caps.supported_features.pop();
    }
    for name in HELD.iter().filter(|name| **name != "preview_backup") {
        caps.supported_features.push((*name).to_owned());
        assert!(!accepts(&caps, true), "{name}");
        caps.supported_features.pop();
    }
}

#[tokio::test]
async fn a_slow_boot_is_not_a_failed_release() {
    use std::io::Write;
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    std::thread::spawn(move || {
        let (mut client, _) = listener.accept().unwrap();
        let _ = client.read(&mut [0; 4096]);
        std::thread::sleep(Duration::from_millis(2500));
        let body = r#"{"server_build_id":"other"}"#;
        write!(
            client,
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        )
        .unwrap();
    });
    // The late answer is judged by its contents.
    let error = check(addr, "test", Path::new("/"), Mode::ReadOnly)
        .await
        .unwrap_err();
    assert_eq!(error.to_string(), "trial build mismatch");
}
