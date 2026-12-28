//! What a device release attaches, and from where. Building the host opens no
//! connection, runs no program and starts no background work. Every source fails
//! alone: a missing file, socket or program is that feature's error, never the
//! web's.
use super::live::Live;
use carrot_platform::{
    Params, SystemFiles, TrainingGuide, dashcam::recordings::Recordings, models::ModelFiles,
};
use carrot_web::{
    http::{
        Access, Bluetooth, Dashcam, Diagnostics, Heartbeat, HostSources, Maintenance,
        NetworkSource, Obd, Pairing, PopularConfig, Power, Remote, SettingsRoot, Terminal,
        UploadConfig, VisionRelay, router_with_maintenance,
    },
    jobs::JobStore,
    system::SystemSource,
};
use std::{
    env, fs, io,
    net::SocketAddr,
    path::{Path, PathBuf},
};

#[path = "../../../../../../../../rust/crates/carrot-server/src/popular_values/defaults.rs"]
mod installed;

/// Where the watchdog (rust/crates/runtime-launcher) puts the installed Rust server.
const LEGACY_PORT: u16 = 7001;

pub(super) struct Host {
    pub router: axum::Router,
    pub maintenance: Maintenance,
    pub live: Option<Live>,
}

fn setting(name: &str) -> Option<String> {
    let value = env::var(name).ok()?;
    let value = value.trim();
    (!value.is_empty()).then(|| value.to_owned())
}

/// A device that sets none of these variables sends nothing.
fn popular() -> Option<PopularConfig> {
    let base = setting("CARROT_PARAM_VALUE_URL").map(|url| url.trim_end_matches('/').to_owned());
    let address = |name, page| {
        setting(name).or_else(|| Some(format!("{}/api/carrot-settings/{page}", base.as_ref()?)))
    };
    Some(PopularConfig {
        popular_url: address("CARROT_PARAM_VALUE_POPULAR_URL", "popular")?,
        snapshot_url: address("CARROT_PARAM_VALUE_SNAPSHOT_URL", "snapshot"),
        access_headers: setting("CARROT_PARAM_VALUE_CF_ID")
            .zip(setting("CARROT_PARAM_VALUE_CF_SECRET")),
    })
}

/// Same reading address as the installed web. The server behind this one sends the values.
fn installed_popular() -> PopularConfig {
    use installed::*;
    PopularConfig {
        popular_url: format!(
            "{}/api/carrot-settings/popular",
            decode(DEFAULT_BASE_URL_BYTES, DEFAULT_BASE_URL_KEY)
        ),
        snapshot_url: None,
        access_headers: Some((
            decode(DEFAULT_CF_ACCESS_ID_BYTES, DEFAULT_CF_ACCESS_ID_KEY),
            decode(DEFAULT_CF_ACCESS_SECRET_BYTES, DEFAULT_CF_ACCESS_SECRET_KEY),
        )),
    }
}

fn heartbeat(port: u16) -> Option<Heartbeat> {
    let endpoint = setting("CARROT_WEB_HEARTBEAT_URL")?;
    let token = setting("CARROT_WEB_HEARTBEAT_TOKEN")?;
    Heartbeat::new(endpoint, token, port)
        .inspect_err(|error| eprintln!("heartbeat is off: {error}"))
        .ok()
}

/// A damaged history, or one from a newer release after a rollback, costs only
/// the history. Keep the file. One that another process holds is not damaged.
pub(super) fn history(ledger: &Path) -> io::Result<JobStore> {
    if JobStore::read_only(ledger).is_err() {
        eprintln!("the job history is not readable, starting a new one");
        fs::rename(
            ledger.join("jobs-v1.json"),
            ledger.join("jobs-v1.damaged.json"),
        )?;
    }
    JobStore::open(ledger).map_err(|_| io::Error::other("preview job store unavailable"))
}

/// The places outside the web's own directory.
pub(super) struct Paths<'a> {
    pub data: &'a Path,
    pub system: &'a Path,
    pub repository: PathBuf,
    /// Shared with the build, see launch_chffrplus.sh and common/repo_update.py.
    pub lock: PathBuf,
    pub on_device: bool,
}

impl<'a> Paths<'a> {
    pub fn new(root: &'a Path) -> io::Result<Self> {
        let data = root
            .parent()
            .ok_or_else(|| io::Error::other("invalid data root"))?;
        let system = data
            .parent()
            .ok_or_else(|| io::Error::other("invalid system root"))?;
        let on_device = system == Path::new("/");
        // Rehearsals must never inherit an absolute lock path from the machine
        // running the test.
        let lock = env::var_os("CARROT_REPO_LOCK_PATH")
            .filter(|path| on_device && !path.is_empty())
            .map(Into::into)
            .unwrap_or_else(|| system.join("tmp/carrot_repo_update.lock"));
        Ok(Self {
            data,
            system,
            repository: data.join("openpilot"),
            lock,
            on_device,
        })
    }
}

/// `live` is the private directory for the collector sockets, unless switched off.
pub(super) fn host(root: &Path, addr: SocketAddr, live: Option<PathBuf>) -> io::Result<Host> {
    let Paths {
        data,
        system,
        repository,
        lock,
        on_device,
    } = Paths::new(root)?;
    // The normal device reader owns a separate, possibly unreadable history.
    // Never recover or overwrite that history when the preview starts.
    let ledger = root.join("jobs-7000");
    fs::create_dir_all(&ledger)?;
    let jobs = history(&ledger)?;
    let shared = system.join("dev/shm");
    let media = data.join("media");
    let videos = media.join("0/videos");
    let models = media.join("0/carrot/models");
    let catalog = repository.join("openpilot/selfdrive/modeld/model_catalog");
    let assets = repository.join("openpilot/selfdrive/assets");
    let mut params = SettingsRoot::read_only(data.join("params"), "d".into())
        .with_device_identity(system.into())
        .with_settings()
        .with_history()
        .with_profiles()
        .with_restore()
        .with_stock()
        .with_vehicle()
        .with_intro()
        .with_recording()
        .with_mapbox()
        .with_ssh_keys()
        .with_navigation(shared.clone(), true);
    if assets.join("sounds").is_dir() {
        let tizi = SystemFiles::device_type_at(system).is_ok_and(|name| name == "tizi");
        params = params.with_sound(assets.clone(), tizi);
    }
    // Mirror Paths.log_root() on the device, never a rehearsal host's environment.
    let realdata = on_device
        .then(|| env::var_os("LOG_ROOT"))
        .flatten()
        .map(std::path::PathBuf::from)
        .filter(|path| path.is_absolute())
        .unwrap_or_else(|| media.join("0/realdata"));
    // Thumbnail generation is optional. Playback and downloads use the files directly.
    let ffmpeg = carrot_web::ffmpeg(system);
    let live = live.and_then(|runtime| {
        let params = || {
            Params::open(&data.join("params"), "d")
                .map_err(|_| io::Error::other("Params unavailable"))
        };
        Live::open(runtime, params, on_device)
            .inspect_err(|error| eprintln!("live readers are off: {error}"))
            .ok()
    });
    let mut sources = HostSources {
        dashcam: Some(Dashcam::new(realdata.clone()).with_recent(root.into(), true)),
        recordings: Some(Recordings::device(system)),
        delete_recordings: true,
        uploads: Some(if on_device {
            UploadConfig::device()
        } else {
            UploadConfig::loopback(None)
        }),
        ffmpeg,
        write_preferences: true,
        write_update_policy: true,
        check_remote: true,
        system: Some(SystemSource::new(system, &models, &catalog)),
        models: Some(ModelFiles::new(system, &models, &catalog)),
        write_models: true,
        guide: TrainingGuide::open(&assets.join("training")).ok(),
        obd: Some(Obd::new(shared.join("obd_diag"), true)),
        vision: Some(VisionRelay::local()),
        power: Some(Power::new(data.into(), videos, realdata, {
            let system = system.to_owned();
            move || SystemFiles::gpu_present(&system)
        })),
        repository: Some(repository.clone()),
        repository_lock: Some(lock),
        ..Default::default()
    };
    if on_device {
        // These reach fixed system paths, the system bus or an outside address.
        // A rehearsal must never find them on the machine that runs it.
        sources.network = Some(NetworkSource::wlan0());
        sources.power = sources.power.map(Power::with_services);
        // The installed Rust server runs the Carrot-B1 controller and owns the voice grants.
        sources.legacy = Some(LEGACY_PORT);
        sources.bluetooth = Some(Bluetooth::system(true));
        let connect = env::var_os("COMMA_CONNECT_ENABLED").is_some_and(|value| value == "1");
        sources.pairing = Some(Pairing::new("python3".into(), repository.clone(), connect));
        // Stopping Maintenance ends its session.
        sources.terminal = Some(Terminal::login_shell(repository.clone(), addr));
        sources.remote = Some(Remote::device(data, false));
        sources.diagnostics = Some(Diagnostics::device(repository, media));
        sources.heartbeat = heartbeat(addr.port());
        sources.popular = popular().or_else(|| Some(installed_popular()));
        // One snapshot per boot, only where an owner configured its receiver.
        sources.popular_boot_root = sources
            .popular
            .as_ref()
            .filter(|config| config.snapshot_url.is_some())
            .map(|_| system.into());
    } else {
        sources.diagnostics = Some(Diagnostics::trial(root.join("diagnostics")));
    }
    // The video program reads the vehicle's queues, so it opens together with the
    // other readers.
    let telemetry = live.as_ref().map(|live| {
        sources.navi = Some(live.navi.clone());
        sources.feeds = Some(live.feeds.clone());
        sources.road = Some(live.road.clone());
        sources.cabin = Some(live.cabin.clone());
        live.telemetry.clone()
    });
    let (router, maintenance) = router_with_maintenance(
        Access::new(addr),
        jobs,
        Some(root.into()),
        params,
        telemetry.unwrap_or_default(),
        sources,
    );
    Ok(Host {
        router,
        maintenance,
        live,
    })
}

#[test]
fn a_damaged_job_history_is_set_aside_but_never_one_in_use() {
    let id = getrandom::u64().unwrap();
    let dir = env::temp_dir().join(format!("carrot-ledger-{id:016x}"));
    fs::create_dir(&dir).unwrap();
    let ledger = dir.join("jobs-v1.json");
    // Also what a newer release leaves behind for the one it rolls back to.
    let newer = r#"{"entries":[],"retired":[],"added":1}"#;
    for text in ["{", newer] {
        fs::write(&ledger, text).unwrap();
        let jobs = history(&dir).unwrap();
        assert!(jobs.snapshot().unwrap().jobs.is_empty());
        let kept = fs::read_to_string(dir.join("jobs-v1.damaged.json")).unwrap();
        assert_eq!(kept, text);
        assert!(!ledger.exists());
    }
    fs::write(&ledger, r#"{"entries":[],"retired":[]}"#).unwrap();
    let _owner = JobStore::open(&dir).unwrap();
    assert!(history(&dir).is_err());
    assert!(ledger.exists());
    fs::remove_dir_all(dir).unwrap();
}
