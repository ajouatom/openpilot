//! Explicit device preview only. No maintenance scheduler, power controller
//! or simulated telemetry is attached to this router.
use carrot_platform::dashcam::recordings::Recordings;
use carrot_web::{
    http::{Access, Dashcam, HostSources, SettingsRoot, router_with_sources},
    jobs::JobStore,
    system::SystemSource,
};
use std::{env, fs, io, net::SocketAddr, os::unix::fs::PermissionsExt, path::Path};

pub(super) fn router(root: &Path, addr: SocketAddr) -> io::Result<axum::Router> {
    let data = root
        .parent()
        .ok_or_else(|| io::Error::other("invalid data root"))?;
    let system = data
        .parent()
        .ok_or_else(|| io::Error::other("invalid system root"))?;
    let repository = data.join("openpilot");
    // Match launch_chffrplus.sh and common/repo_update.py. Rehearsals must
    // never inherit an absolute lock path from the machine running the test.
    let lock = if system == Path::new("/") {
        env::var_os("CARROT_REPO_LOCK_PATH")
            .filter(|path| !path.is_empty())
            .map(Into::into)
    } else {
        None
    }
    .unwrap_or_else(|| system.join("tmp/carrot_repo_update.lock"));
    // The normal device reader owns a separate, possibly unreadable history.
    // Never recover or overwrite that history when the preview starts.
    let ledger = root.join("jobs-7000");
    fs::create_dir_all(&ledger)?;
    let jobs =
        JobStore::open(&ledger).map_err(|_| io::Error::other("preview job store unavailable"))?;
    let params = SettingsRoot::read_only(data.join("params"), "d".into())
        .with_device_identity(system.into())
        .with_settings()
        .with_history();
    // Mirror Paths.log_root() on the device, never a rehearsal host's environment.
    let realdata = (system == Path::new("/"))
        .then(|| env::var_os("LOG_ROOT"))
        .flatten()
        .map(std::path::PathBuf::from)
        .filter(|path| path.is_absolute())
        .unwrap_or_else(|| data.join("media/0/realdata"));
    // Thumbnail generation is optional. Playback and downloads use the files directly.
    let ffmpeg = ["usr/bin/ffmpeg", "usr/local/bin/ffmpeg"]
        .map(|path| system.join(path))
        .into_iter()
        .find(|path| {
            path.metadata()
                .is_ok_and(|meta| meta.is_file() && meta.permissions().mode() & 0o111 != 0)
        });
    let sources = HostSources {
        dashcam: Some(Dashcam::new(realdata).with_recent(root.into(), true)),
        recordings: Some(Recordings::device(system)),
        ffmpeg,
        write_preferences: true,
        check_remote: true,
        system: Some(SystemSource::new(
            system,
            &data.join("media/0/carrot/models"),
            &repository.join("openpilot/selfdrive/modeld/model_catalog"),
        )),
        repository: Some(repository),
        repository_lock: Some(lock),
        ..Default::default()
    };
    Ok(router_with_sources(
        Access::new(addr),
        jobs,
        Some(root.into()),
        params,
        Default::default(),
        sources,
    ))
}
