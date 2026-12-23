//! Explicit device preview only. No maintenance scheduler, power controller
//! or simulated telemetry is attached to this router.
use carrot_web::{
    http::{Access, HostSources, SettingsRoot, router_with_sources},
    jobs::JobStore,
    system::SystemSource,
};
use std::{env, fs, io, net::SocketAddr, path::Path};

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
    let sources = HostSources {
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
