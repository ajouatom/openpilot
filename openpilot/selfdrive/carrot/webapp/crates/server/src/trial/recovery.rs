//! The recovery page on port 6999. It starts before the build and answers while
//! nothing else does, straight from the checkout or from the kept copy.
//!
//! It shares no lock and no history with the web on 7000. Both may change the
//! checkout, but only under the lock that also holds the build.
use super::{
    entry::{self, Place},
    preview, service, verify,
};
use crate::shutdown;
use carrot_web::http::{
    Access, Diagnostics, HostSources, Recovery, Remote, SettingsRoot, Terminal, UploadConfig,
    router_with_maintenance,
};
use carrot_web::system::SystemSource;
use std::{env, fs, io, net::Ipv4Addr};

pub(super) const PORT: u16 = 6999;

fn host(place: &Place, ip: Ipv4Addr) -> io::Result<preview::Host> {
    let paths = preview::Paths::new(&place.root)?;
    let data = paths.data;
    let addr = (ip, PORT).into();
    let ledger = place.root.join("jobs-6999");
    fs::create_dir_all(&ledger)?;
    let jobs = preview::history(&ledger)?;
    let models = data.join("media/0/carrot/models");
    let catalog = paths
        .repository
        .join("openpilot/selfdrive/modeld/model_catalog");
    let mut sources = HostSources {
        // Tells which version was started last.
        system: Some(SystemSource::new(paths.system, &models, &catalog)),
        models: Some(carrot_platform::models::ModelFiles::new(
            paths.system,
            &models,
            &catalog,
        )),
        write_models: true,
        write_preferences: true,
        check_remote: true,
        repository: Some(paths.repository.clone()),
        repository_lock: Some(paths.lock),
        ..Default::default()
    };
    if place.device {
        sources.terminal = Some(Terminal::login_shell(paths.repository.clone(), addr));
        sources.remote = Some(Remote::device(data, true));
        sources.uploads = Some(UploadConfig::device());
        sources.diagnostics = Some(Diagnostics::device(paths.repository, data.join("media")));
        sources.recovery = Some(Recovery::device(data, (ip, PORT)));
    } else {
        sources.uploads = Some(UploadConfig::loopback(None));
        sources.diagnostics = Some(Diagnostics::trial(place.root.join("diagnostics")));
        let restarted = place.root.join("restarted");
        sources.recovery = Some(Recovery::rehearsal(data, move || fs::write(&restarted, "")));
    }
    let (router, maintenance) = router_with_maintenance(
        Access::new(addr),
        jobs,
        Some(place.root.clone()),
        SettingsRoot::read_only(data.join("params"), "d".into()),
        Default::default(),
        sources,
    );
    Ok(preview::Host {
        router,
        maintenance,
        live: None,
    })
}

pub async fn run(ip: Option<&str>) -> io::Result<()> {
    let ip: Ipv4Addr = ip
        .and_then(|ip| ip.parse().ok())
        .ok_or_else(|| io::Error::other("missing device IPv4 address"))?;
    let place = entry::place(ip)?;
    let program = env::current_exe()?;
    let package = program
        .parent()
        .ok_or_else(|| io::Error::other("invalid program path"))?;
    // The caller has checked this program. It checks the files that belong to it.
    verify::complete(package)?;
    let listener = service::bind((ip, PORT).into())?;
    let host = host(&place, ip)?;
    println!("recovery page http://{ip}:{PORT}");
    let lock = place
        .watch
        .with_file_name("carrot_recovery_maintenance.lock");
    service::serve_ready(&lock, listener, host, shutdown()?).await
}
