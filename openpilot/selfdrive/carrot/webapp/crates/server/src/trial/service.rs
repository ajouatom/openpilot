//! The manager serves in its own PID. In external mode the selected release
//! supervises a child from that exact directory, never from a mutable link.
use super::{
    Entry, preview, readiness,
    state::{Selection, Slot, Store},
    verify::Verified,
};
use crate::{candidate, shutdown, watchdog};
use std::{
    env, fs, io,
    net::SocketAddr,
    os::unix::fs::FileTypeExt,
    process::{self, Stdio},
    time::{Duration, Instant},
};
use tokio::{
    io::{AsyncBufReadExt, BufReader},
    net::TcpListener,
    process::Command,
    time::timeout,
};

const STARTUP: Duration = Duration::from_secs(10);
const READY: &str = "trial ready";

// A killed process may have left the local socket between bind and unlink.
// Only the unique trial owner (or its sole child) can reach this point.
fn clear_socket() -> io::Result<()> {
    let socket = candidate::SOCKET;
    match fs::symlink_metadata(socket) {
        Ok(meta) if meta.file_type().is_socket() => fs::remove_file(socket),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e),
        _ => Err(io::Error::other("unexpected collector socket entry")),
    }
}

async fn listen(
    store: &Store,
    listener: TcpListener,
    package: &Verified,
    brightness: bool,
    stop: impl Future<Output = ()> + Send + 'static,
) -> io::Result<()> {
    if matches!(store.entry, Entry::Trial) {
        clear_socket()?;
        return candidate::serve(listener, Some(package.catalog.clone()), brightness, stop).await;
    }

    carrot_web::load_catalog(&package.catalog)?;
    if package.preview {
        let app = preview::router(&store.root, listener.local_addr()?)?;
        return axum::serve(listener, app)
            .with_graceful_shutdown(stop)
            .await;
    }

    // The ordinary device trial and recovery stay read-only.
    use carrot_web::{
        http::{Access, SettingsRoot, router_with_services},
        jobs::JobStore,
    };
    let jobs = JobStore::read_only(&store.root.join("jobs")).unwrap_or_else(|_| {
        eprintln!("device job history unavailable, serving an empty snapshot");
        JobStore::empty_snapshot()
    });
    let data = store
        .root
        .parent()
        .ok_or_else(|| io::Error::other("invalid data root"))?;
    let params =
        SettingsRoot::read_only(data.join("params"), "d".into()).with_device_identity("/".into());
    let app = router_with_services(
        Access::new(listener.local_addr()?),
        jobs,
        Some(store.root.clone()),
        Some(params),
        Default::default(),
    );
    tokio::select! {
        result = axum::serve(listener, app).into_future() => result,
        () = stop => Ok(()),
    }
}

pub(super) async fn serve(
    store: &Store,
    selected: &Selection,
    package: Verified,
    ready: impl FnOnce() -> io::Result<()>,
) -> io::Result<()> {
    let addr = SocketAddr::from((store.entry.address(selected.address)?, 7000));
    let listener = TcpListener::bind(addr).await?;
    let stop = shutdown()?;
    let (cancel, cancelled) = tokio::sync::oneshot::channel();
    let mode = if package.preview {
        readiness::Mode::Preview
    } else if selected.brightness {
        readiness::Mode::Brightness
    } else {
        readiness::Mode::ReadOnly
    };
    let server = listen(store, listener, &package, selected.brightness, async {
        tokio::select! { () = stop => (), _ = cancelled => () }
    });
    tokio::pin!(server);
    let checked = tokio::select! {
        result = &mut server => return result,
        result = readiness::check(addr, &selected.build, &package.dir, mode) => result,
    };
    if let Err(error) = checked.and_then(|()| ready()) {
        // Drop the reader gracefully before another release attempts to attach.
        let _ = cancel.send(());
        server.await?;
        return Err(error);
    }
    server.await
}

pub(super) async fn child(store: &Store, slot: Slot, selection: &str) -> io::Result<()> {
    if env::var_os("CARROT_WEB_WATCHDOG_PID").is_none() {
        return Err(io::Error::other("missing trial supervisor"));
    }
    let selected: Selection = serde_json::from_str(selection)?;
    let package = store.check(&selected, slot)?;
    super::require_running(&package)?;
    serve(store, &selected, package, || {
        println!("{READY}");
        Ok(())
    })
    .await
}

pub(super) async fn supervise(
    store: &Store,
    mut selected: Selection,
    mut slot: Slot,
) -> io::Result<()> {
    let stop = shutdown()?;
    tokio::pin!(stop);
    let mut last_failure = None;
    loop {
        let mut server = Command::from(store.entry.command(&env::current_exe()?))
            .args(["child", slot.name(), &serde_json::to_string(&selected)?])
            .env("CARROT_WEB_WATCHDOG_PID", process::id().to_string())
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .kill_on_drop(true)
            .spawn()?;
        let mut output = BufReader::new(server.stdout.take().unwrap()).lines();
        let ready = timeout(STARTUP, async {
            while let Some(line) = output.next_line().await? {
                if line == READY {
                    return store.accept(&selected, slot);
                }
            }
            Err(io::Error::other("trial child did not become ready"))
        });
        tokio::select! {
            () = &mut stop => return watchdog::terminate(&mut server).await,
            result = ready => {
                if let Err(error) = result.map_err(|_| io::Error::from(io::ErrorKind::TimedOut)).and_then(|v| v) {
                    watchdog::terminate(&mut server).await?;
                    return Err(error);
                }
            }
        }
        // A replacement child belongs to the confirmed release. The checkout
        // may already have moved while this web process is still running.
        if slot != Slot::Bootstrap {
            slot = Slot::Good;
            selected.brightness = false;
        }
        println!("trial child verified {}", server.id().unwrap());
        tokio::select! {
            () = &mut stop => return watchdog::terminate(&mut server).await,
            status = server.wait() => eprintln!("trial child exited: {}", status?),
        }
        let now = Instant::now();
        if last_failure
            .replace(now)
            .is_some_and(|last| now.duration_since(last) < STARTUP)
        {
            return Err(io::Error::other("repeated trial child exits"));
        }
        // The old reader releases its slots on pipe EOF.
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
}
