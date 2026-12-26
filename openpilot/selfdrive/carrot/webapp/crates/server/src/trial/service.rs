//! The manager serves in its own PID. In external mode the selected release
//! supervises a child from that exact directory, never from a mutable link.
use super::{
    Entry, install, live, preview, readiness,
    state::{Selection, Slot, Store},
    verify::Verified,
};
use crate::{candidate, shutdown, watchdog};
use carrot_web::http::{Maintenance, Running};
use std::{
    env, fs, io,
    net::SocketAddr,
    os::unix::fs::FileTypeExt,
    path::Path,
    process::{self, Stdio},
    time::{Duration, Instant},
};
use tokio::{
    io::{AsyncBufReadExt, BufReader},
    net::{TcpListener, TcpSocket},
    process::Command,
    sync::{oneshot, watch},
    time::{sleep, timeout},
};

// Covers hashing the package and the readiness check.
const STARTUP: Duration = Duration::from_secs(60);
const REPEATED: Duration = Duration::from_secs(10);
const READY: &str = "trial ready";
// Together these stay below the supervisor's three seconds. Whatever a limit cuts
// off ends with this process: its locks close, and a collector whose input closes
// still releases its queue slots.
const DRAIN: Duration = Duration::from_millis(700);
const FINISH: Duration = Duration::from_millis(1200);
const RELEASE: Duration = Duration::from_millis(800);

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

/// Work that must not begin before this release has been accepted.
struct Background {
    maintenance: Option<Running>,
    live: Option<live::Running>,
}

impl Background {
    fn start(lock: &Path, maintenance: Maintenance, live: Option<live::Live>) -> Self {
        // A stuck previous owner costs the schedule, never the web itself.
        let maintenance = maintenance
            .start(lock)
            .inspect_err(|error| eprintln!("background work is off: {error}"))
            .ok();
        Self {
            maintenance,
            live: live.map(live::Live::start),
        }
    }

    async fn shutdown(self) {
        if let Some(running) = self.maintenance {
            match timeout(FINISH, running.shutdown()).await {
                Ok(Ok(())) => (),
                Ok(Err(error)) => eprintln!("background work failed: {error}"),
                Err(_) => eprintln!("background work did not finish in time"),
            }
        }
        if let Some(running) = self.live {
            running.shutdown(RELEASE).await;
        }
    }
}

/// Stop accepting, let requests and jobs finish, stop the collectors, then exit
/// and release the locks.
async fn serve_preview(
    lock: &Path,
    listener: TcpListener,
    host: preview::Host,
    accepted: oneshot::Receiver<()>,
    stop: impl Future<Output = ()> + Send + 'static,
) -> io::Result<()> {
    let preview::Host {
        router,
        maintenance,
        live,
    } = host;
    let (closing, mut closed) = watch::channel(());
    // Navigation tells its viewers apart by address.
    let app = router.into_make_service_with_connect_info::<SocketAddr>();
    let server = axum::serve(listener, app)
        .with_graceful_shutdown(async move {
            stop.await;
            drop(closing);
        })
        .into_future();
    tokio::pin!(server);
    let mut background = None;
    let result = tokio::select! {
        result = &mut server => result,
        // An open download or camera view must not hold the web past its deadline.
        () = async {
            if accepted.await.is_ok() {
                background = Some(Background::start(lock, maintenance, live));
            }
            let _ = closed.changed().await;
            sleep(DRAIN).await;
        } => Ok(()),
    };
    if let Some(background) = background {
        background.shutdown().await;
    }
    result
}

/// For a page that nobody has to accept first.
pub(super) async fn serve_ready(
    lock: &Path,
    listener: TcpListener,
    host: preview::Host,
    stop: impl Future<Output = ()> + Send + 'static,
) -> io::Result<()> {
    let (accept, accepted) = oneshot::channel();
    let _ = accept.send(());
    serve_preview(lock, listener, host, accepted, stop).await
}

async fn listen(
    store: &Store,
    listener: TcpListener,
    package: &Verified,
    selected: &Selection,
    live: bool,
    accepted: oneshot::Receiver<()>,
    stop: impl Future<Output = ()> + Send + 'static,
) -> io::Result<()> {
    if matches!(store.entry, Entry::Trial) {
        clear_socket()?;
        let catalog = Some(package.catalog.clone());
        return candidate::serve(listener, catalog, selected.brightness, stop).await;
    }

    // Settings that the checkout gained after this release was built appear too.
    let current = install::repo(store).join("openpilot/selfdrive/carrot_settings.json");
    carrot_web::load_catalog(&[&current, &package.catalog])?;
    if package.preview {
        let addr = listener.local_addr()?;
        let live = live.then(|| store.watch.with_file_name("carrot_web_live"));
        let host = preview::host(&store.root, addr, live)?;
        let lock = store.watch.with_file_name("carrot_web_maintenance.lock");
        return serve_preview(&lock, listener, host, accepted, stop).await;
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

pub(super) fn bind(addr: SocketAddr) -> io::Result<TcpListener> {
    let socket = TcpSocket::new_v4()?;
    socket.set_reuseaddr(true)?;
    // A phone that leaves the network closes nothing. Accepted connections
    // inherit this, or each of them would hold its descriptor until a restart.
    socket.set_keepalive(true)?;
    // So do they this. A picture must not wait for the previous one's receipt.
    socket.set_nodelay(true)?;
    socket.bind(addr)?;
    socket.listen(1024)
}

pub(super) async fn serve(
    store: &Store,
    selected: &Selection,
    package: Verified,
    ready: impl FnOnce() -> io::Result<()>,
) -> io::Result<()> {
    let addr = SocketAddr::from((store.entry.address(selected.address)?, 7000));
    let listener = bind(addr)?;
    let stop = shutdown()?;
    let (cancel, cancelled) = tokio::sync::oneshot::channel();
    let (accept, accepted) = oneshot::channel();
    let live = package.preview && live::selected(&store.root);
    let mode = if package.preview {
        readiness::Mode::Preview { live }
    } else if selected.brightness {
        readiness::Mode::Brightness
    } else {
        readiness::Mode::ReadOnly
    };
    let server = listen(store, listener, &package, selected, live, accepted, async {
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
        drop(accept);
        server.await?;
        return Err(error);
    }
    let _ = accept.send(());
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
            .is_some_and(|last| now.duration_since(last) < REPEATED)
        {
            return Err(io::Error::other("repeated trial child exits"));
        }
        // The old reader releases its slots on pipe EOF.
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
}

#[tokio::test]
async fn a_client_that_left_is_noticed_and_small_messages_do_not_wait() {
    let listener = bind("127.0.0.1:0".parse().unwrap()).unwrap();
    let client = tokio::net::TcpStream::connect(listener.local_addr().unwrap());
    let (server, _client) = tokio::join!(listener.accept(), client);
    let server = server.unwrap().0.into_std().unwrap();
    let server = TcpSocket::from_std_stream(server);
    assert!(server.keepalive().unwrap() && server.nodelay().unwrap());
}
