//! The manager serves in its own PID. In external mode the selected release
//! supervises a child from that exact directory, never from a mutable link.
use super::{
    readiness,
    state::{Selection, Slot, Store},
    verify::Verified,
};
use crate::{candidate, shutdown, watchdog};
use std::{
    env, fs, io,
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

pub(super) async fn serve(
    selected: &Selection,
    package: Verified,
    ready: impl FnOnce() -> io::Result<()>,
) -> io::Result<()> {
    clear_socket()?;
    let addr = selected.addr();
    let listener = TcpListener::bind(addr).await?;
    let stop = shutdown()?;
    let (cancel, cancelled) = tokio::sync::oneshot::channel();
    let server = candidate::serve(
        listener,
        Some(package.catalog),
        selected.brightness,
        async {
            tokio::select! { () = stop => (), _ = cancelled => () }
        },
    );
    tokio::pin!(server);
    let checked = tokio::select! {
        result = &mut server => return result,
        result = readiness::check(addr, &selected.build, &package.dir, selected.brightness) => result,
    };
    if let Err(error) = checked.and_then(|()| ready()) {
        // Drop the reader gracefully before another release attempts to attach.
        let _ = cancel.send(());
        server.await?;
        return Err(error);
    }
    server.await
}

pub(super) async fn child(store: &Store, selection: &str) -> io::Result<()> {
    if env::var_os("CARROT_WEB_WATCHDOG_PID").is_none() {
        return Err(io::Error::other("missing trial supervisor"));
    }
    let selected: Selection = serde_json::from_str(selection)?;
    let package = selected.check(&store.root, false)?;
    super::require_running(&package)?;
    serve(&selected, package, || {
        println!("{READY}");
        Ok(())
    })
    .await
}

pub(super) async fn supervise(store: &Store, selected: &Selection, slot: Slot) -> io::Result<()> {
    let stop = shutdown()?;
    tokio::pin!(stop);
    let mut last_failure = None;
    loop {
        let mut server = Command::new(env::current_exe()?)
            .args(["trial", "child", &serde_json::to_string(selected)?])
            .env("CARROT_WEB_WATCHDOG_PID", process::id().to_string())
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .kill_on_drop(true)
            .spawn()?;
        let mut output = BufReader::new(server.stdout.take().unwrap()).lines();
        let ready = timeout(STARTUP, async {
            while let Some(line) = output.next_line().await? {
                if line == READY {
                    return store.accept(selected, slot);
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
