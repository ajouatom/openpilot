//! External mode uses the same executable for supervision and serving.
use rustix::fs::{FlockOperation, flock};
use rustix::process::{Pid, Signal, kill_process};
use std::{env, fs, io, path::PathBuf, process, time::Duration};
use tokio::process::{Child, Command};
use tokio::time::{sleep, timeout};

fn path(key: &str) -> io::Result<PathBuf> {
    env::var_os(key)
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .ok_or_else(|| io::Error::other(format!("missing {key}")))
}

pub(super) async fn terminate(child: &mut Child) -> io::Result<()> {
    // This child has not been reaped. Never signal a PID read from disk.
    if let Some(pid) = child.id().and_then(|id| Pid::from_raw(id as i32)) {
        let _ = kill_process(pid, Signal::TERM);
    }
    // Finish before restart.sh's five-second watchdog deadline.
    match timeout(Duration::from_secs(3), child.wait()).await {
        Ok(status) => status.map(|_| ()),
        Err(_) => child.kill().await,
    }
}

pub(super) async fn run(stop: impl Future<Output = ()>) -> io::Result<()> {
    let pid_file = path("CARROT_WEB_PID_FILE")?;
    let lock = fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path("CARROT_WEB_LOCK_FILE")?)?;
    match flock(&lock, FlockOperation::NonBlockingLockExclusive) {
        Ok(()) => (),
        Err(rustix::io::Errno::WOULDBLOCK) => return Ok(()),
        Err(e) => return Err(e.into()),
    }
    // Rust opens the lock close-on-exec. Keep it in this process through retries.
    let delay = env::var("CARROT_WEB_RESTART_DELAY").unwrap_or_else(|_| "2".into());
    let delay = delay
        .parse()
        .ok()
        .and_then(|s| Duration::try_from_secs_f64(s).ok())
        .filter(|d| !d.is_zero())
        .ok_or_else(|| io::Error::other("invalid restart delay"))?;
    let mut server = Command::new(env::current_exe()?);
    server
        .args(env::args_os().skip(2))
        .current_dir(env::current_dir()?)
        .env("CARROT_WEB_WATCHDOG_PID", process::id().to_string())
        .kill_on_drop(true);
    let owner = format!("{}\n", process::id());
    fs::write(&pid_file, &owner)?;
    tokio::pin!(stop);
    let result = loop {
        match server.spawn() {
            Ok(mut child) => tokio::select! {
                () = &mut stop => break terminate(&mut child).await,
                status = child.wait() => match status {
                    Ok(status) => eprintln!("web server exited ({status}), retrying in {delay:?}"),
                    Err(e) => break Err(e),
                },
            },
            Err(e) => eprintln!("web server start failed ({e}), retrying in {delay:?}"),
        }
        tokio::select! {
            () = &mut stop => break Ok(()),
            () = sleep(delay) => (),
        }
    };
    if fs::read_to_string(&pid_file).is_ok_and(|pid| pid == owner) {
        fs::remove_file(pid_file)?;
    }
    result
}
