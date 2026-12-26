//! Keep one Carrot-B1 controller running. It owns pairing, indicator output and
//! firmware updates. The host only starts it, reads its report and asks for a new search.
use carrot_protocol::bluetooth::B1Status;
use rustix::process::{Pid, Signal, kill_process_group};
use serde::Deserialize;
use std::{
    path::{Path, PathBuf},
    process::Stdio,
    sync::{Mutex, PoisonError},
    time::Duration,
};
use tokio::{
    io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader},
    process::{Child, Command},
    sync::{Notify, watch},
    time::{Instant, sleep, timeout},
};

const RUNNER: &str = include_str!("board.py");
const LINE: u64 = 4096;
const FIRST_RETRY: Duration = Duration::from_secs(2);
const LAST_RETRY: Duration = Duration::from_secs(60);
// Leave enough of the host's own shutdown deadline to end the process group.
const RELEASE: Duration = Duration::from_secs(2);

#[derive(Clone, Deserialize)]
struct Report {
    state: String,
    firmware: String,
}

pub(super) struct Board {
    python: PathBuf,
    checkout: PathBuf,
    lock: PathBuf,
    report: Mutex<Option<Report>>,
    search: Notify,
}

impl Board {
    pub(super) fn new(python: PathBuf, checkout: PathBuf, runtime: &Path) -> Self {
        Self {
            python,
            checkout,
            lock: runtime.join("b1-monitor.lock"),
            report: Mutex::default(),
            search: Notify::new(),
        }
    }

    fn set(&self, report: Option<Report>) {
        *self.report.lock().unwrap_or_else(PoisonError::into_inner) = report;
    }

    /// Look for a newly selected board now instead of at the next 30 s search.
    pub(super) fn search(&self) {
        self.search.notify_one();
    }

    /// Fill in what the shared files cannot say. A fresh board report stays authoritative.
    pub(super) fn describe(&self, status: &mut B1Status) {
        let report = self
            .report
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone();
        let Some(report) = report else {
            if status.state != "disabled" {
                status.state = "stopped".into();
            }
            return;
        };
        let known = match report.state.as_str() {
            "waiting for radio" => Some("radio"),
            "scanning" | "scanning for Carrot-B1" => Some("searching"),
            "connecting" => Some("connecting"),
            "waiting for control firmware" => Some("no_service"),
            "waiting for encrypted pairing" => Some("pairing"),
            "multiple Carrot-B1 devices" => Some("multiple"),
            "board already enrolled or first-use window closed" => Some("claimed"),
            _ => None,
        };
        if let Some(state) = known
            && matches!(status.state.as_str(), "idle" | "pending" | "offline")
        {
            status.state = state.into();
        }
        if status.address.is_none() {
            return;
        }
        // Until its first check the controller has nothing newer than the saved receipt.
        status.firmware = match report.firmware.as_str() {
            "waiting" | "waiting for build identity" => return,
            "updating" => "updating",
            "waiting for reboot" => "restarting",
            "current" => "current",
            "newer" => "newer",
            "version conflict" => "conflict",
            "waiting for indicators" => "deferred",
            "retry later" => "retry",
            _ => "failed",
        }
        .into();
    }

    pub(super) async fn run(&self, mut shutdown: watch::Receiver<bool>) {
        let mut delay = FIRST_RETRY;
        while !*shutdown.borrow() {
            let started = Instant::now();
            if let Ok(child) = self.spawn() {
                self.watch(child, &mut shutdown).await;
            }
            self.set(None);
            if started.elapsed() >= LAST_RETRY {
                delay = FIRST_RETRY;
            }
            tokio::select! {
                _ = sleep(delay) => delay = (delay * 2).min(LAST_RETRY),
                changed = shutdown.changed() => if changed.is_err() { return; }
            }
        }
    }

    fn spawn(&self) -> std::io::Result<Child> {
        Command::new(&self.python)
            .args(["-c", RUNNER])
            .arg(&self.lock)
            // Python puts the working directory first in its import path.
            .current_dir(&self.checkout)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .process_group(0)
            .kill_on_drop(true)
            .spawn()
    }

    async fn watch(&self, mut child: Child, shutdown: &mut watch::Receiver<bool>) {
        let group = child.id().and_then(|id| Pid::from_raw(id as i32));
        if let (Some(mut input), Some(output)) = (child.stdin.take(), child.stdout.take()) {
            let mut output = BufReader::new(output);
            let mut line = Vec::new();
            loop {
                // read_until may lose a partial line when another branch wins, so keep the buffer.
                let limit = LINE.saturating_sub(line.len() as u64);
                let mut bounded = (&mut output).take(limit);
                tokio::select! {
                    read = bounded.read_until(b'\n', &mut line) => {
                        let Some(report) = read.ok().filter(|_| line.ends_with(b"\n"))
                            .and_then(|_| serde_json::from_slice(&line).ok()) else { break };
                        self.set(Some(report));
                        line.clear();
                    }
                    _ = self.search.notified() => {
                        if input.write_all(b"discover\n").await.is_err() { break; }
                    }
                    changed = shutdown.changed() => {
                        if changed.is_err() || *shutdown.borrow() { break; }
                    }
                }
            }
            // Closing the pipe lets the controller release the indicators and the board.
            drop(input);
        }
        let ended = timeout(RELEASE, child.wait()).await.is_ok();
        // A crash must not leave the indicator helper behind for the next controller.
        if let Some(group) = group {
            let _ = kill_process_group(group, Signal::KILL);
        }
        if !ended {
            let _ = child.wait().await;
        }
    }
}
