//! The native web's start script, for as long as that web works. Whatever goes
//! wrong with it ends in `failed`, and carrot_server takes the port back.
use rustix::process::{kill_process, kill_process_group, Pid, Signal};
use std::{
    fs,
    io::{self, Read, Write},
    net::{Ipv4Addr, SocketAddr, TcpStream},
    os::unix::process::CommandExt,
    path::{Path, PathBuf},
    process::{Child, Command},
    sync::mpsc::{self, Receiver},
    thread,
    time::{Duration, Instant},
};

/// Where carrot_server serves, for this device only, what the native web lacks.
pub(super) const BACKEND_PORT: &str = "7001";
const SCRIPT: &str = "scripts/carrot_web_native.sh";

pub(super) fn selected(system: &Path, params: &Path, repository: &Path) -> bool {
    ["AGNOS", "TICI"]
        .iter()
        .all(|file| system.join(file).is_file())
        && repository.join(SCRIPT).is_file()
        // The manager writes the default only later. Any other content is Legacy.
        && match fs::read_to_string(params.join("d/CarrotWebMode")) {
            Ok(mode) => mode.trim_end() == "1",
            Err(error) => error.kind() == io::ErrorKind::NotFound,
        }
}

pub(super) struct Timing {
    /// Before starting again beside another owner of the native web.
    pub retry: Duration,
    pub check: Duration,
    /// The script gives each of four versions up to 60 seconds.
    pub silence: Duration,
    pub stop: Duration,
}

impl Default for Timing {
    fn default() -> Self {
        Self {
            retry: Duration::from_secs(5),
            check: Duration::from_secs(10),
            silence: Duration::from_secs(300),
            stop: Duration::from_secs(4),
        }
    }
}

pub(super) struct Native {
    repository: PathBuf,
    timing: Timing,
    script: Option<Child>,
    start: Instant,
    checks: Receiver<bool>,
    answered: Instant,
}

impl Native {
    pub(super) fn new(repository: &Path, ip: PathBuf, port: u16, timing: Timing) -> Self {
        let (sender, checks) = mpsc::channel();
        let check = timing.check;
        // Apart from the supervisor, so that a check that hangs counts as silence.
        thread::spawn(move || {
            while sender.send(reachable(&ip, port)).is_ok() {
                thread::sleep(check);
            }
        });
        Self {
            repository: repository.into(),
            timing,
            script: None,
            start: Instant::now(),
            checks,
            answered: Instant::now(),
        }
    }

    /// Keeps the script running, and says when to give up on it.
    pub(super) fn failed(&mut self) -> bool {
        while let Ok(answered) = self.checks.try_recv() {
            if answered {
                self.answered = Instant::now();
            }
        }
        if self.answered.elapsed() >= self.timing.silence {
            eprintln!("[carrot_web] native web does not answer");
            return true;
        }
        let Some(script) = &mut self.script else {
            return Instant::now() >= self.start && !self.spawn();
        };
        match script.try_wait() {
            Ok(None) => false,
            Ok(Some(status)) if status.success() => {
                println!("[carrot_web] native web has another owner or was stopped");
                self.script = None;
                self.start = Instant::now() + self.timing.retry;
                false
            }
            Ok(Some(status)) => {
                eprintln!("[carrot_web] native web gave up: {status}");
                true
            }
            Err(error) => {
                eprintln!("[carrot_web] native web lost: {error}");
                true
            }
        }
    }

    fn spawn(&mut self) -> bool {
        match Command::new("bash")
            .arg(self.repository.join(SCRIPT))
            .arg(&self.repository)
            .arg("external")
            .env_remove("CARROT_BOOT_LOCK_FD")
            .process_group(0)
            .spawn()
        {
            Ok(script) => {
                self.script = Some(script);
                true
            }
            Err(error) => {
                eprintln!("[carrot_web] native web launch failed: {error}");
                false
            }
        }
    }

    /// Lets the web close by itself first. Dropping it kills what is left.
    pub(super) fn finish(mut self) {
        let Some(script) = &mut self.script else {
            return;
        };
        if let Ok(None) = script.try_wait() {
            if let Some(pid) = pid(script) {
                let _ = kill_process(pid, Signal::TERM);
            }
        }
        let deadline = Instant::now() + self.timing.stop;
        while matches!(script.try_wait(), Ok(None)) && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(25));
        }
    }
}

impl Drop for Native {
    fn drop(&mut self) {
        if let Some(script) = &mut self.script {
            // A server the script left behind would keep the port.
            if let Some(pid) = pid(script) {
                let _ = kill_process_group(pid, Signal::KILL);
            }
            let _ = script.wait();
        }
    }
}

fn pid(child: &Child) -> Option<Pid> {
    i32::try_from(child.id()).ok().and_then(Pid::from_raw)
}

/// The web answers, or has no address to answer on yet. The interfaces are the
/// script's. It takes private addresses only; another one also needs the server
/// that listens on all of them.
fn reachable(ip: &Path, port: u16) -> bool {
    let Ok(output) = Command::new(ip)
        .args(["-o", "-4", "addr", "show", "up", "scope", "global"])
        .output()
    else {
        return false;
    };
    let text = String::from_utf8_lossy(&output.stdout);
    let addresses: Vec<Ipv4Addr> = text
        .lines()
        .filter_map(|line| {
            let mut fields = line.split_whitespace().skip(1);
            let device = fields.next()?;
            let address = fields.nth(1)?.split('/').next()?.parse().ok()?;
            (device == "wlan0" || device.starts_with("eth") || device.starts_with("en"))
                .then_some(address)
        })
        .collect();
    if addresses.is_empty() {
        return output.status.success();
    }
    addresses
        .into_iter()
        .any(|address| answers((address, port).into()).unwrap_or(false))
}

fn answers(address: SocketAddr) -> io::Result<bool> {
    let limit = Duration::from_secs(5);
    let mut stream = TcpStream::connect_timeout(&address, limit)?;
    stream.set_read_timeout(Some(limit))?;
    write!(
        stream,
        "HEAD / HTTP/1.1\r\nHost: {address}\r\nConnection: close\r\n\r\n"
    )?;
    let mut start = [0; 5];
    stream.read_exact(&mut start)?;
    Ok(&start == b"HTTP/")
}
