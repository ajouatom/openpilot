//! Fake programs: a carrot_server that notes how it was started, a start script
//! per case, and an `ip` that puts the web on loopback.
use super::{native, serve, Native};
use std::{
    fs,
    io::Write,
    net::TcpListener,
    os::unix::fs::PermissionsExt,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

const SILENCE: Duration = Duration::from_millis(800);
const ADDRESS: &str = "echo '3: wlan0    inet 127.0.0.1/8 brd 127.255.255.255 scope global wlan0'";
const RUNS: &str = "sleep 60 & echo $! >> $1/children; wait";

struct Device {
    root: tempfile::TempDir,
    port: u16,
    stopped: Arc<AtomicBool>,
    watchdog: Option<JoinHandle<()>>,
}

impl Device {
    fn start(script: Option<&str>, ip: &str, port: u16) -> Self {
        let root = tempfile::tempdir().unwrap();
        for directory in ["rust/bin", "scripts"] {
            fs::create_dir_all(root.path().join(directory)).unwrap();
        }
        let program = |name: &str, body: &str| {
            let path = root.path().join(name);
            fs::write(&path, format!("#!/bin/bash\n{body}\n")).unwrap();
            fs::set_permissions(&path, fs::Permissions::from_mode(0o755)).unwrap();
            path
        };
        program(
            "rust/bin/openpilot-carrot-server",
            "echo \"$$ $* backend=${CARROT_WEB_BACKEND-}\" >> $OPENPILOT_ROOT/servers; exec sleep 60",
        );
        let ip = program("ip", ip);
        if let Some(script) = script {
            program("scripts/carrot_web_native.sh", script);
        }
        let stopped = Arc::new(AtomicBool::new(false));
        let (repository, stop) = (root.path().to_owned(), Arc::clone(&stopped));
        let native = script.map(|_| {
            let timing = native::Timing {
                retry: Duration::from_millis(100),
                check: Duration::from_millis(50),
                silence: SILENCE,
                stop: Duration::from_millis(500),
            };
            Native::new(&repository, ip, port, timing)
        });
        let watchdog = Some(thread::spawn(move || {
            let interval = Duration::from_millis(50);
            serve(&repository, &port.to_string(), interval, native, &stop).unwrap();
        }));
        Self {
            root,
            port,
            stopped,
            watchdog,
        }
    }

    fn lines(&self, name: &str) -> Vec<String> {
        fs::read_to_string(self.root.path().join(name))
            .unwrap_or_default()
            .lines()
            .map(str::to_owned)
            .collect()
    }

    /// How each carrot_server was started, without its PID.
    fn servers(&self) -> Vec<String> {
        let starts = self.lines("servers").into_iter();
        starts
            .map(|line| line.split_once(' ').unwrap().1.to_owned())
            .collect()
    }

    fn web(&self) -> String {
        format!("--host 0.0.0.0 --port {} backend=", self.port)
    }

    fn stop(&mut self) {
        self.stopped.store(true, Ordering::Relaxed);
        if let Some(watchdog) = self.watchdog.take() {
            watchdog.join().unwrap();
        }
    }

    fn running(&self) -> Vec<String> {
        let servers = self.lines("servers").into_iter();
        servers
            .map(|line| line.split_once(' ').unwrap().0.to_owned())
            .chain(self.lines("children"))
            .filter(|pid| {
                // A killed orphan can wait a moment for its new parent.
                fs::read_to_string(format!("/proc/{pid}/stat"))
                    .is_ok_and(|stat| !stat.contains(") Z "))
            })
            .collect()
    }
}

impl Drop for Device {
    fn drop(&mut self) {
        self.stopped.store(true, Ordering::Relaxed);
    }
}

fn until(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(20);
    while !done() {
        assert!(Instant::now() < deadline, "{what}");
        thread::sleep(Duration::from_millis(10));
    }
}

fn backend() -> String {
    "--host 127.0.0.1 --port 7001 backend=1".into()
}

fn listener() -> (TcpListener, u16) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    (listener, port)
}

/// Answers like a web until the flag falls.
fn web(listener: TcpListener) -> Arc<AtomicBool> {
    let open = Arc::new(AtomicBool::new(true));
    let answering = Arc::clone(&open);
    thread::spawn(move || {
        for stream in listener.incoming() {
            if !answering.load(Ordering::Relaxed) {
                return;
            }
            let _ = stream.unwrap().write_all(b"HTTP/1.1 403 Forbidden\r\n\r\n");
        }
    });
    open
}

#[test]
fn the_setting_and_the_device_select_the_native_web() {
    let root = tempfile::tempdir().unwrap();
    let selected = || native::selected(root.path(), root.path(), root.path());
    fs::create_dir_all(root.path().join("scripts")).unwrap();
    fs::create_dir_all(root.path().join("d")).unwrap();
    let files: [PathBuf; 3] =
        ["AGNOS", "TICI", "scripts/carrot_web_native.sh"].map(|file| root.path().join(file));
    for file in &files {
        assert!(!selected());
        fs::write(file, "").unwrap();
    }
    assert!(selected());
    let mode = root.path().join("d/CarrotWebMode");
    for (value, expected) in [
        ("1", true),
        ("1\n", true),
        ("0", false),
        ("", false),
        ("2", false),
    ] {
        fs::write(&mode, value).unwrap();
        assert_eq!(selected(), expected, "{value:?}");
    }
    // Unreadable is not absent.
    fs::remove_file(&mode).unwrap();
    fs::create_dir(&mode).unwrap();
    assert!(!selected());
}

#[test]
fn without_the_native_web_the_server_is_the_web() {
    let (_, port) = listener();
    let mut device = Device::start(None, "exit 1", port);
    until("server", || !device.servers().is_empty());
    assert_eq!(device.servers(), [device.web()]);
    device.stop();
    until("both ended", || device.running().is_empty());
}

#[test]
fn both_run_while_the_native_web_answers_and_end_together() {
    let (listener, port) = listener();
    let open = web(listener);
    let mut device = Device::start(Some(RUNS), ADDRESS, port);
    thread::sleep(SILENCE * 3);
    assert_eq!(device.servers(), [backend()]);
    assert_eq!(device.lines("children").len(), 1);
    assert_eq!(device.running().len(), 2);
    // It stops answering much later, for instance in the middle of a drive.
    open.store(false, Ordering::Relaxed);
    until("fallback", || device.servers().len() == 2);
    assert_eq!(device.servers()[1], device.web());
    assert_eq!(device.running().len(), 1);
    device.stop();
    until("both ended", || device.running().is_empty());
}

#[test]
fn stopping_ends_a_native_web_that_works() {
    let (listener, port) = listener();
    let _open = web(listener);
    let mut device = Device::start(Some(RUNS), ADDRESS, port);
    until("both", || device.running().len() == 2);
    device.stop();
    until("both ended", || device.running().is_empty());
}

#[test]
fn a_native_web_that_gives_up_leaves_the_port_to_the_server() {
    let (_, port) = listener();
    for script in [
        "exit 1",
        "kill -KILL $$",
        "sleep 60 & echo $! >> $1/children; exit 1",
    ] {
        let mut device = Device::start(Some(script), ADDRESS, port);
        until(script, || device.servers().last() == Some(&device.web()));
        // Only the last server is left, and it stays.
        until(script, || device.running().len() == 1);
        let starts = device.servers().len();
        thread::sleep(SILENCE * 2);
        assert_eq!(device.servers().len(), starts, "{script}");
        device.stop();
    }
}

#[test]
fn a_native_web_that_hangs_is_replaced() {
    let stubborn = "trap '' TERM; sleep 60 & echo $! >> $1/children; while :; do wait; done";
    // Nothing listens, or something does and never answers.
    let (silent, silent_port) = listener();
    let (closed, closed_port) = listener();
    drop(closed);
    for (ip, port) in [
        (ADDRESS, closed_port),
        (ADDRESS, silent_port),
        ("exit 1", closed_port),
        ("sleep 5", closed_port),
    ] {
        let mut device = Device::start(Some(stubborn), ip, port);
        until("fallback", || device.servers().len() == 2);
        assert_eq!(device.servers(), [backend(), device.web()]);
        until("nothing holds the port", || device.running().len() == 1);
        device.stop();
    }
    drop(silent);
}

#[test]
fn waiting_for_an_address_is_not_a_failure() {
    let (_, port) = listener();
    let other = "echo '1: tailscale0 inet 100.64.0.1/32 scope global tailscale0'";
    for ip in ["exit 0", other] {
        let device = Device::start(Some(RUNS), ip, port);
        thread::sleep(SILENCE * 3);
        assert_eq!(device.servers(), [backend()]);
    }
}

#[test]
fn a_clean_end_starts_the_native_web_again() {
    let (listener, port) = listener();
    let _open = web(listener);
    let device = Device::start(Some("echo 0 >> $1/children"), ADDRESS, port);
    until("restarts", || device.lines("children").len() >= 3);
    assert_eq!(device.servers(), [backend()]);
}

#[test]
fn a_server_that_ends_is_started_again_in_the_same_place() {
    let (listener, port) = listener();
    let _open = web(listener);
    let device = Device::start(Some(RUNS), ADDRESS, port);
    until("server", || !device.servers().is_empty());
    let first = device.lines("servers")[0].clone();
    std::process::Command::new("kill")
        .arg(first.split_once(' ').unwrap().0)
        .status()
        .unwrap();
    until("restart", || device.servers().len() == 2);
    assert_eq!(device.servers(), [backend(), backend()]);
    assert_eq!(device.lines("children").len(), 1);
}
