//! Live readings, navigation and the road video from the packaged collector.
//!
//! Every reader takes one of the 40 slots that a msgq queue shares with the
//! driving processes. The old web's broker read more queues than this one does,
//! and a collector leaves two slots free instead of evicting the others. An owner
//! can still close the readers with one file:
//!
//!   echo off > /data/carrot/live-queue
//!
//! It is read when the web starts, so restart the web after writing or removing
//! it. The recovery copy never reads a queue.
//!
//! Carrot Vision's video comes from this web itself. The separate WebRTC service
//! of earlier versions remains selectable:
//!
//!   echo webrtc > /data/carrot/vision-transport
//!
//! Manager reads the same file to start that service and its encoder, so reboot
//! after writing or removing it. Two encoders must never publish the same queue.
use carrot_platform::Params;
use carrot_web::{RoadHub, http::NaviHub, telemetry::Telemetry};
use rustix::fs::{Mode, OFlags, open};
use std::{
    env,
    fs::{self, File},
    io::{self, Read},
    os::unix::fs::{DirBuilderExt, FileTypeExt, MetadataExt},
    path::{Path, PathBuf},
    pin::Pin,
    process::Stdio,
    time::Duration,
};
use tokio::{
    io::AsyncReadExt,
    net::{UnixDatagram, UnixListener},
    process::Command,
    sync::watch,
    task::JoinSet,
    time::{Instant, sleep, timeout},
};

const SWITCH: &str = "live-queue";
const TRANSPORT: &str = "vision-transport";
const CAPTURE: &str = "capture.sock";
const NAVI: &str = "navi.sock";
const ROAD: &str = "road.sock";
const CABIN: &str = "cabin.sock";
const SOCKETS: [&str; 4] = [CAPTURE, NAVI, ROAD, CABIN];
const READY: Duration = Duration::from_secs(5);
/// Closing stdin releases the slots. A kill leaks one per queue, so it is the
/// last resort and the restarts of one web process are counted.
const RELEASE: Duration = Duration::from_millis(600);
const RESTARTS: u32 = 8;
/// A collector that ran this long and ended by itself has released its slots.
const HEALTHY: Duration = Duration::from_secs(60);

type Task = Pin<Box<dyn Future<Output = io::Result<()>> + Send>>;

fn chosen(root: &Path, file: &str, value: &str) -> bool {
    let read = || -> io::Result<String> {
        let flags = OFlags::RDONLY | OFlags::CLOEXEC | OFlags::NONBLOCK;
        let file = File::from(open(root.join(file), flags, Mode::empty())?);
        let mut text = String::new();
        file.take(256).read_to_string(&mut text)?;
        Ok(text)
    };
    read().is_ok_and(|text| text.trim() == value)
}

pub(super) fn selected(root: &Path) -> bool {
    !chosen(root, SWITCH, "off")
}

/// The owner asked for the separate video service.
pub(super) fn webrtc(root: &Path) -> bool {
    chosen(root, TRANSPORT, "webrtc")
}

/// An encoder of the web itself. It is built with the checkout, and the collector
/// binds it to this process.
fn encoder(collector: &Path, repository: &Path, mode: &str, name: &str) -> Command {
    let mut command = Command::new(collector);
    command
        .args(["--encoder", "./encoderd", mode])
        .env("MANAGER_DAEMON", name)
        .current_dir(repository.join("openpilot/system/loggerd"));
    command
}

/// Sockets are bound before the router exists. Nothing reads a queue until start.
pub(super) struct Live {
    pub telemetry: Telemetry,
    pub navi: NaviHub,
    pub road: Option<RoadHub>,
    /// The driver camera, only while the car is off.
    pub cabin: RoadHub,
    receive: Task,
    serve: Vec<(&'static str, Task)>,
    collectors: Collectors,
    stop: watch::Sender<bool>,
}

struct Collectors {
    program: PathBuf,
    dir: PathBuf,
    device: bool,
}

/// The web owner lock is held, so any socket left here belongs to a dead process.
fn private(dir: &Path) -> io::Result<()> {
    match fs::DirBuilder::new().mode(0o700).create(dir) {
        Err(error) if error.kind() != io::ErrorKind::AlreadyExists => return Err(error),
        _ => (),
    }
    let meta = fs::symlink_metadata(dir)?;
    if !meta.is_dir()
        || meta.uid() != rustix::process::getuid().as_raw()
        || meta.mode() & 0o077 != 0
    {
        return Err(io::Error::other("collector directory is not private"));
    }
    for name in SOCKETS {
        let socket = dir.join(name);
        match fs::symlink_metadata(&socket) {
            Ok(meta) if meta.file_type().is_socket() => fs::remove_file(socket)?,
            Err(error) if error.kind() == io::ErrorKind::NotFound => (),
            _ => return Err(io::Error::other("unexpected collector socket entry")),
        }
    }
    Ok(())
}

impl Live {
    /// `repository` is the device's checkout. A rehearsal has none and runs no encoder.
    pub fn open(
        dir: PathBuf,
        params: impl Fn() -> io::Result<Params>,
        repository: Option<&Path>,
        webrtc: bool,
    ) -> io::Result<Self> {
        private(&dir)?;
        let program = env::current_exe()?.with_file_name("carrot-collector");
        let (telemetry, receive) =
            Telemetry::from_collector(UnixDatagram::bind(dir.join(CAPTURE))?);
        let (stop, signal) = watch::channel(false);
        let (navi, run) =
            NaviHub::supervised(UnixListener::bind(dir.join(NAVI))?, params()?, signal);
        let mut serve: Vec<(_, Task)> = vec![("navigation", Box::pin(run))];
        let road = if webrtc {
            None
        } else {
            let (road, run) = RoadHub::supervised(
                UnixListener::bind(dir.join(ROAD))?,
                params()?,
                repository.map(|repository| {
                    encoder(
                        &program,
                        repository,
                        "--carrot-vision-road",
                        "carrot_vision_encoderd",
                    )
                }),
                stop.subscribe(),
            );
            serve.push(("road video", Box::pin(run)));
            Some(road)
        };
        let (cabin, run) = RoadHub::cabin(
            UnixListener::bind(dir.join(CABIN))?,
            params()?,
            repository
                .map(|repository| encoder(&program, repository, "--stream", "stream_encoderd")),
            stop.subscribe(),
        );
        serve.push(("driver camera", Box::pin(run)));
        Ok(Self {
            telemetry,
            navi,
            road,
            cabin,
            receive: Box::pin(receive),
            serve,
            collectors: Collectors {
                program,
                dir,
                device: repository.is_some(),
            },
            stop,
        })
    }

    pub fn start(self) -> Running {
        let mut tasks = JoinSet::new();
        let dir = self.collectors.dir.clone();
        // The heartbeat is how automatic installs know that the device is up.
        let mut purposes = vec![
            ("telemetry", &["--reattach", "--manager-state"][..]),
            ("navigation", &["--navi"]),
        ];
        if self.road.is_some() {
            purposes.push(("road video", &["--road"]));
        }
        for (name, modes) in purposes {
            let mut command = self.collectors.command(modes);
            let stop = self.stop.subscribe();
            tasks.spawn(async move { keep(name, &mut command, stop).await });
        }
        tasks.spawn(on_demand(
            "driver camera",
            self.collectors.command(&["--cabin"]),
            self.cabin.wanted(),
            self.stop.subscribe(),
        ));
        // Each accepts a new collector after a restart, and undoes its Params request.
        for (name, serve) in self.serve {
            tasks.spawn(async move {
                if let Err(error) = serve.await {
                    eprintln!("{name} relay stopped: {error}");
                }
            });
        }
        let receive = tokio::spawn(self.receive);
        Running {
            stop: self.stop,
            tasks,
            receive,
            dir,
        }
    }
}

pub(super) struct Running {
    stop: watch::Sender<bool>,
    tasks: JoinSet<()>,
    receive: tokio::task::JoinHandle<io::Result<()>>,
    dir: PathBuf,
}

impl Running {
    pub async fn shutdown(mut self, limit: Duration) {
        self.stop.send_replace(true);
        let finished = timeout(limit, async {
            while self.tasks.join_next().await.is_some() {}
        });
        if finished.await.is_err() {
            eprintln!("live readers did not finish in time");
        }
        self.receive.abort();
        for name in SOCKETS {
            let _ = fs::remove_file(self.dir.join(name));
        }
        let _ = fs::remove_dir(&self.dir);
    }
}

impl Collectors {
    fn command(&self, modes: &[&str]) -> Command {
        let mut command = Command::new(&self.program);
        command.args(modes).current_dir(&self.dir);
        if self.device {
            command.arg("--device-queue");
        }
        command
    }
}

/// Runs the collector only while its pictures are wanted.
async fn on_demand(
    name: &str,
    mut command: Command,
    mut wanted: watch::Receiver<bool>,
    mut stop: watch::Receiver<bool>,
) {
    loop {
        tokio::select! {
            // The pictures may still be wanted when the web stops.
            biased;
            _ = stop.wait_for(|stop| *stop) => return,
            asked = wanted.wait_for(|wanted| *wanted) => if asked.is_err() { return },
        }
        let (idle, signal) = watch::channel(false);
        let run = keep(name, &mut command, signal);
        tokio::pin!(run);
        let unwanted = async {
            tokio::select! {
                _ = stop.wait_for(|stop| *stop) => (),
                _ = wanted.wait_for(|wanted| !*wanted) => (),
            }
        };
        tokio::pin!(unwanted);
        tokio::select! {
            // It gave up. The next viewer may try again.
            () = &mut run => unwanted.await,
            () = &mut unwanted => {
                idle.send_replace(true);
                run.await;
            }
        }
    }
}

async fn keep(name: &str, command: &mut Command, mut stop: watch::Receiver<bool>) {
    command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        // A signal to the web's group must not cut off the release of the slots.
        .process_group(0);
    let mut delay = Duration::from_secs(1);
    let mut left = RESTARTS;
    loop {
        let started = Instant::now();
        match attempt(command, &mut stop).await {
            Ok(None) => return,
            Ok(Some(status)) => {
                eprintln!("{name} collector exited: {status}");
                if status.code().is_some() && started.elapsed() >= HEALTHY {
                    (delay, left) = (Duration::from_secs(1), RESTARTS);
                }
            }
            Err(error) => eprintln!("{name} collector failed: {error}"),
        }
        if left == 0 {
            break;
        }
        left -= 1;
        tokio::select! {
            _ = stop.wait_for(|stop| *stop) => return,
            () = sleep(delay) => (),
        }
        delay = (delay * 2).min(Duration::from_secs(60));
    }
    eprintln!("{name} collector stays off until the web restarts");
}

/// None means that the web is stopping.
async fn attempt(
    command: &mut Command,
    stop: &mut watch::Receiver<bool>,
) -> io::Result<Option<std::process::ExitStatus>> {
    if *stop.borrow() {
        return Ok(None);
    }
    let mut child = command.spawn()?;
    // Child::wait would otherwise close the shutdown pipe while it is running.
    let control = child.stdin.take();
    let mut output = child.stdout.take().unwrap();
    let mut reply = [0; 6];
    let ended = tokio::select! {
        biased;
        _ = stop.wait_for(|stop| *stop) => Ok(None),
        result = async {
            timeout(READY, output.read_exact(&mut reply)).await??;
            if &reply != b"ready\n" {
                return Err(io::Error::other("unexpected collector output"));
            }
            child.wait().await.map(Some)
        } => result,
    };
    // Releases the slots of a collector that is still running.
    drop(control);
    match timeout(RELEASE, child.wait()).await {
        Ok(status) => {
            status?;
        }
        Err(_) => child.kill().await?,
    }
    ended
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;

    fn fixture() -> PathBuf {
        let id = getrandom::u64().unwrap();
        let root = env::temp_dir().join(format!("carrot-live-{id:016x}"));
        fs::DirBuilder::new().mode(0o700).create(&root).unwrap();
        root
    }

    #[test]
    fn only_an_explicit_off_closes_the_readers() {
        let root = fixture();
        let switch = root.join(SWITCH);
        assert!(selected(&root));
        for (text, expected) in [
            ("off\n", false),
            ("off", false),
            ("", true),
            ("on\n", true),
            // The build ID that an earlier release asked for.
            ("0123abcd-aarch64-candidate\n", true),
        ] {
            fs::write(&switch, text).unwrap();
            assert_eq!(selected(&root), expected, "{text:?}");
        }
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn a_shared_directory_or_foreign_socket_entry_is_refused() {
        let root = fixture();
        let dir = root.join("live");
        private(&dir).unwrap();
        drop(std::os::unix::net::UnixDatagram::bind(dir.join(CAPTURE)).unwrap());
        private(&dir).unwrap();
        assert!(!dir.join(CAPTURE).exists());
        assert!(!webrtc(&root));
        fs::write(root.join(TRANSPORT), "webrtc\n").unwrap();
        assert!(webrtc(&root));
        fs::write(dir.join(NAVI), "").unwrap();
        assert!(private(&dir).is_err());
        fs::remove_file(dir.join(NAVI)).unwrap();
        fs::set_permissions(&dir, fs::Permissions::from_mode(0o755)).unwrap();
        assert!(private(&dir).is_err());
        fs::remove_dir_all(root).unwrap();
    }

    #[tokio::test]
    async fn a_crashed_collector_restarts_and_stops_through_its_input() {
        let root = fixture();
        // Crash once, then stay until the input closes.
        let script = "echo start >> log; test -e again || { touch again; exit 3; }; \
                      echo ready; cat; echo closed >> log";
        let mut command = Command::new("/bin/sh");
        command.args(["-c", script]).current_dir(&root);
        let (stop, signal) = watch::channel(false);
        let task = tokio::spawn(async move { keep("test", &mut command, signal).await });
        let log = root.join("log");
        let lines = || fs::read_to_string(&log).unwrap_or_default();
        for _ in 0..100 {
            if lines() == "start\nstart\n" {
                break;
            }
            sleep(Duration::from_millis(50)).await;
        }
        assert_eq!(lines(), "start\nstart\n");
        sleep(Duration::from_millis(100)).await;
        stop.send_replace(true);
        timeout(Duration::from_secs(2), task)
            .await
            .unwrap()
            .unwrap();
        assert_eq!(lines(), "start\nstart\nclosed\n");
        fs::remove_dir_all(root).unwrap();
    }

    #[tokio::test(start_paused = true)]
    async fn a_missing_program_is_retried_only_a_bounded_number_of_times() {
        let (_stop, signal) = watch::channel(false);
        let mut command = Command::new("/nonexistent/carrot-collector");
        keep("test", &mut command, signal).await;
    }

    #[tokio::test]
    async fn the_cabin_collector_runs_only_while_it_is_wanted() {
        let root = fixture();
        let mut command = Command::new("/bin/sh");
        command
            .args(["-c", "echo start >> log; echo ready; cat; echo end >> log"])
            .current_dir(&root);
        let (stop, signal) = watch::channel(false);
        let (wanted, demand) = watch::channel(false);
        let task = tokio::spawn(on_demand("test", command, demand, signal));
        let log = root.join("log");
        let reaches = async |expected: &str| {
            for _ in 0..100 {
                if fs::read_to_string(&log).unwrap_or_default() == expected {
                    return true;
                }
                sleep(Duration::from_millis(20)).await;
            }
            false
        };
        sleep(Duration::from_millis(100)).await;
        assert!(!log.exists());
        wanted.send_replace(true);
        assert!(reaches("start\n").await);
        wanted.send_replace(false);
        assert!(reaches("start\nend\n").await);
        wanted.send_replace(true);
        assert!(reaches("start\nend\nstart\n").await);
        stop.send_replace(true);
        timeout(Duration::from_secs(2), task)
            .await
            .unwrap()
            .unwrap();
        assert!(reaches("start\nend\nstart\nend\n").await);
        fs::remove_dir_all(root).unwrap();
    }
}
