//! Live readings and navigation from the packaged collector, and the video from the
//! packaged `carrot-vision`, which reads the queues itself while somebody watches.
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
use carrot_platform::Params;
use carrot_web::{
    RoadHub, Source,
    http::{FeedHub, NaviHub},
    telemetry::Telemetry,
};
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
const CAPTURE: &str = "capture.sock";
const NAVI: &str = "navi.sock";
const FEEDS: &str = "feeds.sock";
const ROAD: &str = "road.sock";
const CABIN: &str = "cabin.sock";
const SOCKETS: [&str; 5] = [CAPTURE, NAVI, FEEDS, ROAD, CABIN];
const READY: Duration = Duration::from_secs(5);
/// Closing stdin releases the slots. A kill leaks one per queue, so it is the
/// last resort and the restarts of one web process are counted.
const RELEASE: Duration = Duration::from_millis(600);
const RESTARTS: u32 = 8;
/// A collector that ran this long and ended by itself has released its slots.
const HEALTHY: Duration = Duration::from_secs(60);

type Task = Pin<Box<dyn Future<Output = io::Result<()>> + Send>>;

pub(super) fn selected(root: &Path) -> bool {
    let read = || -> io::Result<String> {
        let flags = OFlags::RDONLY | OFlags::CLOEXEC | OFlags::NONBLOCK;
        let file = File::from(open(root.join(SWITCH), flags, Mode::empty())?);
        let mut text = String::new();
        file.take(256).read_to_string(&mut text)?;
        Ok(text)
    };
    !read().is_ok_and(|text| text.trim() == "off")
}

/// Sockets are bound before the router exists. Nothing reads a queue until start.
pub(super) struct Live {
    pub telemetry: Telemetry,
    pub navi: NaviHub,
    /// Reads a queue only while another program asks for it.
    pub feeds: FeedHub,
    pub road: RoadHub,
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
    /// `device` reads the vehicle's own queues instead of a rehearsal's.
    pub fn open(
        dir: PathBuf,
        params: impl Fn() -> io::Result<Params>,
        device: bool,
    ) -> io::Result<Self> {
        private(&dir)?;
        let program = env::current_exe()?.with_file_name("carrot-collector");
        let (telemetry, receive) =
            Telemetry::from_collector(UnixDatagram::bind(dir.join(CAPTURE))?);
        let (stop, signal) = watch::channel(false);
        let (navi, run) =
            NaviHub::supervised(UnixListener::bind(dir.join(NAVI))?, params()?, signal);
        let (feeds, run_feeds) =
            FeedHub::supervised(UnixListener::bind(dir.join(FEEDS))?, stop.subscribe());
        let vision = |name| Source {
            socket: dir.join(name),
            program: program.with_file_name("carrot-vision"),
        };
        let (road, run_road) = RoadHub::road(vision(ROAD), params()?, stop.subscribe())?;
        let (cabin, run_cabin) = RoadHub::cabin(vision(CABIN), params()?, stop.subscribe())?;
        let serve: Vec<(_, Task)> = vec![
            ("navigation", Box::pin(run)),
            ("data", Box::pin(run_feeds)),
            ("road video", Box::pin(run_road)),
            ("driver camera", Box::pin(run_cabin)),
        ];
        Ok(Self {
            telemetry,
            navi,
            feeds,
            road,
            cabin,
            receive: Box::pin(receive),
            serve,
            collectors: Collectors {
                program,
                dir,
                device,
            },
            stop,
        })
    }

    pub fn start(self) -> Running {
        let mut tasks = JoinSet::new();
        let dir = self.collectors.dir.clone();
        // The heartbeat is how automatic installs know that the device is up.
        let purposes = [
            ("telemetry", &["--reattach", "--manager-state"][..]),
            ("navigation", &["--navi"]),
            ("data", &["--feeds"]),
        ];
        for (name, modes) in purposes {
            let mut command = self.collectors.command(modes);
            let stop = self.stop.subscribe();
            tasks.spawn(async move { keep(name, &mut command, stop).await });
        }
        // Each accepts a new connection after a restart, and undoes its Params request.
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
}
