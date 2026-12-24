//! Live readings and navigation from the packaged collector. Off unless the
//! owner selects them for this exact build.
//!
//! Every reader takes one of the 40 slots that a msgq queue shares with the
//! driving processes, so the vehicle's queues stay closed until V03 has measured
//! that effect on a device. The one switch is this file:
//!
//!   basename "$(readlink /data/carrot/current-7000)" > /data/carrot/live-queue
//!
//! It holds the running build ID and is read when the web starts. Restart the web
//! after writing it. Remove it and restart to close the readers again. A missing
//! or unreadable file, another build and the recovery copy all leave them closed.
//! The manager queue is never read here, so automatic installs stay off too.
use carrot_platform::Params;
use carrot_web::{http::NaviHub, telemetry::Telemetry};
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
    time::{sleep, timeout},
};

const SWITCH: &str = "live-queue";
const CAPTURE: &str = "capture.sock";
const NAVI: &str = "navi.sock";
const READY: Duration = Duration::from_secs(5);
/// Closing stdin releases the slots. A kill leaks one per queue, so it is the
/// last resort and the restarts of one web process are counted.
const RELEASE: Duration = Duration::from_millis(600);
const RESTARTS: u32 = 8;

type Task = Pin<Box<dyn Future<Output = io::Result<()>> + Send>>;

pub(super) fn selected(root: &Path, build: &str) -> bool {
    let read = || -> io::Result<String> {
        let flags = OFlags::RDONLY | OFlags::CLOEXEC | OFlags::NONBLOCK | OFlags::NOFOLLOW;
        let file = File::from(open(root.join(SWITCH), flags, Mode::empty())?);
        if !file.metadata()?.is_file() {
            return Err(io::Error::other("not a file"));
        }
        let mut text = String::new();
        file.take(256).read_to_string(&mut text)?;
        Ok(text)
    };
    read().is_ok_and(|text| text.trim_end() == build)
}

/// Sockets are bound before the router exists. Nothing reads a queue until start.
pub(super) struct Live {
    pub telemetry: Telemetry,
    pub navi: NaviHub,
    receive: Task,
    serve: Task,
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
    for name in [CAPTURE, NAVI] {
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
    pub fn open(dir: PathBuf, params: Params, device: bool) -> io::Result<Self> {
        private(&dir)?;
        let (telemetry, receive) =
            Telemetry::from_collector(UnixDatagram::bind(dir.join(CAPTURE))?);
        let (stop, signal) = watch::channel(false);
        let (navi, serve) =
            NaviHub::supervised(UnixListener::bind(dir.join(NAVI))?, params, signal);
        Ok(Self {
            telemetry,
            navi,
            receive: Box::pin(receive),
            serve: Box::pin(serve),
            collectors: Collectors {
                program: env::current_exe()?.with_file_name("carrot-collector"),
                dir,
                device,
            },
            stop,
        })
    }

    pub fn start(self) -> Running {
        let mut tasks = JoinSet::new();
        let dir = self.collectors.dir.clone();
        for (name, mode) in [("telemetry", "--reattach"), ("navigation", "--navi")] {
            let command = self.collectors.command(mode);
            tasks.spawn(keep(name, command, self.stop.subscribe()));
        }
        // Accepts a new collector after each restart, and undoes its Params request.
        tasks.spawn(async move {
            if let Err(error) = self.serve.await {
                eprintln!("navigation relay stopped: {error}");
            }
        });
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
        for name in [CAPTURE, NAVI] {
            let _ = fs::remove_file(self.dir.join(name));
        }
        let _ = fs::remove_dir(&self.dir);
    }
}

impl Collectors {
    fn command(&self, mode: &str) -> Command {
        let mut command = Command::new(&self.program);
        command.arg(mode).current_dir(&self.dir);
        if self.device {
            command.arg("--device-queue");
        }
        command
    }
}

async fn keep(name: &str, mut command: Command, mut stop: watch::Receiver<bool>) {
    command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        // A signal to the web's group must not cut off the release of the slots.
        .process_group(0);
    let mut delay = Duration::from_secs(1);
    for _ in 0..=RESTARTS {
        match attempt(&mut command, &mut stop).await {
            Ok(None) => return,
            Ok(Some(status)) => eprintln!("{name} collector exited: {status}"),
            Err(error) => eprintln!("{name} collector failed: {error}"),
        }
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
    use std::os::unix::fs::{PermissionsExt, symlink};

    fn fixture() -> PathBuf {
        let id = getrandom::u64().unwrap();
        let root = env::temp_dir().join(format!("carrot-live-{id:016x}"));
        fs::DirBuilder::new().mode(0o700).create(&root).unwrap();
        root
    }

    #[test]
    fn only_the_running_build_id_opens_the_readers() {
        let root = fixture();
        let switch = root.join(SWITCH);
        assert!(!selected(&root, "build-a"));
        for (text, expected) in [
            ("build-a\n", true),
            ("build-a", true),
            ("build-b\n", false),
            ("build-a build-b", false),
            ("1", false),
            ("", false),
        ] {
            fs::write(&switch, text).unwrap();
            assert_eq!(selected(&root, "build-a"), expected, "{text:?}");
        }
        fs::write(root.join("other"), "build-a").unwrap();
        fs::remove_file(&switch).unwrap();
        symlink("other", &switch).unwrap();
        assert!(!selected(&root, "build-a"));
        fs::remove_file(&switch).unwrap();
        fs::create_dir(&switch).unwrap();
        assert!(!selected(&root, "build-a"));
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
        let task = tokio::spawn(async move { keep("test", command, signal).await });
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
        let command = Command::new("/nonexistent/carrot-collector");
        keep("test", command, signal).await;
    }
}
