use carrot_protocol::update::GitOutcome;
use rustix::fs::{OFlags, fcntl_setfl};
use std::{
    ffi::OsStr,
    fs::File,
    io::{ErrorKind, Read},
    os::unix::process::CommandExt,
    path::Path,
    process::{Child, Command, ExitStatus, Stdio},
    thread,
    time::{Duration, Instant},
};

/// Why Git stopped. Its own text may contain an address with a token, so only
/// this classification leaves the runner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Fault {
    NoSpace,
    /// The remote no longer offers the requested commit.
    Gone,
    Offline,
    Other,
}

impl Fault {
    fn classify(transport: &Transport, stderr: &[u8]) -> Self {
        let text = String::from_utf8_lossy(stderr);
        // Only judge this device. The server relays its own trouble as "remote:".
        let any = |parts: &[&str]| {
            text.lines()
                .filter(|line| !line.starts_with("remote:"))
                .any(|line| parts.iter().any(|part| line.contains(part)))
        };
        // 25 is SIGXFSZ, the pack limit derived from the free space.
        if any(&[
            "No space left on device",
            "Disk quota exceeded",
            "signal 25",
        ]) {
            Self::NoSpace
        } else if text.contains("not our ref") || text.contains("unadvertised object") {
            Self::Gone
        } else if matches!(transport, Transport::Local) {
            Self::Other
        } else {
            Self::Offline
        }
    }
}

impl From<std::io::Error> for Fault {
    fn from(error: std::io::Error) -> Self {
        match error.kind() {
            ErrorKind::StorageFull | ErrorKind::QuotaExceeded => Self::NoSpace,
            _ => Self::Other,
        }
    }
}

impl From<Fault> for GitOutcome {
    fn from(fault: Fault) -> Self {
        match fault {
            Fault::NoSpace => Self::NoSpace,
            Fault::Gone => Self::Conflict,
            Fault::Offline => Self::Offline,
            Fault::Other => Self::Failed,
        }
    }
}

const STDERR_TAIL: usize = 8 * 1024;
const MINUTE: Duration = Duration::from_secs(60);

enum Transport {
    Local,
    Remote,
    Compare,
    Prepare { max_pack: u64 },
}

/// Stop a silent transport early, but never stop Git abruptly while it writes
/// the checkout: a killed writer leaves its lock and half of the new files.
struct Limit {
    silence: Duration,
    total: Duration,
    gentle: bool,
}

impl Limit {
    fn new(transport: &Transport, locked: bool) -> Self {
        let (silence, total) = match transport {
            Transport::Prepare { .. } => (MINUTE + MINUTE / 2, 60 * MINUTE),
            Transport::Compare => (MINUTE / 2, 2 * MINUTE),
            Transport::Local if locked => (15 * MINUTE, 15 * MINUTE),
            Transport::Remote | Transport::Local => (MINUTE / 2, MINUTE / 2),
        };
        Self {
            silence,
            total,
            gentle: locked,
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Git<'a> {
    pub root: &'a Path,
    pub scratch: Option<(&'a Path, &'a str)>,
    /// A private copy of the index, for looking at local edits.
    pub index: Option<&'a Path>,
    pub deadline: Instant,
}

impl<'a> Git<'a> {
    pub fn new(root: &'a Path, limit: Duration) -> Self {
        Self {
            root,
            scratch: None,
            index: None,
            deadline: Instant::now() + limit,
        }
    }

    pub fn local(&self, args: &[&str]) -> Result<String, ()> {
        self.capture(args, Transport::Local, None).map_err(|_| ())
    }

    pub fn remote(&self, args: &[&str]) -> Result<String, ()> {
        self.capture(args, Transport::Remote, None).map_err(|_| ())
    }

    pub fn fetch_prune(&self, lock: &File) -> Result<String, Fault> {
        self.capture(
            &[
                "fetch",
                "--all",
                "--prune",
                "--no-recurse-submodules",
                "--no-auto-maintenance",
            ],
            Transport::Remote,
            Some(lock),
        )
    }

    pub fn compare(&self, args: &[&str]) -> Result<String, ()> {
        self.capture(args, Transport::Compare, None).map_err(|_| ())
    }

    pub fn prepare(&self, args: &[&str], max_pack: u64) -> Result<String, Fault> {
        self.capture(args, Transport::Prepare { max_pack }, None)
    }

    pub fn locked(&self, args: &[&str], lock: &File) -> Result<String, Fault> {
        self.capture(args, Transport::Local, Some(lock))
    }

    // A log walk that excludes newer commits can yield a false negative when
    // commit timestamps go backwards. Ask Git about reachability directly.
    pub fn is_ancestor(&self, old: &str, new: &str, lock: &File) -> Result<bool, Fault> {
        let args = ["merge-base", "--is-ancestor", old, new];
        match self.run(&args, &Transport::Local, Some(lock), |_| Ok(true))? {
            (0, _) => Ok(true),
            (1, _) => Ok(false),
            (_, stderr) => Err(Fault::classify(&Transport::Local, &stderr)),
        }
    }

    fn capture(
        &self,
        args: &[&str],
        transport: Transport,
        lock: Option<&File>,
    ) -> Result<String, Fault> {
        let output = self.collect(args, transport, lock, 512 * 1024)?;
        String::from_utf8(output).map_err(|_| Fault::Other)
    }

    /// File lists of a whole tree, with names that need not be UTF-8.
    pub fn bytes(&self, args: &[&OsStr], lock: &File) -> Result<Vec<u8>, Fault> {
        self.collect(args, Transport::Local, Some(lock), 32 * 1024 * 1024)
    }

    fn collect(
        &self,
        args: &[impl AsRef<OsStr>],
        transport: Transport,
        lock: Option<&File>,
        limit: usize,
    ) -> Result<Vec<u8>, Fault> {
        let mut output = Vec::new();
        let (code, stderr) = self.run(args, &transport, lock, |chunk| {
            if output.len() + chunk.len() > limit {
                return Err(());
            }
            output.extend_from_slice(chunk);
            Ok(true)
        })?;
        if code != 0 {
            return Err(Fault::classify(&transport, &stderr));
        }
        Ok(output)
    }

    pub fn local_stream(
        &self,
        args: &[&str],
        on_chunk: impl FnMut(&[u8]) -> Result<bool, ()>,
    ) -> Result<(), ()> {
        match self.run(args, &Transport::Local, None, on_chunk) {
            Ok((0, _)) => Ok(()),
            _ => Err(()),
        }
    }

    fn run(
        &self,
        args: &[impl AsRef<OsStr>],
        transport: &Transport,
        lock: Option<&File>,
        mut on_chunk: impl FnMut(&[u8]) -> Result<bool, ()>,
    ) -> Result<(i32, Vec<u8>), Fault> {
        // Limit the child before Git can fork a transport or index-pack. Applying
        // prlimit to an already-running Git process can miss its first helper.
        let mut git = match transport {
            Transport::Prepare { max_pack } => limited_git(*max_pack),
            Transport::Remote | Transport::Compare if self.scratch.is_some() => {
                limited_git(16 * 1024 * 1024)
            }
            _ => Command::new("/usr/bin/git"),
        };
        git.current_dir(self.root)
            .env_clear()
            .env("PATH", "/usr/bin:/bin")
            .env("LC_ALL", "C.UTF-8")
            .env("GIT_TERMINAL_PROMPT", "0")
            .env("GIT_OPTIONAL_LOCKS", "0")
            .env("GIT_NO_REPLACE_OBJECTS", "1")
            .env("GIT_LITERAL_PATHSPECS", "1")
            .env(
                "GIT_ALLOW_PROTOCOL",
                match transport {
                    Transport::Local => "",
                    _ => "https:ssh:git:file",
                },
            )
            .args(["-c", "core.hooksPath=/dev/null", "-c", "credential.helper="])
            // The launcher turns these off for the device. A background repack
            // needs more memory than a driving device can spare.
            .args(["-c", "gc.auto=0", "-c", "maintenance.auto=false"]);
        if lock.is_some() || self.scratch.is_some() {
            // A device loses power without notice.
            git.args(["-c", "core.fsync=all", "-c", "core.logAllRefUpdates=always"]);
            for role in ["AUTHOR", "COMMITTER"] {
                git.env(format!("GIT_{role}_NAME"), "Carrot Web")
                    .env(format!("GIT_{role}_EMAIL"), "carrot-web@localhost");
            }
        }
        git.args(args)
            // A duplicate of the cooperative flock keeps a mutating Git child
            // protected even if the web server exits. No command reads input.
            .stdin(match lock {
                Some(file) => Stdio::from(file.try_clone().map_err(|_| Fault::Other)?),
                None => Stdio::null(),
            })
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .process_group(0);
        if matches!(transport, Transport::Local) {
            // Also deny protocols above for older Git versions without this switch.
            git.env("GIT_NO_LAZY_FETCH", "1");
        }
        if let Some((dir, url)) = self.scratch {
            // Keep the transport URL out of argv, the temporary config and all responses.
            git.env("GIT_DIR", dir)
                .env("GIT_CONFIG_COUNT", "1")
                .env("GIT_CONFIG_KEY_0", "remote.source.url")
                .env("GIT_CONFIG_VALUE_0", url);
        }
        if let Some(index) = self.index {
            git.env("GIT_INDEX_FILE", index);
        }

        let limit = Limit::new(transport, lock.is_some());
        let deadline = self.deadline.min(Instant::now() + limit.total);
        if Instant::now() >= deadline {
            return Err(Fault::Other);
        }
        let mut child = git.spawn().map_err(|_| Fault::Other)?;
        let mut stderr = Vec::new();
        let result = self.watch(&mut child, &limit, deadline, &mut stderr, &mut on_chunk);
        if !matches!(result, Ok(Some(_))) {
            stop(&mut child, limit.gentle);
        }
        match result {
            // The stream consumer already has its complete page.
            Ok(None) => Ok((0, stderr)),
            Ok(Some(status)) => match status.code() {
                Some(code) => Ok((code, stderr)),
                None => Err(Fault::classify(transport, &stderr)),
            },
            Err(()) if matches!(transport, Transport::Local) => Err(Fault::Other),
            Err(()) => Err(Fault::Offline),
        }
    }

    fn watch(
        &self,
        child: &mut Child,
        limit: &Limit,
        deadline: Instant,
        errors: &mut Vec<u8>,
        on_chunk: &mut impl FnMut(&[u8]) -> Result<bool, ()>,
    ) -> Result<Option<ExitStatus>, ()> {
        let mut stdout = child.stdout.take().ok_or(())?;
        let mut stderr = child.stderr.take().ok_or(())?;
        fcntl_setfl(&stdout, OFlags::NONBLOCK).map_err(|_| ())?;
        fcntl_setfl(&stderr, OFlags::NONBLOCK).map_err(|_| ())?;
        let mut buffer = [0; 16 * 1024];
        let mut heard = Instant::now();
        let mut pause = 1;
        while Instant::now() < deadline && heard.elapsed() < limit.silence {
            let ended = match stdout.read(&mut buffer) {
                Ok(0) => child.try_wait().map_err(|_| ())?,
                Ok(n) => {
                    (heard, pause) = (Instant::now(), 1);
                    if !on_chunk(&buffer[..n])? {
                        return Ok(None);
                    }
                    continue;
                }
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::Interrupted) => {
                    None
                }
                Err(_) => return Err(()),
            };
            // Read after the exit status, so the last message is complete.
            while let Ok(n @ 1..) = stderr.read(&mut buffer) {
                (heard, pause) = (Instant::now(), 1);
                errors.extend_from_slice(&buffer[..n]);
                errors.drain(..errors.len().saturating_sub(STDERR_TAIL));
            }
            if ended.is_some() {
                return Ok(ended);
            }
            thread::sleep(Duration::from_millis(pause));
            pause = (pause * 2).min(16);
        }
        Err(())
    }
}

fn stop(child: &mut Child, gentle: bool) {
    #[cfg(target_os = "linux")]
    if let Some(group) = rustix::process::Pid::from_raw(child.id() as i32) {
        use rustix::process::{Signal, kill_process_group};
        // The child is still unreaped. Stop its transport and pack helpers as well.
        if gentle {
            // Git removes its locks on SIGTERM. If it cannot even do that, its
            // copy of the checkout lock keeps other writers out until it ends.
            let _ = kill_process_group(group, Signal::TERM);
            let asked = Instant::now();
            while asked.elapsed() < MINUTE {
                if !matches!(child.try_wait(), Ok(None)) {
                    return;
                }
                thread::sleep(Duration::from_millis(20));
            }
            return;
        }
        let _ = kill_process_group(group, Signal::KILL);
    }
    let _ = gentle;
    let _ = child.kill();
    let _ = child.wait();
}

#[cfg(target_os = "linux")]
fn limited_git(cap: u64) -> Command {
    use rustix::process::{Resource, getrlimit};
    let cap = getrlimit(Resource::Fsize)
        .current
        .unwrap_or(u64::MAX)
        .min(cap);
    let mut command = Command::new("/usr/bin/prlimit");
    command
        .arg(format!("--fsize={cap}"))
        .args(["--", "/usr/bin/git"]);
    command
}

#[cfg(not(target_os = "linux"))]
fn limited_git(_: u64) -> Command {
    Command::new("/usr/bin/git")
}

#[test]
fn git_messages_name_a_cause_without_leaving_the_runner() {
    let pack = Transport::Prepare { max_pack: 1 };
    for (transport, text, fault) in [
        (
            &pack,
            "fatal: write error: No space left on device",
            Fault::NoSpace,
        ),
        (&pack, "error: index-pack died of signal 25", Fault::NoSpace),
        (
            &pack,
            "fatal: unable to access 'https://a:b@host/': Could not resolve host",
            Fault::Offline,
        ),
        (
            &pack,
            "fatal: Could not read from remote repository.",
            Fault::Offline,
        ),
        (&pack, "remote: fatal: bad object 12", Fault::Offline),
        (
            &pack,
            "fatal: remote error: upload-pack: not our ref 12",
            Fault::Gone,
        ),
        (&Transport::Local, "fatal: pathspec", Fault::Other),
    ] {
        assert_eq!(Fault::classify(transport, text.as_bytes()), fault, "{text}");
    }
}

#[test]
fn a_stopped_writer_removes_its_own_lock() {
    use std::fs;
    let root = std::env::temp_dir().join(format!("cw-stop-{}", getrandom::u64().unwrap()));
    fs::create_dir(&root).unwrap();
    let git = Git::new(&root, Duration::from_secs(20));
    let lock = File::create(root.join("lock")).unwrap();
    git.locked(&["init", "-q"], &lock).unwrap();
    fs::write(root.join(".gitattributes"), "slow filter=slow\n").unwrap();
    fs::write(root.join("slow"), "1").unwrap();
    git.locked(&["config", "filter.slow.clean", "sleep 9; cat"], &lock)
        .unwrap();
    let hurried = Git::new(&root, Duration::from_millis(500));
    let started = Instant::now();
    assert_eq!(hurried.locked(&["add", "slow"], &lock), Err(Fault::Other));
    assert!(started.elapsed() < Duration::from_secs(8));
    assert!(!root.join(".git/index.lock").exists());
    fs::remove_dir_all(root).unwrap();
}
