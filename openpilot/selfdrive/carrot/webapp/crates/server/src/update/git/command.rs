use rustix::fs::{OFlags, fcntl_setfl};
use std::{
    fs::File,
    io::{ErrorKind, Read},
    os::unix::process::CommandExt,
    path::Path,
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};

enum Transport {
    Local,
    Remote,
    Prepare { max_pack: u64 },
    Import,
}

pub(super) struct Git<'a> {
    pub root: &'a Path,
    pub scratch: Option<(&'a Path, &'a str)>,
    pub deadline: Instant,
}

impl Git<'_> {
    pub fn local(&self, args: &[&str]) -> Result<String, ()> {
        self.capture(args, Transport::Local, None)
    }

    pub fn remote(&self, args: &[&str]) -> Result<String, ()> {
        self.capture(args, Transport::Remote, None)
    }

    pub fn prepare(&self, args: &[&str], max_pack: u64) -> Result<String, ()> {
        self.capture(args, Transport::Prepare { max_pack }, None)
    }

    pub fn import(&self, args: &[&str], lock: &File) -> Result<String, ()> {
        self.capture(args, Transport::Import, Some(lock))
    }

    pub fn locked(&self, args: &[&str], lock: &File) -> Result<String, ()> {
        self.capture(args, Transport::Local, Some(lock))
    }

    // A log walk that excludes newer commits can yield a false negative when
    // commit timestamps go backwards. Ask Git about reachability directly.
    pub fn is_ancestor(&self, old: &str, new: &str, lock: &File) -> Result<bool, ()> {
        let args = ["merge-base", "--is-ancestor", old, new];
        match self.run(&args, Transport::Local, Some(lock), 30, |_| Ok(true))? {
            0 => Ok(true),
            1 => Ok(false),
            _ => Err(()),
        }
    }

    fn capture(
        &self,
        args: &[&str],
        transport: Transport,
        lock: Option<&File>,
    ) -> Result<String, ()> {
        let mut output = Vec::new();
        let seconds = match transport {
            Transport::Prepare { .. } => 90,
            Transport::Remote => 12,
            Transport::Import => 30,
            Transport::Local if lock.is_some() => 30,
            Transport::Local => 3,
        };
        let code = self.run(args, transport, lock, seconds, |chunk| {
            if output.len() + chunk.len() > 512 * 1024 {
                return Err(());
            }
            output.extend_from_slice(chunk);
            Ok(true)
        })?;
        if code != 0 {
            return Err(());
        }
        String::from_utf8(output).map_err(|_| ())
    }

    pub fn local_stream(
        &self,
        args: &[&str],
        on_chunk: impl FnMut(&[u8]) -> Result<bool, ()>,
    ) -> Result<(), ()> {
        match self.run(args, Transport::Local, None, 15, on_chunk)? {
            0 => Ok(()),
            _ => Err(()),
        }
    }

    fn run(
        &self,
        args: &[&str],
        transport: Transport,
        lock: Option<&File>,
        seconds: u64,
        mut on_chunk: impl FnMut(&[u8]) -> Result<bool, ()>,
    ) -> Result<i32, ()> {
        // Limit the child before Git can fork a transport or index-pack. Applying
        // prlimit to an already-running Git process can miss its first helper.
        let mut git = match transport {
            Transport::Prepare { max_pack } => limited_git(max_pack),
            Transport::Remote if self.scratch.is_some() => limited_git(16 * 1024 * 1024),
            _ => Command::new("/usr/bin/git"),
        };
        git.current_dir(self.root)
            .env_clear()
            .env("PATH", "/usr/bin:/bin")
            .env("LC_ALL", "C.UTF-8")
            .env("GIT_TERMINAL_PROMPT", "0")
            .env("GIT_OPTIONAL_LOCKS", "0")
            .env("GIT_NO_REPLACE_OBJECTS", "1")
            .env(
                "GIT_ALLOW_PROTOCOL",
                match transport {
                    Transport::Remote | Transport::Prepare { .. } => "https:ssh:git:file",
                    Transport::Import => "file",
                    Transport::Local => "",
                },
            )
            .args(["-c", "core.hooksPath=/dev/null", "-c", "credential.helper="])
            .args(args)
            // A duplicate of the cooperative flock keeps a mutating Git child
            // protected even if the web server exits. No command reads input.
            .stdin(match lock {
                Some(file) => Stdio::from(file.try_clone().map_err(|_| ())?),
                None => Stdio::null(),
            })
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .process_group(0);
        if matches!(transport, Transport::Local | Transport::Import) {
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

        let timeout = Duration::from_secs(seconds);
        let deadline = self.deadline.min(Instant::now() + timeout);
        if Instant::now() >= deadline {
            return Err(());
        }
        let mut child = git.spawn().map_err(|_| ())?;
        let result = (|| {
            let mut stdout = child.stdout.take().ok_or(())?;
            fcntl_setfl(&stdout, OFlags::NONBLOCK).map_err(|_| ())?;
            let mut buffer = [0; 16 * 1024];
            while Instant::now() < deadline {
                match stdout.read(&mut buffer) {
                    Ok(0) => {
                        if let Some(status) = child.try_wait().map_err(|_| ())? {
                            return Ok(Some(status));
                        }
                    }
                    Ok(n) => {
                        if !on_chunk(&buffer[..n])? {
                            return Ok(None);
                        }
                        continue;
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => {}
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => break,
                }
                thread::sleep(Duration::from_millis(1));
            }
            Err(())
        })();
        if !matches!(result, Ok(Some(_))) {
            // The child is still unreaped. Stop its transport and pack helpers as well.
            #[cfg(target_os = "linux")]
            if let Some(group) = rustix::process::Pid::from_raw(child.id() as i32) {
                let _ = rustix::process::kill_process_group(group, rustix::process::Signal::KILL);
            }
            let _ = child.kill();
            let _ = child.wait();
        }
        match result? {
            Some(status) => status.code().ok_or(()),
            None => Ok(0), // The stream consumer already has its complete page.
        }
    }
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
