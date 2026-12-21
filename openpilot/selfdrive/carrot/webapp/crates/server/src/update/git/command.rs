use rustix::fs::{OFlags, fcntl_setfl};
use std::{
    io::{ErrorKind, Read},
    os::unix::process::CommandExt,
    path::Path,
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};

pub(super) struct Git<'a> {
    pub root: &'a Path,
    pub scratch: Option<(&'a Path, &'a str)>,
    pub deadline: Instant,
}

impl Git<'_> {
    pub fn local(&self, args: &[&str]) -> Result<String, ()> {
        self.run(args, false)
    }

    pub fn remote(&self, args: &[&str]) -> Result<String, ()> {
        self.run(args, true)
    }

    fn run(&self, args: &[&str], network: bool) -> Result<String, ()> {
        let mut git = Command::new("/usr/bin/git");
        git.current_dir(self.root)
            .env_clear()
            .env("PATH", "/usr/bin:/bin")
            .env("LC_ALL", "C.UTF-8")
            .env("GIT_TERMINAL_PROMPT", "0")
            .env("GIT_OPTIONAL_LOCKS", "0")
            .env("GIT_NO_REPLACE_OBJECTS", "1")
            .env(
                "GIT_ALLOW_PROTOCOL",
                if network { "https:ssh:git:file" } else { "" },
            )
            .args(["-c", "core.hooksPath=/dev/null", "-c", "credential.helper="])
            .args(args)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .process_group(0);
        if !network {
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

        let timeout = Duration::from_secs(if network { 12 } else { 3 });
        let deadline = self.deadline.min(Instant::now() + timeout);
        if Instant::now() >= deadline {
            return Err(());
        }
        let mut child = git.spawn().map_err(|_| ())?;
        let result = (|| {
            // Some servers ignore blob filters. Bound each scratch pack as well
            // as the stdout pipe. Never change the server's own file limits.
            #[cfg(target_os = "linux")]
            if network && self.scratch.is_some() {
                use rustix::process::{Pid, Resource, getrlimit, prlimit};
                let pid = Pid::from_raw(child.id() as i32).ok_or(())?;
                let mut limit = getrlimit(Resource::Fsize);
                limit.current = Some(limit.current.unwrap_or(u64::MAX).min(16 * 1024 * 1024));
                prlimit(Some(pid), Resource::Fsize, limit).map_err(|_| ())?;
            }
            let stdout = child.stdout.take().ok_or(())?;
            fcntl_setfl(&stdout, OFlags::NONBLOCK).map_err(|_| ())?;
            const LIMIT: usize = 512 * 1024;
            let mut reader = stdout.take(LIMIT as u64 + 1);
            let mut output = Vec::new();
            while Instant::now() < deadline {
                let read = reader.read_to_end(&mut output);
                if output.len() > LIMIT {
                    break;
                }
                match read {
                    Ok(_) => {
                        if let Some(status) = child.try_wait().map_err(|_| ())? {
                            return Ok((status, output));
                        }
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => {}
                    Err(_) => break,
                }
                thread::sleep(Duration::from_millis(5));
            }
            Err(())
        })();
        if result.is_err() {
            // The child is still unreaped. Stop its transport and pack helpers as well.
            #[cfg(target_os = "linux")]
            if let Some(group) = rustix::process::Pid::from_raw(child.id() as i32) {
                let _ = rustix::process::kill_process_group(group, rustix::process::Signal::KILL);
            }
            let _ = child.kill();
            let _ = child.wait();
        }
        let (status, output) = result?;
        if !status.success() {
            return Err(());
        }
        String::from_utf8(output).map_err(|_| ())
    }
}
