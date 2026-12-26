//! Linux PTY. The host selects the executable and the session validates input.
use rustix::{
    fs::{Mode, OFlags, fcntl_setfl, open},
    io::{Errno, retry_on_intr},
    process::{Pid, Signal, WaitId, WaitIdOptions, kill_process, kill_process_group, waitid},
    pty::{OpenptFlags, grantpt, openpt, ptsname, unlockpt},
    termios::{
        InputModes, OptionalActions, Winsize, tcgetattr, tcgetpgrp, tcsetattr, tcsetwinsize,
    },
};
use std::{
    io,
    os::fd::OwnedFd,
    path::{Path, PathBuf},
    process::Command,
    time::Duration,
};
use tokio::{
    io::{Interest, unix::AsyncFd},
    process::Child,
    signal::unix::{SignalKind, signal},
    sync::Mutex,
    time::timeout,
};

const SETSID: &str = "/usr/bin/setsid";
const OPTIONS: [&str; 2] = ["--ctty", "--"];

pub(crate) fn command(program: &Path) -> Command {
    // setsid must exec in place. Do not make the child a process group leader
    // before exec, which would cause setsid to fork and lose our child handle.
    let mut cmd = Command::new(SETSID);
    cmd.args(OPTIONS)
        .arg(program)
        .env_clear()
        .env("TERM", "xterm-256color");
    cmd
}

/// By name, like openpty. The kernel of the comma 3 (4.9) has no TIOCGPTPEER.
fn peer(master: &OwnedFd) -> io::Result<OwnedFd> {
    let flags = OFlags::RDWR | OFlags::NOCTTY | OFlags::CLOEXEC;
    Ok(open(ptsname(master, Vec::new())?, flags, Mode::empty())?)
}

pub(super) struct Pty {
    master: AsyncFd<OwnedFd>,
    child: Child,
    pid: Pid,
    changed: Mutex<tokio::signal::unix::Signal>,
}

impl Pty {
    pub(super) fn spawn(command: Command, cols: u16, rows: u16) -> io::Result<Self> {
        if command.get_program() != SETSID
            || command.get_args().take(2).ne(OPTIONS)
            || command.get_args().nth(2).is_none()
        {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        let flags = OpenptFlags::RDWR | OpenptFlags::NOCTTY | OpenptFlags::CLOEXEC;
        let master = openpt(flags)?;
        grantpt(&master)?;
        unlockpt(&master)?;
        let slave = peer(&master)?;
        tcsetwinsize(&master, size(cols, rows))?;
        // Backspace erases a whole letter, not one byte of it.
        let mut modes = tcgetattr(&slave)?;
        modes.input_modes |= InputModes::IUTF8;
        tcsetattr(&slave, OptionalActions::Now, &modes)?;
        fcntl_setfl(&master, OFlags::NONBLOCK)?;
        // OwnedFd keeps the same open descriptor until AsyncFd drops it.
        // Tokio 1.54 only offers unsafe register() as the replacement.
        #[expect(
            deprecated,
            reason = "keep the safe API scoped to an owned PTY descriptor"
        )]
        let master: AsyncFd<OwnedFd> = AsyncFd::new(master)?;
        let changed = Mutex::new(signal(SignalKind::child())?);
        let child = tokio::process::Command::from(command)
            .stdin(slave.try_clone()?)
            .stdout(slave.try_clone()?)
            .stderr(slave)
            .kill_on_drop(true)
            .spawn()?;
        let pid = child
            .id()
            .and_then(|id| Pid::from_raw(id as i32))
            .ok_or(io::ErrorKind::NotFound)?;
        Ok(Self {
            master,
            child,
            pid,
            changed,
        })
    }

    pub(super) fn pid(&self) -> u32 {
        self.pid.as_raw_nonzero().get() as u32
    }

    pub(super) fn resize(&self, cols: u16, rows: u16) -> io::Result<()> {
        Ok(tcsetwinsize(self.master.get_ref(), size(cols, rows))?)
    }

    /// Folder of the program in the foreground. Unknown when it belongs to another user.
    pub(super) fn folder(&self) -> Option<PathBuf> {
        let group = tcgetpgrp(self.master.get_ref()).ok()?;
        std::fs::read_link(format!("/proc/{}/cwd", group.as_raw_nonzero())).ok()
    }

    // Observe the leader even if a descendant holds the slave open. Keep it
    // waitable until after the last group signal so its PID cannot be reused.
    async fn exited(&self) -> io::Result<()> {
        let mut changed = self.changed.lock().await;
        let flags = WaitIdOptions::EXITED | WaitIdOptions::NOHANG | WaitIdOptions::NOWAIT;
        while retry_on_intr(|| waitid(WaitId::Pid(self.pid), flags))?.is_none() {
            changed.recv().await.ok_or(io::ErrorKind::BrokenPipe)?;
        }
        Ok(())
    }

    pub(super) async fn read(&self, buf: &mut [u8]) -> io::Result<usize> {
        let mut read = |fd: &OwnedFd| match retry_on_intr(|| rustix::io::read(fd, &mut *buf)) {
            // Linux reports EIO after the last slave descriptor closes.
            Err(Errno::IO) => Ok(0),
            result => result.map_err(io::Error::from),
        };
        tokio::select! {
            biased;
            exited = self.exited() => {
                exited?;
                self.signal_group(Signal::KILL)?;
                // Drain any final bytes without awaiting more output.
                match read(self.master.get_ref()) {
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => Ok(0),
                    result => result,
                }
            }
            result = self.master.async_io(Interest::READABLE, &mut read) => result,
        }
    }

    pub(super) async fn write_all(&self, mut buf: &[u8]) -> io::Result<()> {
        timeout(Duration::from_secs(1), async {
            while !buf.is_empty() {
                let n = self
                    .master
                    .async_io(Interest::WRITABLE, |fd| {
                        retry_on_intr(|| rustix::io::write(fd, buf)).map_err(io::Error::from)
                    })
                    .await?;
                if n == 0 {
                    return Err(io::ErrorKind::WriteZero.into());
                }
                buf = &buf[n..];
            }
            Ok(())
        })
        .await?
    }

    fn signal_group(&self, signal: Signal) -> io::Result<()> {
        match kill_process_group(self.pid, signal) {
            // Shutdown can race the very first setsid call.
            Err(Errno::SRCH) => match kill_process(self.pid, signal) {
                Err(Errno::SRCH) => Ok(()),
                result => result.map_err(Into::into),
            },
            result => result.map_err(Into::into),
        }
    }

    /// A busy device can end the shell before it has told its background jobs, which
    /// have groups of their own. As in any terminal, nohup and setsid keep a job.
    fn hang_up_jobs(&self) {
        for entry in std::fs::read_dir("/proc").into_iter().flatten().flatten() {
            let job = entry
                .file_name()
                .to_str()
                .and_then(|name| name.parse().ok());
            let Some(job) = job.and_then(Pid::from_raw).filter(|job| *job != self.pid) else {
                continue;
            };
            let stat = std::fs::read_to_string(entry.path().join("stat")).unwrap_or_default();
            // The name may hold anything. State, parent, group and session follow it.
            let session = stat
                .rsplit(')')
                .next()
                .and_then(|rest| rest.split_whitespace().nth(3));
            if session.and_then(|id| id.parse().ok()) == Some(self.pid()) {
                let _ = kill_process(job, Signal::HUP);
            }
        }
    }

    pub(super) async fn shutdown(mut self) -> io::Result<()> {
        // Bash forwards the hangup to its background jobs, but can sleep through one that
        // arrives between a command and the next prompt. Repeat it before killing.
        for _ in 0..5 {
            self.signal_group(Signal::HUP)?;
            if timeout(Duration::from_millis(50), self.exited())
                .await
                .is_ok()
            {
                break;
            }
        }
        self.hang_up_jobs();
        self.signal_group(Signal::KILL)?;
        timeout(Duration::from_secs(1), self.child.wait()).await??;
        Ok(())
    }
}

impl Drop for Pty {
    fn drop(&mut self) {
        // Also cover cancellation of the session or its shutdown future.
        if self.child.id().is_some() {
            let _ = self.signal_group(Signal::KILL);
        }
    }
}

fn size(cols: u16, rows: u16) -> Winsize {
    Winsize {
        ws_col: cols,
        ws_row: rows,
        ws_xpixel: 0,
        ws_ypixel: 0,
    }
}

#[cfg(test)]
mod tests;
