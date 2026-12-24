//! Bounded stdout and a wall-clock deadline for host-selected commands.
use rustix::fs::{OFlags, fcntl_setfl};
use std::{
    io::{ErrorKind, Read},
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};

pub(crate) fn read_cli(command: &mut Command, limit: usize) -> Option<String> {
    read_within(command, limit, Duration::from_secs(2))
}

pub(crate) fn read_within(command: &mut Command, limit: usize, wait: Duration) -> Option<String> {
    let deadline = Instant::now() + wait;
    let mut child = command
        .env_clear()
        .env("LC_ALL", "C.UTF-8")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .ok()?;
    // The CLI's own timeout is not a wall-clock deadline. Drain the pipe while polling so
    // even a full pipe or stalled D-Bus request cannot block a worker forever.
    let output = (|| {
        let stdout = child.stdout.take()?;
        fcntl_setfl(&stdout, OFlags::NONBLOCK).ok()?;
        let mut reader = stdout.take(limit as u64 + 1);
        let mut bytes = Vec::new();
        while Instant::now() < deadline {
            match reader.read_to_end(&mut bytes) {
                Ok(_) if bytes.len() > limit => return None,
                Ok(_) => {
                    if let Some(status) = child.try_wait().ok()? {
                        return status.success().then_some(bytes);
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => {}
                Err(_) => return None,
            }
            thread::sleep(Duration::from_millis(10));
        }
        None
    })();
    if output.is_none() {
        let _ = child.kill();
    }
    let _ = child.wait();
    String::from_utf8(output?).ok()
}
