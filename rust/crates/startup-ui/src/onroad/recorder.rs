//! Screen recording while the onroad library draws. A process that exists only
//! during a recording compresses the pictures it gets over a socket into
//! one-minute files, in the same folder and with the same names as before.
use super::{failure, library, log, Result};
use openpilot_logging::record::Level;
use rustix::net::{socketpair, AddressFamily, SocketFlags, SocketType};
use std::{
    io::Read,
    os::fd::{AsFd, AsRawFd, BorrowedFd},
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
};

const FOLDER: &str = "/data/media/0/videos";
pub const ARGUMENT: &str = "--screen-recorder";

pub(super) struct Recorder {
    library: PathBuf,
    device: u32,
    process: Option<Child>,
    /// Finishing their last file.
    closing: Vec<Child>,
    broken: bool,
}

fn ended(process: &mut Child) -> bool {
    match process.try_wait() {
        Ok(None) => false,
        Ok(Some(status)) => {
            let mut said = String::new();
            if let Some(stderr) = process.stderr.as_mut() {
                // Its last words only explain the status.
                let _ = stderr.read_to_string(&mut said);
            }
            log(
                Level::Info,
                format!("screen recorder: {status}: {}", said.trim()),
            );
            true
        }
        Err(error) => {
            log(Level::Warning, format!("screen recorder: {error}"));
            true
        }
    }
}

impl Recorder {
    pub fn new(library: &Path, device: u32) -> Self {
        Self {
            library: library.into(),
            device,
            process: None,
            closing: Vec::new(),
            broken: false,
        }
    }

    fn give_up(&mut self, reason: &str) {
        self.broken = true;
        log(Level::Error, format!("screen recorder: {reason}"));
    }

    fn spawn(&self, socket: BorrowedFd<'_>) -> Result<Child> {
        let error = |error: std::io::Error| failure(format!("cannot start: {error}"));
        // Only this end is for the new process.
        rustix::io::fcntl_setfd(socket, rustix::io::FdFlags::empty())
            .map_err(|code| error(code.into()))?;
        Command::new(std::env::current_exe().map_err(error)?)
            .arg(ARGUMENT)
            .arg(&self.library)
            .args([
                &self.device.to_string(),
                FOLDER,
                &socket.as_raw_fd().to_string(),
            ])
            .stdin(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(error)
    }

    /// `connect` hands one end to the renderer.
    pub fn start(&mut self, connect: impl Fn(Option<BorrowedFd<'_>>) -> Result<()>) {
        // One that ended by itself is not started again until it is turned off.
        if self.active(&connect) || self.broken {
            return;
        }
        let pair = socketpair(
            AddressFamily::UNIX,
            SocketType::SEQPACKET,
            SocketFlags::CLOEXEC,
            None,
        );
        let (near, far) = match pair {
            Ok(pair) => pair,
            Err(error) => return self.give_up(&format!("cannot start: {error}")),
        };
        match self.spawn(far.as_fd()) {
            Err(error) => self.give_up(&error.0),
            Ok(process) => match connect(Some(near.as_fd())) {
                Ok(()) => self.process = Some(process),
                Err(error) => {
                    // Ends by itself: its socket closes with `near`.
                    self.closing.push(process);
                    self.give_up(&error.0);
                }
            },
        }
    }

    pub fn stop(&mut self, connect: impl Fn(Option<BorrowedFd<'_>>) -> Result<()>) {
        self.broken = false;
        if let Some(process) = self.process.take() {
            if let Err(error) = connect(None) {
                log(Level::Warning, format!("screen recorder: {error}"));
            }
            self.closing.push(process);
        }
    }

    pub fn active(&mut self, connect: impl Fn(Option<BorrowedFd<'_>>) -> Result<()>) -> bool {
        self.closing.retain_mut(|process| !ended(process));
        if self.process.as_mut().is_some_and(ended) {
            self.process = None;
            if let Err(error) = connect(None) {
                log(Level::Warning, format!("screen recorder: {error}"));
            }
            self.give_up("ended by itself");
        }
        self.process.is_some()
    }
}

/// The recorder process: `ARGUMENT LIBRARY DEVICE FOLDER SOCKET`.
pub fn child(arguments: &[String]) -> std::result::Result<i32, crate::Error> {
    let [library, device, folder, socket] = arguments else {
        return Err(crate::Error::Contract("screen recorder arguments"));
    };
    let number = |text: &String| {
        text.parse::<i32>()
            .map_err(|_| crate::Error::Contract("screen recorder number"))
    };
    // Never take a core or time from what drives the car.
    rustix::process::setpriority_process(None, 19).map_err(std::io::Error::from)?;
    let mut little = rustix::thread::CpuSet::new();
    (0..4).for_each(|core| little.set(core));
    rustix::thread::sched_setaffinity(None, &little).map_err(std::io::Error::from)?;
    rustix::thread::set_name(c"screen-recorder").map_err(std::io::Error::from)?;
    let device = u32::try_from(number(device)?)
        .map_err(|_| crate::Error::Contract("screen recorder device"))?;
    let result = library::record_until_closed(Path::new(library), number(socket)?, device, folder)
        .map_err(|error| std::io::Error::other(error.to_string()))?;
    Ok(-result)
}
