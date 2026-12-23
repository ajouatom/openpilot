//! Fixed, read-only commands on the device. Trial roots supply stdout files
//! and never fall back to the host. Callers mask raw output before disclosure.
use crate::cli::read_cli;
pub(crate) use carrot_platform::transfer::MAX_TMUX_BYTES as MAX_CAPTURE_BYTES;
use carrot_platform::{
    ReadError,
    transfer::{Transfer, TransferError, read_tmux, save_tmux},
};
use carrot_protocol::{ErrorCode, ErrorCode::Unavailable, diagnostics::DiagnosticCommand};
use std::{path::PathBuf, process::Command};

pub struct Capture {
    checkout: Option<PathBuf>,
    media: PathBuf,
}

impl Capture {
    pub fn device(checkout: PathBuf, media: PathBuf) -> Self {
        Self {
            checkout: Some(checkout),
            media,
        }
    }

    pub fn trial(root: PathBuf) -> Self {
        Self {
            checkout: None,
            media: root,
        }
    }

    fn fixture(&self, name: &str) -> Result<String, ErrorCode> {
        let mut bytes = Vec::new();
        Transfer::open(&self.media, name, MAX_CAPTURE_BYTES as u64)
            .and_then(|file| file.copy_to(&mut bytes, |_| true))
            .map_err(|_| Unavailable)?;
        String::from_utf8(bytes).map_err(|_| Unavailable)
    }

    pub fn console(&self, command: DiagnosticCommand) -> Result<String, ErrorCode> {
        use DiagnosticCommand::*;
        let Some(checkout) = &self.checkout else {
            return self.fixture(match command {
                GitStatus => "git_status.txt",
                Uptime => "uptime.txt",
                Disk => "disk.txt",
                Memory => "memory.txt",
            });
        };
        let mut cli = match command {
            GitStatus => {
                let mut git = Command::new("/usr/bin/git");
                git.current_dir(checkout).args([
                    "--no-optional-locks",
                    "-c",
                    "core.hooksPath=/dev/null",
                    "-c",
                    "core.fsmonitor=false",
                    "-c",
                    "protocol.allow=never",
                    "status",
                    "--short",
                    "--branch",
                ]);
                git
            }
            Uptime => Command::new("/usr/bin/uptime"),
            Disk => {
                let mut df = Command::new("/usr/bin/df");
                df.args(["-h", "/data"]);
                df
            }
            Memory => Command::new("/usr/bin/free"),
        };
        read_cli(&mut cli, MAX_CAPTURE_BYTES).ok_or(Unavailable)
    }

    pub fn tmux(&self) -> Result<String, ErrorCode> {
        let text = if self.checkout.is_some() {
            read_cli(
                Command::new("/usr/bin/tmux").args(["capture-pane", "-pq", "-S-1000"]),
                MAX_CAPTURE_BYTES,
            )
            .ok_or(Unavailable)?
        } else {
            self.fixture("tmux.txt")?
        };
        if text.trim().is_empty() {
            return Err(Unavailable);
        }
        Ok(text)
    }

    pub fn save(&self, content: &[u8]) -> Result<(), ErrorCode> {
        save_tmux(&self.media, content).map_err(|_| Unavailable)
    }

    pub fn saved(&self) -> Result<String, ErrorCode> {
        read_tmux(&self.media).map_err(|error| match error {
            TransferError::Source(ReadError::MissingFile) => ErrorCode::NotFound,
            _ => Unavailable,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        fs,
        os::unix::fs::{PermissionsExt, symlink},
    };

    fn with_fixture(test: impl FnOnce(&Capture)) {
        let path = std::env::temp_dir().join(format!("capture-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&path).unwrap();
        test(&Capture::trial(path.clone()));
        fs::remove_dir_all(path).unwrap();
    }

    #[test]
    fn trial_reads_only_the_requested_bounded_fixture() {
        use DiagnosticCommand::*;
        with_fixture(|capture| {
            assert_eq!(capture.console(Uptime), Err(Unavailable));
            for (command, name) in [
                (GitStatus, "git_status.txt"),
                (Uptime, "uptime.txt"),
                (Disk, "disk.txt"),
                (Memory, "memory.txt"),
            ] {
                fs::write(capture.media.join(name), name).unwrap();
                assert_eq!(capture.console(command).unwrap(), name);
            }
            let pane = capture.media.join("tmux.txt");
            assert_eq!(capture.tmux(), Err(Unavailable));
            for bad in [vec![0xff], vec![b' '], vec![b'x'; MAX_CAPTURE_BYTES + 1]] {
                fs::write(&pane, bad).unwrap();
                assert_eq!(capture.tmux(), Err(Unavailable));
            }
            fs::write(&pane, vec![b'x'; MAX_CAPTURE_BYTES]).unwrap();
            assert_eq!(capture.tmux().unwrap().len(), MAX_CAPTURE_BYTES);
        });
    }

    #[test]
    fn saves_only_the_supplied_preview_and_replaces_atomically() {
        with_fixture(|capture| {
            let log = capture.media.join("tmux.log");
            let prior = capture.media.join("prior");
            fs::write(capture.media.join("tmux.txt"), "raw").unwrap();
            assert_eq!(capture.saved(), Err(ErrorCode::NotFound));
            capture.save(b"first").unwrap();
            fs::hard_link(&log, &prior).unwrap();
            assert_eq!(capture.saved(), Err(Unavailable));
            capture.save(b"masked").unwrap();
            assert_eq!(capture.saved().unwrap(), "masked");
            assert_eq!(fs::read(prior).unwrap(), b"first");
            assert_eq!(
                fs::metadata(&log).unwrap().permissions().mode() & 0o777,
                0o600
            );
            assert_eq!(
                capture.save(&vec![0; MAX_CAPTURE_BYTES + 1]),
                Err(Unavailable)
            );
            assert_eq!(fs::read(log).unwrap(), b"masked");
            assert_eq!(fs::read_dir(&capture.media).unwrap().count(), 3);
        });
    }

    #[test]
    fn symlinks_are_refused_on_read_and_publish() {
        with_fixture(|capture| {
            let other = capture.media.join("other");
            fs::write(&other, "untouched").unwrap();
            for name in ["tmux.txt", "tmux.log", "memory.txt"] {
                symlink(&other, capture.media.join(name)).unwrap();
            }
            assert_eq!(capture.tmux(), Err(Unavailable));
            assert_eq!(capture.console(DiagnosticCommand::Memory), Err(Unavailable));
            assert_eq!(capture.save(b"masked"), Err(Unavailable));
            assert_eq!(capture.saved(), Err(Unavailable));
            assert_eq!(fs::read(&other).unwrap(), b"untouched");
            assert!(capture.media.join("tmux.log").is_symlink());
        });
    }
}
