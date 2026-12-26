//! Fixed, read-only commands on the device. Trial roots supply stdout files
//! and never fall back to the host. Callers mask raw output before disclosure.
use crate::cli::{read_cli, read_within};
pub(crate) use carrot_platform::transfer::MAX_TMUX_BYTES as MAX_CAPTURE_BYTES;
use carrot_platform::{
    ReadError,
    transfer::{Transfer, TransferError, read_tmux, save_tmux},
};
use carrot_protocol::{ErrorCode, ErrorCode::Unavailable, diagnostics::DiagnosticCommand};
use std::{path::PathBuf, process::Command, time::Duration};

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
                GitBranch => "git_branch.txt",
                GitLog => "git_log.txt",
                GitDiff => "git_diff.txt",
                Uptime => "uptime.txt",
                Disk => "disk.txt",
                Memory => "memory.txt",
            });
        };
        // Repository settings must not start hooks, helpers or signature checks.
        let git = |args: &[&str]| {
            let mut git = Command::new("/usr/bin/git");
            git.current_dir(checkout)
                .args(["--no-pager", "--no-optional-locks"])
                .args(["-c", "core.hooksPath=/dev/null"])
                .args(["-c", "core.fsmonitor=false"])
                .args(["-c", "protocol.allow=never"])
                .args(["-c", "log.showSignature=false"])
                .args(args);
            git
        };
        let mut cli = match command {
            GitStatus => git(&["status", "--short", "--branch"]),
            GitBranch => git(&["branch", "--list", "--verbose", "--no-color"]),
            GitLog => git(&[
                "log",
                "--oneline",
                "--decorate",
                "--no-color",
                "--max-count=30",
            ]),
            GitDiff => git(&[
                "diff",
                "HEAD",
                "--stat",
                "--no-color",
                "--no-ext-diff",
                "--no-textconv",
            ]),
            Uptime => Command::new("/usr/bin/uptime"),
            Disk => {
                let mut df = Command::new("/usr/bin/df");
                df.args(["-h", "/data"]);
                df
            }
            Memory => Command::new("/usr/bin/free"),
        };
        // Git checks every tracked file, slowly after boot when none is cached yet.
        let wait = match command {
            GitStatus | GitBranch | GitLog | GitDiff => 10,
            Uptime | Disk | Memory => 2,
        };
        read_within(&mut cli, MAX_CAPTURE_BYTES, Duration::from_secs(wait)).ok_or(Unavailable)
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
                (GitBranch, "git_branch.txt"),
                (GitLog, "git_log.txt"),
                (GitDiff, "git_diff.txt"),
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
    fn git_reads_never_run_repository_helpers() {
        use DiagnosticCommand::*;
        with_fixture(|capture| {
            let repo = capture.media.join("repo");
            let ran = capture.media.join("ran");
            let git = |args: &[&str]| {
                let output = Command::new("/usr/bin/git")
                    .arg("-C")
                    .arg(&repo)
                    .args(["-c", "user.name=test", "-c", "user.email=test@example.org"])
                    .args(args)
                    .output()
                    .unwrap();
                assert!(output.status.success(), "{args:?}");
            };
            fs::create_dir(&repo).unwrap();
            git(&["init", "--initial-branch=master"]);
            fs::write(repo.join("tracked"), "one\n").unwrap();
            git(&["add", "."]);
            git(&["commit", "-m", "First change"]);
            git(&["branch", "other"]);
            let helper = capture.media.join("helper");
            fs::write(&helper, format!("#!/bin/sh\ntouch {}\n", ran.display())).unwrap();
            fs::set_permissions(&helper, fs::Permissions::from_mode(0o755)).unwrap();
            let program = helper.to_str().unwrap();
            for name in [
                "core.fsmonitor",
                "core.pager",
                "diff.external",
                "gpg.program",
            ] {
                git(&["config", name, program]);
            }
            git(&["config", "log.showSignature", "true"]);
            fs::write(repo.join("tracked"), "two\n").unwrap();

            let _ = fs::remove_file(&ran);
            let device = Capture::device(repo, capture.media.clone());
            for (command, text) in [
                (GitStatus, "M tracked"),
                (GitBranch, "* master"),
                (GitLog, "First change"),
                (GitDiff, "tracked | 2"),
            ] {
                let output = device.console(command).unwrap();
                assert!(output.contains(text), "{output}");
            }
            assert!(!ran.exists());
        });
    }

    #[test]
    fn a_slow_git_read_still_answers() {
        with_fixture(|capture| {
            let repo = capture.media.join("repo");
            let git = |args: &[&str]| {
                let mut command = Command::new("/usr/bin/git");
                command.arg("-C").arg(&repo);
                command.args(["-c", "user.name=test", "-c", "user.email=test@example.org"]);
                assert!(command.args(args).status().unwrap().success(), "{args:?}");
            };
            fs::create_dir(&repo).unwrap();
            git(&["init", "--quiet"]);
            fs::write(repo.join("tracked"), "one\n").unwrap();
            fs::write(repo.join(".gitattributes"), "tracked filter=slow\n").unwrap();
            git(&["add", "."]);
            git(&["commit", "--quiet", "-m", "First change"]);
            // Stand in for a cold eMMC: reading the changed file takes three seconds.
            git(&["config", "filter.slow.clean", "sleep 3; cat"]);
            fs::write(repo.join("tracked"), "two\n").unwrap();
            let device = Capture::device(repo, capture.media.clone());
            let status = device.console(DiagnosticCommand::GitStatus).unwrap();
            assert!(status.contains("M tracked"), "{status}");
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
