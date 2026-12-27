//! Serialize with the launcher and native updater. The lock is never removed or
//! explicitly unlocked: a surviving Git child retains its copy until it exits.
//!
//! Every move of the checkout is recorded first. After a power cut, either
//! scripts/finish_update.sh or the next writer here finishes the same record.
use super::{Git, recover::recover, snapshot::position};
use carrot_protocol::update::GitOutcome;
use rustix::fs::{Mode, OFlags, open, syncfs};
use std::{
    ffi::OsStr,
    fs::{self, File},
    io::Write,
    path::{Path, PathBuf},
    time::Duration,
};

pub(super) type Checked<T> = Result<T, GitOutcome>;

pub(super) struct Checkout<'a> {
    pub git: Git<'a>,
    pub lock: File,
}

pub(super) fn checkout_lock(lock_path: &Path, wait: Duration) -> Checked<File> {
    let fd = open(
        lock_path,
        OFlags::CREATE | OFlags::RDWR | OFlags::CLOEXEC | OFlags::NOFOLLOW | OFlags::NONBLOCK,
        Mode::from_raw_mode(0o600),
    )
    .map_err(|_| GitOutcome::Unknown)?;
    let lock = File::from(fd);
    if !lock.metadata().is_ok_and(|m| m.is_file()) {
        return Err(GitOutcome::Unknown);
    }
    carrot_platform::lock_exclusive(&lock, wait).map_err(|e| {
        if e == rustix::io::Errno::WOULDBLOCK {
            GitOutcome::Busy
        } else {
            GitOutcome::Unknown
        }
    })?;
    Ok(lock)
}

/// One move of the checkout. The file format is shared with the launcher.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Record {
    pub from: String,
    /// Absent when HEAD is detached, like `branch`.
    pub from_branch: Option<String>,
    pub branch: Option<String>,
    /// The previous tip of `branch`. Absent when it is new.
    pub old: Option<String>,
    pub target: String,
}

/// Large files that Git only holds as pointers. The device build unpacks them,
/// so without git-lfs they always differ. They are never the user's work, and
/// rust/tools/device_build.sh puts them back after a move.
pub(super) const TRACKED: [&str; 4] = [
    "--",
    ".",
    ":(exclude)*.onnx",
    ":(exclude)openpilot/selfdrive/carrot/web/assets/alert_*.svg",
];

const RECORD: &str = "carrot-update";
const RECORD_KEYS: [&str; 6] = [RECORD, "from", "from-branch", "branch", "old", "target"];

/// These start the next boot and its repair. Put them on disk before the rest.
const STARTERS: [&str; 4] = [
    "launch_openpilot.sh",
    "launch_env.sh",
    "launch_chffrplus.sh",
    "scripts/finish_update.sh",
];

fn hash(value: &str) -> bool {
    matches!(value.len(), 40 | 64) && value.bytes().all(|b| b.is_ascii_hexdigit())
}

impl Record {
    fn text(&self) -> String {
        let or = |value: &Option<String>| value.clone().unwrap_or_else(|| "-".into());
        let values = [
            "1".to_owned(),
            self.from.clone(),
            or(&self.from_branch),
            or(&self.branch),
            or(&self.old),
            self.target.clone(),
        ];
        RECORD_KEYS
            .iter()
            .zip(values)
            .map(|(key, value)| format!("{key} {value}\n"))
            .collect()
    }

    fn parse(text: &str) -> Option<Self> {
        let mut lines = text.lines();
        let mut next = |key: &str| {
            let value = lines.next()?.strip_prefix(key)?.strip_prefix(' ')?;
            Some((value != "-").then(|| value.to_owned()))
        };
        let version = next(RECORD_KEYS[0])??;
        let record = Self {
            from: next("from")??,
            from_branch: next("from-branch")?,
            branch: next("branch")?,
            old: next("old")?,
            target: next("target")??,
        };
        (version == "1"
            && hash(&record.from)
            && hash(&record.target)
            && record.old.as_deref().is_none_or(hash))
        .then_some(record)
    }
}

pub(super) fn valid_branch(git: &Git<'_>, name: &str) -> bool {
    name != "@"
        && !name.contains("@{")
        && git.local(&["check-ref-format", "--branch", name]).is_ok()
}

impl<'a> Checkout<'a> {
    /// Take the shared lock and repair what an interruption left behind.
    pub fn open(git: Git<'a>, lock_path: &Path) -> Checked<Self> {
        let checkout = Self {
            git,
            lock: checkout_lock(lock_path, Duration::from_millis(500))?,
        };
        if !checkout.dir().is_dir() {
            return Err(GitOutcome::Unknown);
        }
        recover(&checkout, Duration::from_secs(5))?;
        Ok(checkout)
    }

    pub fn dir(&self) -> PathBuf {
        self.git.root.join(".git")
    }

    pub fn run(&self, args: &[&str]) -> Checked<String> {
        Ok(self.git.locked(args, &self.lock)?)
    }

    pub fn bytes(&self, args: &[&OsStr]) -> Checked<Vec<u8>> {
        Ok(self.git.bytes(args, &self.lock)?)
    }

    pub fn is_commit(&self, name: &str) -> bool {
        self.run(&["cat-file", "-e", &format!("{name}^{{commit}}")])
            .is_ok()
    }

    /// Changed tracked files, including a changed file mode.
    pub fn changed(&self) -> Checked<bool> {
        let args = [
            "status",
            "--porcelain=v1",
            "-z",
            "--untracked-files=no",
            "--ignore-submodules=none",
            "--no-renames",
        ];
        let args: Vec<_> = args.iter().chain(&TRACKED).map(OsStr::new).collect();
        Ok(!self.bytes(&args)?.is_empty())
    }

    fn sync(&self) -> Checked<()> {
        let root = File::open(self.git.root).map_err(|_| GitOutcome::Failed)?;
        syncfs(root).map_err(|error| super::command::Fault::from(std::io::Error::from(error)))?;
        Ok(())
    }

    fn forget(&self) -> Checked<()> {
        fs::remove_file(self.dir().join(RECORD))
            .and_then(|()| File::open(self.dir())?.sync_all())
            .map_err(|_| GitOutcome::Failed)
    }

    /// Move the checkout, or leave it where it was.
    pub fn advance(&self, record: &Record) -> Checked<()> {
        let staged = self.dir().join("carrot-update.new");
        let write = || {
            let mut file = File::create(&staged)?;
            file.write_all(record.text().as_bytes())?;
            file.sync_all()?;
            fs::rename(&staged, self.dir().join(RECORD))?;
            File::open(self.dir())?.sync_all()
        };
        write().map_err(super::command::Fault::from)?;
        let moved = self.settle(record.branch.as_deref(), &record.target);
        if moved.is_ok() || self.back(record).is_ok() {
            self.forget()?;
        }
        moved
    }

    /// Finish a move that a power cut or a killed server interrupted.
    pub fn finish(&self) -> Checked<()> {
        let path = self.dir().join(RECORD);
        if !path.symlink_metadata().is_ok_and(|m| m.is_file()) {
            return Ok(());
        }
        // The record is complete before the first file changes.
        let text = fs::read(path).map_err(|_| GitOutcome::Failed)?;
        let record = Record::parse(&String::from_utf8_lossy(&text)).filter(|record| {
            [&record.from_branch, &record.branch]
                .into_iter()
                .flatten()
                .all(|name| valid_branch(&self.git, name))
        });
        let Some(record) = record else {
            return self.forget();
        };
        // Someone used Git by hand after the interruption.
        if let Ok(head) = self.run(&["rev-parse", "--quiet", "--verify", "HEAD"])
            && head.trim_end() != record.from
            && head.trim_end() != record.target
        {
            return self.forget();
        }
        // Files that the target removed only disappear if the index lists them.
        self.readable_index(&record.from)?;
        if !self.is_commit(&record.target)
            || self
                .settle(record.branch.as_deref(), &record.target)
                .is_err()
        {
            self.back(&record)?;
        }
        self.forget()
    }

    /// Replace an index that Git cannot read. Real edits still show afterwards.
    pub fn readable_index(&self, commit: &str) -> Checked<()> {
        let index = self.dir().join("index");
        if index.exists() && self.run(&["ls-files", "--", ".git"]).is_ok() {
            return Ok(());
        }
        if index.exists() {
            fs::remove_file(index).map_err(|_| GitOutcome::Failed)?;
        }
        // Without this tree the next move fills the index.
        let _ = self.run(&["read-tree", commit]);
        Ok(())
    }

    fn back(&self, record: &Record) -> Checked<()> {
        // List the files that the target added, so that the reset removes them.
        let _ = self.run(&["read-tree", &record.target]);
        self.settle(record.from_branch.as_deref(), &record.from)?;
        if let Some(branch) = &record.branch
            && record.branch != record.from_branch
        {
            let reference = format!("refs/heads/{branch}");
            match &record.old {
                Some(old) => self.run(&["update-ref", &reference, old])?,
                None => self.run(&["update-ref", "-d", &reference])?,
            };
        }
        Ok(())
    }

    fn settle(&self, branch: Option<&str>, commit: &str) -> Checked<()> {
        match branch {
            None => {
                self.run(&["update-ref", "--no-deref", "HEAD", commit])?;
            }
            Some(branch) => {
                let reference = format!("refs/heads/{branch}");
                // A new branch file can be empty after a power cut.
                let file = self.dir().join(&reference);
                if file.symlink_metadata().is_ok_and(|m| m.len() == 0) {
                    fs::remove_file(file).map_err(|_| GitOutcome::Failed)?;
                }
                self.run(&["update-ref", &reference, commit])?;
                self.run(&["symbolic-ref", "HEAD", &reference])?;
            }
        }
        for file in STARTERS {
            // Only those that this version has.
            let _ = self.run(&["checkout", "--quiet", commit, "--", file]);
        }
        self.sync()?;
        self.run(&[
            "-c",
            "submodule.recurse=false",
            "reset",
            "--quiet",
            "--hard",
            commit,
        ])?;
        self.sync()?;
        let now = position(self.git.root).map_err(|()| GitOutcome::Failed)?;
        if now.head != commit
            || now.attached != branch.is_some()
            || (now.attached && now.branch.as_deref() != branch)
            || self.changed()?
        {
            return Err(GitOutcome::Failed);
        }
        Ok(())
    }
}
