use std::{
    collections::HashSet,
    fs::File,
    io::{self, Read, Write},
    path::Path,
};

use rustix::{
    fs::{AtFlags, FlockOperation, Mode, OFlags, flock, open, openat, renameat, unlinkat},
    io::Errno,
};

use serde::Deserialize;

use super::{History, JobStatus, MAX_ACTIVE, MAX_FINISHED, MAX_RETIRED, completed_status};

const STATE: &str = "jobs-v1.json";
const TEMP: &str = ".jobs-v1.tmp";
const LIMIT: u64 = 32 * 1024;
const READ: OFlags = OFlags::RDONLY
    .union(OFlags::CLOEXEC)
    .union(OFlags::NOFOLLOW)
    .union(OFlags::NONBLOCK);

/// Pin the dedicated state directory and exclude concurrent recovery by another
/// server. No file names are taken from jobs or from the network.
pub(super) struct Directory(File);

impl Drop for Directory {
    fn drop(&mut self) {
        // A concurrent fork can keep the open file description alive until exec.
        // Release the ledger as soon as the last writer is gone.
        let _ = flock(&self.0, FlockOperation::Unlock);
    }
}

impl Directory {
    fn pin(root: &Path) -> io::Result<File> {
        Ok(File::from(open(
            root,
            READ | OFlags::DIRECTORY,
            Mode::empty(),
        )?))
    }

    pub(super) fn load(root: &Path) -> io::Result<(Self, History)> {
        let dir = Self::pin(root)?;
        flock(&dir, FlockOperation::NonBlockingLockExclusive)?;
        let writer = Self(dir);
        let history = Self::read(&writer.0)?;
        Ok((writer, history))
    }

    pub(super) fn history(&self) -> io::Result<History> {
        Self::read(&self.0)
    }

    pub(super) fn snapshot(root: &Path) -> io::Result<History> {
        // Writers publish by rename. The open file pins one committed version.
        Self::read(&Self::pin(root)?)
    }

    fn read(dir: &File) -> io::Result<History> {
        let file = match openat(dir, STATE, READ | OFlags::NOCTTY, Mode::empty()) {
            Ok(fd) => File::from(fd),
            Err(Errno::NOENT) => return Ok(History::default()),
            Err(error) => return Err(error.into()),
        };
        let meta = file.metadata()?;
        if !meta.is_file() || meta.len() > LIMIT {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let mut bytes = Vec::new();
        file.take(LIMIT + 1).read_to_end(&mut bytes)?;
        if bytes.len() as u64 > LIMIT {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let history = serde_json::from_slice::<Stored>(&bytes)?.known()?;
        if !valid(&history) {
            return Err(io::ErrorKind::InvalidData.into());
        }
        Ok(history)
    }

    pub(super) fn replace(&self, history: &History) -> io::Result<()> {
        let bytes = serde_json::to_vec(history)?;
        if bytes.len() as u64 > LIMIT {
            return Err(io::ErrorKind::InvalidData.into());
        }
        // A crash before rename can leave a private staging file. Never follow
        // it, and never promote it in preference to the committed snapshot.
        match unlinkat(&self.0, TEMP, AtFlags::empty()) {
            Ok(()) | Err(Errno::NOENT) => {}
            Err(error) => return Err(error.into()),
        }
        let flags = OFlags::WRONLY | OFlags::CREATE | OFlags::EXCL | OFlags::CLOEXEC;
        let mut file = File::from(openat(&self.0, TEMP, flags, Mode::RUSR | Mode::WUSR)?);
        file.write_all(&bytes)?;
        file.sync_all()?;
        renameat(&self.0, TEMP, &self.0, STATE)?;
        Ok(())
    }

    pub(super) fn sync(&self) -> io::Result<()> {
        self.0.sync_all()
    }
}

#[test]
fn reopening_after_drop_does_not_wait_for_a_child_to_exec() {
    let path = std::env::temp_dir().join(format!("cw-jobs-lock-{}", getrandom::u64().unwrap()));
    std::fs::create_dir(&path).unwrap();
    let (writer, _) = Directory::load(&path).unwrap();
    // A forked child shares the open file description until exec closes CLOEXEC fds.
    let inherited = writer.0.try_clone().unwrap();
    assert!(Directory::load(&path).is_err());
    drop(writer);
    let reopened = Directory::load(&path);
    drop(inherited);
    std::fs::remove_dir(&path).unwrap();
    reopened.unwrap();
}

/// A newer version may write rows that this one does not know.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Stored {
    entries: Vec<serde_json::Value>,
    retired: Vec<u64>,
}

impl Stored {
    /// Retire the key of an unknown row, so that nobody repeats its work.
    fn known(self) -> io::Result<History> {
        let mut retired = self.retired;
        let mut entries = Vec::new();
        for row in self.entries {
            let key = row.get("key").and_then(serde_json::Value::as_u64);
            match (serde_json::from_value(row), key) {
                (Ok(entry), _) => entries.push(entry),
                (Err(_), Some(key)) => retired.push(key),
                (Err(error), None) => return Err(error.into()),
            }
        }
        retired.drain(..retired.len().saturating_sub(MAX_RETIRED));
        Ok(History { entries, retired })
    }
}

fn lower_hex(value: &str, len: usize) -> bool {
    value.len() == len
        && value
            .bytes()
            .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
}

// Treat a corrupt snapshot as unavailable. Dropping an unknown row could
// wrongly allow an adapter to start a duplicate operation.
fn valid(history: &History) -> bool {
    let active = history.active_count();
    if active > MAX_ACTIVE
        || history.entries.len() - active > MAX_FINISHED
        || history.retired.len() > MAX_RETIRED
    {
        return false;
    }
    let mut keys = HashSet::new();
    let mut ids = HashSet::new();
    history.retired.iter().all(|key| keys.insert(*key))
        && history.entries.iter().all(|entry| {
            let job = &entry.job;
            let Some(count) = job.succeeded.checked_add(job.failed) else {
                return false;
            };
            let valid_id = job
                .job_id
                .strip_prefix("job-")
                .is_some_and(|id| lower_hex(id, 32));
            let valid_request = job
                .request_id
                .parse::<u64>()
                .is_ok_and(|id| id.to_string() == job.request_id);
            valid_id
                && job.notice.is_none()
                && job.git.is_none()
                && valid_request
                && entry
                    .identity
                    .as_deref()
                    .is_none_or(|digest| lower_hex(digest, 64))
                && entry.valid_receipt()
                && ids.insert(&job.job_id)
                && keys.insert(entry.key)
                && job.total > 0
                && count <= job.total
                && job.created_at_ms <= job.updated_at_ms
                // Older queued rows had no cancel affordance. They still need
                // to recover as interrupted after an upgrade.
                && if job.status == JobStatus::Queued {
                    !job.cancelable || (entry.initially_cancelable && job.kind == super::JobKind::LogUpload)
                } else {
                    job.cancelable == (entry.initially_cancelable && job.status == JobStatus::Running)
                }
                && match job.status {
                    JobStatus::Queued => entry.identity.is_some() && count == 0,
                    JobStatus::Running | JobStatus::Interrupted => true,
                    JobStatus::CancelRequested | JobStatus::CancelRefused | JobStatus::Canceled => {
                        entry.initially_cancelable
                    }
                    JobStatus::Succeeded | JobStatus::PartialFailure | JobStatus::Failed => {
                        count == job.total
                            && completed_status(job.succeeded, job.failed) == job.status
                    }
                }
        })
}
