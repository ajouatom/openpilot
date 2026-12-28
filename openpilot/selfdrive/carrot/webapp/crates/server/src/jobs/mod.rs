//! Synchronous job ledger for trusted server adapters. A worker should start only
//! when `Submitted::created` is true. Run disk-backed operations off the async loop.
use std::{
    fmt::Write,
    path::Path,
    sync::{Arc, Mutex, MutexGuard},
    time::{SystemTime, UNIX_EPOCH},
};

use carrot_protocol::{
    jobs::{GitJobDetail, Job, JobKind, JobNotice, JobSnapshot, JobStatus},
    update::{GitAction, GitOutcome, GitRecord},
};
use serde::{Deserialize, Serialize};
use tokio::sync::broadcast;

#[cfg(unix)]
mod storage;
#[cfg(test)]
mod tests;

const MAX_ACTIVE: usize = 8;
const MAX_FINISHED: usize = 20;
const MAX_RETIRED: usize = 64;
const UPDATE_CAPACITY: usize = 16;

#[derive(Clone, Debug)]
pub(crate) struct JobUpdate {
    pub cursor: u64,
    pub payload: Arc<JobSnapshot>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JobError {
    NotFound,
    NotCancelable,
    InvalidTransition,
    Conflict,
    Capacity,
    Unavailable,
}

/// The adapter supplies a unique operation key, stable across retries and
/// restarts. A deliberate new attempt must use a new key.
#[derive(Clone, Copy)]
pub struct Submission {
    pub request_id: u64,
    pub key: u64,
    pub kind: JobKind,
    pub total: u32,
    pub cancelable: bool,
}

#[derive(Debug, PartialEq, Eq)]
pub struct Submitted {
    pub job: Job,
    pub created: bool,
}

#[derive(Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Entry {
    key: u64,
    initially_cancelable: bool,
    // Absent on legacy rows. Neither value is part of the public Job.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    identity: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    receipt: Option<String>,
    job: Job,
}

/// The receipt written by update/submission.rs. Older ones lack the last three fields.
pub(crate) type GitReceipt<'a> = (GitOutcome, GitRecord, GitAction, &'a str, &'a str);

/// A receipt also ends with the number of the saved copy, if there is one.
pub(crate) fn parse_receipt(value: &str) -> Option<(GitReceipt<'_>, Option<u32>)> {
    if let Ok(receipt) = serde_json::from_str(value) {
        return Some((receipt, None));
    }
    let (outcome, record, action, head, target, kept) = serde_json::from_str(value).ok()?;
    Some(((outcome, record, action, head, target), Some(kept)))
}

pub(crate) fn kept_ref(number: u32) -> String {
    format!("refs/carrot/kept/{number}")
}

fn git_detail(receipt: &str) -> Option<GitJobDetail> {
    let ((outcome, _, action, head, target), kept) = parse_receipt(receipt)?;
    let commit = |id: &str| {
        (!id.is_empty() && id.bytes().all(|b| b.is_ascii_hexdigit())).then(|| id.to_owned())
    };
    Some(GitJobDetail {
        action,
        outcome,
        head: commit(head)?,
        target: commit(target)?,
        kept: kept.map(kept_ref),
    })
}

impl Entry {
    fn new(input: Submission, identity: Option<String>) -> Result<Self, JobError> {
        let now = now_ms()?;
        let mut bytes = [0; 16];
        getrandom::fill(&mut bytes).map_err(|_| JobError::Unavailable)?;
        let job = Job {
            job_id: format!("job-{:032x}", u128::from_be_bytes(bytes)),
            request_id: input.request_id.to_string(),
            kind: input.kind,
            notice: None,
            git: None,
            status: if identity.is_some() {
                JobStatus::Queued
            } else {
                JobStatus::Running
            },
            cancelable: input.cancelable
                && (identity.is_none() || input.kind == JobKind::LogUpload),
            total: input.total,
            succeeded: 0,
            failed: 0,
            created_at_ms: now,
            updated_at_ms: now,
        };
        Ok(Entry {
            key: input.key,
            initially_cancelable: input.cancelable,
            identity,
            receipt: None,
            job,
        })
    }

    // Keep the v1 disk schema. Only expose a known receipt, never raw worker
    // data or the operation identity.
    fn public_job(&self) -> Job {
        let mut job = self.job.clone();
        if job.kind == JobKind::GitUpdate && !job.status.is_active() {
            job.git = self.receipt.as_deref().and_then(git_detail);
        }
        if job.kind == JobKind::Diagnostics && job.status == JobStatus::Succeeded {
            job.notice = self
                .receipt
                .as_deref()
                .and_then(|s| serde_json::from_str(s).ok());
        }
        job
    }

    fn bound_single(&self) -> bool {
        self.identity.is_some() && self.job.total == 1 && !self.initially_cancelable
    }

    fn valid_receipt(&self) -> bool {
        self.receipt.as_ref().is_none_or(|value| {
            self.bound_single()
                && !self.job.status.is_active()
                && (1..=64).contains(&value.len())
                && value.bytes().all(|b| b.is_ascii_graphic())
        })
    }
}

#[derive(Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct History {
    entries: Vec<Entry>,
    // Keep only recent operation keys after deletion or automatic eviction.
    retired: Vec<u64>,
}

impl History {
    fn entry(&self, id: &str) -> Result<&Entry, JobError> {
        self.entries
            .iter()
            .find(|e| e.job.job_id == id)
            .ok_or(JobError::NotFound)
    }

    fn snapshot(&self) -> JobSnapshot {
        JobSnapshot {
            jobs: self.entries.iter().map(Entry::public_job).collect(),
        }
    }

    fn active_count(&self) -> usize {
        self.entries
            .iter()
            .filter(|e| e.job.status.is_active())
            .count()
    }

    #[cfg(unix)]
    fn queued_count(&self) -> usize {
        self.entries
            .iter()
            .filter(|e| e.job.status == JobStatus::Queued)
            .count()
    }

    /// Nobody owns these jobs any more. Their side effects are unknown.
    #[cfg(unix)]
    fn interrupt_active(&mut self) -> Result<(), JobError> {
        let now = now_ms()?;
        // Recovery is a single update. Preserve previous order within it.
        self.entries.sort_by_key(|e| !e.job.status.is_active());
        for entry in &mut self.entries {
            let job = &mut entry.job;
            if job.status.is_active() {
                job.status = JobStatus::Interrupted;
                job.cancelable = false;
                job.updated_at_ms = now.max(job.updated_at_ms);
            }
        }
        self.prune(MAX_FINISHED);
        Ok(())
    }

    fn prune(&mut self, keep: usize) {
        let mut finished = 0;
        let batch = self.retired.len();
        self.entries.retain(|entry| {
            if entry.job.status.is_active() {
                return true;
            }
            finished += 1;
            if finished <= keep {
                return true;
            }
            self.retired.push(entry.key);
            false
        });
        // Entries are newest first, but the oldest retired key expires first.
        self.retired[batch..].reverse();
        self.retired
            .drain(..self.retired.len().saturating_sub(MAX_RETIRED));
    }
}

struct State {
    history: History,
    cursor: u64,
    updates: broadcast::Sender<JobUpdate>,
    needs_reopen: bool,
    #[cfg(unix)]
    disk: Option<storage::Directory>,
}

impl Default for State {
    fn default() -> Self {
        Self {
            history: History::default(),
            cursor: 0,
            updates: broadcast::Sender::new(UPDATE_CAPACITY),
            needs_reopen: false,
            #[cfg(unix)]
            disk: None,
        }
    }
}

impl State {
    #[cfg(unix)]
    fn invalidate(&mut self) {
        self.needs_reopen = true;
        // Disconnect existing subscribers so they cannot keep showing stale work.
        self.updates = broadcast::Sender::new(UPDATE_CAPACITY);
    }

    /// Storage may have been full only for a moment. Recover from what is really
    /// on disk, like a restart does, and trust it only after a new durable write.
    #[cfg(unix)]
    fn reopen(&mut self) -> Result<(), JobError> {
        let disk = self.disk.as_ref().ok_or(JobError::Unavailable)?;
        let mut history = disk.history().map_err(|_| JobError::Unavailable)?;
        history.interrupt_active()?;
        let cursor = self.cursor.checked_add(1).ok_or(JobError::Unavailable)?;
        self.replace(history)?;
        self.cursor = cursor;
        self.needs_reopen = false;
        Ok(())
    }

    #[cfg(not(unix))]
    fn reopen(&mut self) -> Result<(), JobError> {
        Err(JobError::Unavailable)
    }

    fn update(&self) -> JobUpdate {
        JobUpdate {
            cursor: self.cursor,
            payload: Arc::new(self.history.snapshot()),
        }
    }

    fn replace(&mut self, next: History) -> Result<(), JobError> {
        #[cfg(unix)]
        if let Some(disk) = &self.disk {
            if disk.replace(&next).is_err() {
                // A worker has stopped. Its last published active state is now stale.
                if next.active_count() < self.history.active_count()
                    || next.queued_count() < self.history.queued_count()
                {
                    self.invalidate();
                }
                return Err(JobError::Unavailable);
            }
            // The rename is visible, but durability is uncertain. Never
            // acknowledge or overwrite it using the previous snapshot.
            if disk.sync().is_err() {
                self.invalidate();
                return Err(JobError::Unavailable);
            }
        }
        self.history = next;
        Ok(())
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum StorageMode {
    Snapshot,
    Memory,
    Durable,
}

#[derive(Clone)]
pub struct JobStore {
    state: Arc<Mutex<State>>,
    mode: StorageMode,
}

fn now_ms() -> Result<u64, JobError> {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|_| JobError::Unavailable)?
        .as_millis()
        .try_into()
        .map_err(|_| JobError::Unavailable)
}

fn completed_status(succeeded: u32, failed: u32) -> JobStatus {
    match (succeeded, failed) {
        (_, 0) => JobStatus::Succeeded,
        (0, _) => JobStatus::Failed,
        _ => JobStatus::PartialFailure,
    }
}

impl JobStore {
    pub fn memory() -> Self {
        Self {
            state: Arc::default(),
            mode: StorageMode::Memory,
        }
    }

    pub(crate) fn writable(&self) -> bool {
        self.mode != StorageMode::Snapshot
    }

    pub(crate) fn durable(&self) -> bool {
        // Capability checks must not block the async runtime on a disk flush.
        self.mode == StorageMode::Durable
    }

    /// A missing or damaged ledger must not prevent offline web recovery.
    #[cfg(unix)]
    pub fn empty_snapshot() -> Self {
        Self {
            state: Arc::default(),
            mode: StorageMode::Snapshot,
        }
    }

    /// Capture the committed ledger once. Leave active jobs untouched and
    /// retain no writer lock or directory handle.
    #[cfg(unix)]
    pub fn read_only(dir: &Path) -> Result<Self, JobError> {
        let history = storage::Directory::snapshot(dir).map_err(|_| JobError::Unavailable)?;
        Ok(Self {
            state: Arc::new(Mutex::new(State {
                history,
                ..State::default()
            })),
            mode: StorageMode::Snapshot,
        })
    }

    /// The caller supplies an existing, dedicated directory. Reopening an
    /// abandoned job does not imply that its side effects failed or succeeded.
    #[cfg(unix)]
    pub fn open(dir: &Path) -> Result<Self, JobError> {
        let (disk, mut history) =
            storage::Directory::load(dir).map_err(|_| JobError::Unavailable)?;
        let mut state = State {
            disk: Some(disk),
            ..State::default()
        };
        // Recovery is part of the initial snapshot at cursor zero.
        if history.active_count() > 0 {
            history.interrupt_active()?;
            // A full disk must not keep the web from starting. The older file
            // recovers to the same result until the next write succeeds.
            if state.replace(history.clone()).is_err() {
                state.history = history;
            }
        } else {
            state.history = history;
        }
        Ok(Self {
            state: Arc::new(Mutex::new(state)),
            mode: StorageMode::Durable,
        })
    }

    #[cfg(not(unix))]
    pub fn open(_dir: &Path) -> Result<Self, JobError> {
        Err(JobError::Unavailable)
    }

    fn lock(&self) -> Result<MutexGuard<'_, State>, JobError> {
        let mut state = self.state.lock().map_err(|_| JobError::Unavailable)?;
        if state.needs_reopen {
            state.reopen()?;
        }
        Ok(state)
    }

    // Serialize duplicate detection, transitions and persistence. Never publish
    // a candidate that failed validation or could not replace the state file.
    fn change<T>(
        &self,
        apply: impl FnOnce(&mut History) -> Result<T, JobError>,
    ) -> Result<T, JobError> {
        if !self.writable() {
            return Err(JobError::Unavailable);
        }
        let mut state = self.lock()?;
        let mut next = state.history.clone();
        let result = apply(&mut next)?;
        if next != state.history {
            let cursor = state.cursor.checked_add(1).ok_or(JobError::Unavailable)?;
            state.replace(next)?;
            state.cursor = cursor;
            if state.updates.receiver_count() > 0 {
                // A listener may disconnect while we build the snapshot.
                let _ = state.updates.send(state.update());
            }
        }
        Ok(result)
    }

    pub fn snapshot(&self) -> Result<JobSnapshot, JobError> {
        Ok(self.lock()?.history.snapshot())
    }

    /// Join under the commit lock so there is no gap after the snapshot.
    /// On Lagged, discard the old receiver and subscribe again.
    pub(crate) fn subscribe(
        &self,
    ) -> Result<(JobUpdate, broadcast::Receiver<JobUpdate>), JobError> {
        let state = self.lock()?;
        Ok((state.update(), state.updates.subscribe()))
    }

    pub fn get(&self, id: &str) -> Result<Job, JobError> {
        Ok(self.lock()?.history.entry(id)?.public_job())
    }

    pub(crate) fn receipt(&self, id: &str) -> Result<Option<String>, JobError> {
        Ok(self.lock()?.history.entry(id)?.receipt.clone())
    }

    /// A notice reports a completed browser action. It never enters a worker
    /// queue, uses an active slot or publishes a fictitious running state.
    pub(crate) fn notice(&self, request_id: u64, notice: JobNotice) -> Result<Job, JobError> {
        use sha2::{Digest, Sha256};
        let receipt = serde_json::to_string(&notice).map_err(|_| JobError::InvalidTransition)?;
        let input = Submission {
            request_id,
            key: getrandom::u64().map_err(|_| JobError::Unavailable)?,
            kind: JobKind::Diagnostics,
            total: 1,
            cancelable: false,
        };
        let mut entry = Entry::new(input, Some(format!("{:x}", Sha256::digest(&receipt))))?;
        entry.job.status = JobStatus::Succeeded;
        entry.job.succeeded = 1;
        entry.receipt = Some(receipt);
        if !entry.valid_receipt() {
            return Err(JobError::InvalidTransition);
        }
        self.change(move |history| {
            if history.entries.iter().any(|e| e.key == input.key)
                || history.retired.contains(&input.key)
            {
                return Err(JobError::Conflict);
            }
            let job = entry.public_job();
            history.entries.insert(0, entry);
            history.prune(MAX_FINISHED);
            Ok(job)
        })
    }

    pub fn submit(&self, input: Submission) -> Result<Submitted, JobError> {
        self.submit_inner(input, None)
    }

    pub(crate) fn submit_bound(
        &self,
        input: Submission,
        identity: [u8; 32],
    ) -> Result<Submitted, JobError> {
        let mut digest = String::with_capacity(64);
        for byte in identity {
            write!(&mut digest, "{byte:02x}").expect("writing to a String cannot fail");
        }
        self.submit_inner(input, Some(digest))
    }

    fn submit_inner(
        &self,
        input: Submission,
        identity: Option<String>,
    ) -> Result<Submitted, JobError> {
        self.change(|history| {
            if let Some(entry) = history.entries.iter().find(|e| e.key == input.key) {
                if entry.identity != identity
                    || entry.job.kind != input.kind
                    || entry.job.total != input.total
                    || entry.initially_cancelable != input.cancelable
                {
                    return Err(JobError::Conflict);
                }
                return Ok(Submitted {
                    job: entry.public_job(),
                    created: false,
                });
            }
            if history.retired.contains(&input.key) {
                return Err(JobError::Conflict);
            }
            if input.total == 0 {
                return Err(JobError::InvalidTransition);
            }
            if history.active_count() >= MAX_ACTIVE {
                return Err(JobError::Capacity);
            }
            let entry = Entry::new(input, identity)?;
            let job = entry.job.clone();
            history.entries.insert(0, entry);
            Ok(Submitted { job, created: true })
        })
    }

    fn update(
        &self,
        id: &str,
        apply: impl FnOnce(&mut Entry) -> Result<(), JobError>,
    ) -> Result<Job, JobError> {
        self.change(|history| {
            let pos = history
                .entries
                .iter()
                .position(|e| e.job.job_id == id)
                .ok_or(JobError::NotFound)?;
            let mut entry = history.entries[pos].clone();
            apply(&mut entry)?;
            if entry == history.entries[pos] {
                return Ok(entry.job);
            }
            entry.job.updated_at_ms = now_ms()?.max(entry.job.updated_at_ms);
            history.entries.remove(pos);
            history.entries.insert(0, entry);
            history.prune(MAX_FINISHED);
            Ok(history.entries[0].job.clone())
        })
    }

    pub(crate) fn start_bound(&self, id: &str) -> Result<Job, JobError> {
        self.update(id, |entry| {
            if entry.job.status != JobStatus::Queued {
                return Err(JobError::InvalidTransition);
            }
            entry.job.status = JobStatus::Running;
            entry.job.cancelable = entry.initially_cancelable;
            Ok(())
        })
    }

    pub(crate) fn interrupt(&self, id: &str) -> Result<Job, JobError> {
        self.update(id, |entry| {
            if !entry.job.status.is_active() {
                return Err(JobError::InvalidTransition);
            }
            entry.job.status = JobStatus::Interrupted;
            entry.job.cancelable = false;
            Ok(())
        })
    }

    pub fn progress(&self, id: &str, succeeded: u32, failed: u32) -> Result<Job, JobError> {
        self.record(id, succeeded, failed, false)
    }

    /// A real result may arrive while cancellation is still pending.
    pub fn finish(&self, id: &str, succeeded: u32, failed: u32) -> Result<Job, JobError> {
        self.record(id, succeeded, failed, true)
    }

    /// Record the adapter's result and the public counts in one commit.
    pub(crate) fn finish_bound(
        &self,
        id: &str,
        status: JobStatus,
        receipt: Option<String>,
    ) -> Result<Job, JobError> {
        self.update(id, |entry| {
            if !entry.bound_single() || entry.job.status != JobStatus::Running {
                return Err(JobError::InvalidTransition);
            }
            let job = &mut entry.job;
            let (succeeded, failed) = match status {
                JobStatus::Succeeded => (1, 0),
                JobStatus::Failed => (0, 1),
                JobStatus::Interrupted => (0, 0),
                _ => return Err(JobError::InvalidTransition),
            };
            if succeeded < job.succeeded || failed < job.failed {
                return Err(JobError::InvalidTransition);
            }
            job.succeeded = succeeded;
            job.failed = failed;
            job.status = status;
            entry.receipt = receipt;
            if !entry.valid_receipt() {
                return Err(JobError::InvalidTransition);
            }
            Ok(())
        })
    }

    fn record(&self, id: &str, succeeded: u32, failed: u32, finish: bool) -> Result<Job, JobError> {
        self.update(id, |entry| {
            let job = &mut entry.job;
            let completed = succeeded
                .checked_add(failed)
                .ok_or(JobError::InvalidTransition)?;
            if job.status == JobStatus::Queued
                || !job.status.is_active()
                || succeeded < job.succeeded
                || failed < job.failed
                || completed > job.total
                || (finish && completed != job.total)
            {
                return Err(JobError::InvalidTransition);
            }
            job.succeeded = succeeded;
            job.failed = failed;
            if finish {
                job.status = completed_status(succeeded, failed);
                job.cancelable = false;
            }
            Ok(())
        })
    }

    pub fn request_cancel(&self, id: &str) -> Result<Job, JobError> {
        self.update(id, |entry| {
            let job = &mut entry.job;
            if job.status == JobStatus::CancelRequested {
                return Ok(());
            }
            if !job.cancelable {
                return Err(JobError::NotCancelable);
            }
            // Before start_bound no worker owns the job. Cancel atomically with
            // respect to admission, without waiting behind a long transfer.
            job.status = if job.status == JobStatus::Queued {
                JobStatus::Canceled
            } else {
                JobStatus::CancelRequested
            };
            job.cancelable = false;
            Ok(())
        })
    }

    pub fn confirm_cancel(&self, id: &str) -> Result<Job, JobError> {
        self.answer_cancel(id, JobStatus::Canceled)
    }

    pub fn refuse_cancel(&self, id: &str) -> Result<Job, JobError> {
        self.answer_cancel(id, JobStatus::CancelRefused)
    }

    fn answer_cancel(&self, id: &str, status: JobStatus) -> Result<Job, JobError> {
        self.update(id, |entry| {
            let job = &mut entry.job;
            if job.status != JobStatus::CancelRequested {
                return Err(JobError::InvalidTransition);
            }
            job.status = status;
            Ok(())
        })
    }

    pub fn clear_finished(&self) -> Result<usize, JobError> {
        self.change(|history| {
            let before = history.entries.len();
            history.prune(0);
            Ok(before - history.entries.len())
        })
    }
}
