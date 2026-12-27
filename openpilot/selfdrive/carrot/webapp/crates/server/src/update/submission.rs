//! One admission and completion path for the synchronous API, queued jobs and scheduler.
use super::{Updates, automatic::AutoPolicy, git, now};
use crate::jobs::{JobError, Submission, Submitted, kept_ref, parse_receipt};
use carrot_platform::StateFiles;
use carrot_protocol::{
    ErrorCode,
    jobs::{Job, JobKind, JobStatus},
    update::{GitAction, GitChange, GitOutcome, GitRecord, GitResult},
};
use sha2::{Digest, Sha256};
use tokio::sync::oneshot;

type Completion = oneshot::Sender<Result<GitResult, ErrorCode>>;

fn job_status(outcome: GitOutcome) -> JobStatus {
    match outcome {
        GitOutcome::Applied | GitOutcome::Unchanged => JobStatus::Succeeded,
        GitOutcome::Unknown => JobStatus::Interrupted,
        _ => JobStatus::Failed,
    }
}

// Older receipts only contain the outcome. Never infer a timestamp write
// from a past install or from git.json, which may reflect a later job.
fn decode_receipt(value: &str, action: GitAction) -> Option<(GitOutcome, GitRecord, Option<u32>)> {
    if let Ok(outcome) = serde_json::from_str(value) {
        let record = match (action, outcome) {
            // Older servers also used Unknown when a timestamp write failed.
            (GitAction::Install, GitOutcome::Applied | GitOutcome::Unknown) => GitRecord::Unknown,
            _ => GitRecord::NotRequired,
        };
        return Some((outcome, record, None));
    }
    if let Some((receipt, kept)) = parse_receipt(value) {
        return Some((receipt.0, receipt.1, kept));
    }
    let (outcome, record) = serde_json::from_str(value).ok()?;
    Some((outcome, record, None))
}

/// 63 of the 64 bytes a receipt may use, with the longest names. The number of
/// a saved copy takes the place of a few digits.
fn encode_receipt(result: &GitResult, request: &GitChange) -> serde_json::Result<String> {
    let kept = result
        .kept
        .as_deref()
        .and_then(|name| name.rsplit('/').next()?.parse::<u32>().ok());
    let digits = if kept.is_some() { 7 } else { 9 };
    let head = request.head.get(..digits).unwrap_or_default();
    let target = request.target.get(..digits).unwrap_or_default();
    let (outcome, record, action) = (result.outcome, result.install_record, request.action);
    match kept {
        Some(kept) => serde_json::to_string(&(outcome, record, action, head, target, kept)),
        None => serde_json::to_string(&(outcome, record, action, head, target)),
    }
}

/// Download the new version's compiled programs while the network is there. The
/// updater runs Git without hooks, so start the one rust/tools/device_build.sh
/// wrote. Without it the next start downloads or compiles as usual.
fn prefetch(root: &std::path::Path) {
    let hook = root.join(".git/hooks/post-merge");
    if !std::fs::read_to_string(&hook).is_ok_and(|text| text.contains("carrot-prebuilt-prefetch")) {
        return;
    }
    // It puts the download in the background and returns at once.
    match std::process::Command::new("sh")
        .arg(&hook)
        .current_dir(root)
        .stdin(std::process::Stdio::null())
        .status()
    {
        Ok(status) if status.success() => {}
        Ok(status) => eprintln!("prebuilt download: {status}"),
        Err(error) => eprintln!("prebuilt download: {error}"),
    }
}

impl Updates {
    pub(crate) fn accepts_jobs(&self) -> bool {
        self.writable() && self.jobs.durable()
    }

    /// Keep the completion response for clients that verify the checkout immediately.
    pub(crate) async fn change(&self, id: u64, request: GitChange) -> Result<GitResult, ErrorCode> {
        let (done, result) = oneshot::channel();
        self.enqueue(id, request, Some(done)).await?;
        result.await.map_err(|_| ErrorCode::Unavailable)?
    }

    pub(crate) async fn submit(&self, id: u64, request: GitChange) -> Result<Job, ErrorCode> {
        self.enqueue(id, request, None).await
    }

    /// Serialize admission only through FIFO registration, never through the network transfer.
    /// The worker belongs to the host even if either HTTP response is dropped.
    async fn enqueue(
        &self,
        id: u64,
        request: GitChange,
        completion: Option<Completion>,
    ) -> Result<Job, ErrorCode> {
        let admission = self.admission.clone().lock_owned().await;
        let service = self.clone();
        let (reply, receipt) = oneshot::channel();
        tokio::task::spawn_blocking(move || {
            let (submitted, repository) = match service.admit(id, &request) {
                Ok(value) if value.0.created || completion.is_some() => value,
                other => {
                    // A rejected or duplicate request has no worker. The receiver
                    // can immediately close the host and reopen the job ledger.
                    drop(service);
                    drop(admission);
                    let _ = reply.send(other.map(|(submitted, _)| submitted.job));
                    return;
                }
            };
            let job = submitted.job;
            let job_id = job.job_id.clone();
            tokio::spawn(async move {
                let queue = service.operation.clone();
                let work = service.run_owned(queue, move |updates| {
                    if submitted.created {
                        updates.execute(job_id, &request, repository, None)
                    } else {
                        // The first worker may have finished while this request waited.
                        let current = updates
                            .jobs
                            .get(&job_id)
                            .map_err(|_| ErrorCode::Unavailable)?;
                        Ok(updates.replay(current, &request))
                    }
                });
                // Poll the FIFO lock before letting another admission or reconciliation pass.
                let (result, ()) = tokio::join!(biased; work, async move {
                    drop(admission);
                    let _ = reply.send(Ok(job));
                });
                if let Some(done) = completion {
                    let _ = done.send(result);
                }
            });
        });
        receipt.await.map_err(|_| ErrorCode::Unavailable)?
    }

    fn admit(&self, id: u64, request: &GitChange) -> Result<(Submitted, [u8; 32]), ErrorCode> {
        if request.key.len() != 16 || !request.key.bytes().all(|c| c.is_ascii_hexdigit()) {
            return Err(ErrorCode::InvalidRequest);
        }
        let key = u64::from_str_radix(&request.key, 16).map_err(|_| ErrorCode::InvalidRequest)?;
        let repository = git::repository_id(&self.root).map_err(|_| ErrorCode::Unavailable)?;
        // Bind the key to the confirmed input, never to the checkout's mutable HEAD.
        let fields = (
            request.action,
            &request.head,
            &request.branch,
            &request.target,
            &request.name,
        );
        let options = if request.keep {
            serde_json::to_vec(&(fields, "keep"))
        } else {
            serde_json::to_vec(&fields)
        }
        .map_err(|_| ErrorCode::InvalidRequest)?;
        let identity = Sha256::new()
            .chain_update(repository)
            .chain_update(options)
            .finalize();
        let input = Submission {
            request_id: id,
            key,
            kind: JobKind::GitUpdate,
            total: 1,
            cancelable: false,
        };
        let submitted =
            self.jobs
                .submit_bound(input, identity.into())
                .map_err(|error| match error {
                    JobError::Conflict => ErrorCode::Conflict,
                    _ => ErrorCode::Unavailable,
                })?;
        Ok((submitted, repository))
    }

    // The scheduler already owns the operation queue and always creates a fresh key.
    pub(super) fn apply_automatic(
        &self,
        request: &GitChange,
        ready: &dyn Fn() -> bool,
    ) -> Result<(GitResult, [u8; 32]), ErrorCode> {
        let policy = AutoPolicy {
            root: self.data.as_deref().ok_or(ErrorCode::Unavailable)?,
            ready,
        };
        let (submitted, repository) = self.admit(0, request)?;
        if !submitted.created {
            return Err(ErrorCode::Conflict);
        }
        let result = self.execute(submitted.job.job_id, request, repository, Some(policy))?;
        Ok((result, repository))
    }

    fn execute(
        &self,
        job_id: String,
        request: &GitChange,
        repository: [u8; 32],
        auto_policy: Option<AutoPolicy<'_>>,
    ) -> Result<GitResult, ErrorCode> {
        let lock = self.lock.as_deref().ok_or(ErrorCode::Unavailable)?;
        let checked = self
            .checked
            .lock()
            .map_err(|_| ErrorCode::Unavailable)?
            .take();
        self.jobs
            .start_bound(&job_id)
            .map_err(|_| ErrorCode::Unavailable)?;
        let change = git::Change {
            request,
            repository,
            behind: checked
                .filter(|last| last.report.target.as_ref() == Some(&request.target))
                .and_then(|last| last.report.pending_count),
            automatic: auto_policy,
        };
        let mut result = git::apply(&self.root, lock, change);
        if result.outcome == GitOutcome::Applied {
            prefetch(&self.root);
        }
        if result.outcome == GitOutcome::Applied
            && request.action == GitAction::Install
            && let Some(data) = &self.data
        {
            result.install_record = match now().and_then(|ts| {
                StateFiles::open(data)
                    .and_then(|f| f.record_git_install(ts))
                    .map_err(|_| ErrorCode::Unavailable)
            }) {
                Ok(()) => GitRecord::Saved,
                Err(_) => GitRecord::Failed,
            };
        }
        // The private receipt is capped at 64 printable bytes. Commit it with
        // the counts so an interrupted worker cannot manufacture a success.
        let status = job_status(result.outcome);
        let receipt = encode_receipt(&result, request);
        result.job_receipt = if receipt
            .is_ok_and(|value| self.jobs.finish_bound(&job_id, status, Some(value)).is_ok())
        {
            GitRecord::Saved
        } else {
            GitRecord::Failed
        };
        result.job_id = Some(job_id);
        Ok(result)
    }

    fn replay(&self, job: Job, request: &GitChange) -> GitResult {
        let (head, branch) = match git::position(&self.root) {
            Ok(now) => (Some(now.head), now.branch),
            Err(()) => (None, None),
        };
        let stored = self
            .jobs
            .receipt(&job.job_id)
            .ok()
            .flatten()
            .and_then(|value| decode_receipt(&value, request.action))
            .filter(|(outcome, ..)| job_status(*outcome) == job.status);
        let expected = match request.action {
            GitAction::Install => request.branch.as_deref(),
            GitAction::Switch => request
                .name
                .as_deref()
                .and_then(|n| n.split_once('/').map(|(_, b)| b)),
            GitAction::Restore => None,
            GitAction::Resume => request.name.as_deref(),
        };
        // A past success is not evidence that its target is still installed.
        let (outcome, install_record, job_receipt, kept) = match stored {
            Some((outcome, record, kept)) => {
                let stale = job.status == JobStatus::Succeeded
                    && (head.as_ref() != Some(&request.target) || branch.as_deref() != expected);
                (
                    if stale { GitOutcome::Unknown } else { outcome },
                    record,
                    GitRecord::Saved,
                    kept.map(kept_ref),
                )
            }
            None => (
                GitOutcome::Unknown,
                GitRecord::Unknown,
                GitRecord::Unknown,
                None,
            ),
        };
        GitResult {
            outcome,
            head,
            branch,
            kept,
            job_id: Some(job.job_id),
            install_record,
            job_receipt,
        }
    }
}
