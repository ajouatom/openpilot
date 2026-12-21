//! One admission and completion path for the synchronous API, queued jobs and scheduler.
use super::{Updates, git, now};
use crate::jobs::{JobError, Submission, Submitted};
use carrot_platform::StateFiles;
use carrot_protocol::{
    ErrorCode,
    jobs::{Job, JobKind, JobStatus},
    update::{GitAction, GitChange, GitOutcome, GitResult},
};
use sha2::{Digest, Sha256};
use tokio::sync::oneshot;

type Completion = oneshot::Sender<Result<GitResult, ErrorCode>>;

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
                    let _ = reply.send(other.map(|(submitted, _)| submitted.job));
                    return;
                }
            };
            let job = submitted.job;
            let job_id = job.job_id.clone();
            tokio::spawn(async move {
                let work = service.run(&service.operation, move |updates| {
                    if submitted.created {
                        updates.execute(job_id, &request, repository)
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
        let options = serde_json::to_vec(&(
            request.action,
            &request.head,
            &request.branch,
            &request.target,
            &request.name,
        ))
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
    pub(super) fn apply(&self, id: u64, request: &GitChange) -> Result<GitResult, ErrorCode> {
        let (submitted, repository) = self.admit(id, request)?;
        if !submitted.created {
            return Err(ErrorCode::Conflict);
        }
        self.execute(submitted.job.job_id, request, repository)
    }

    fn execute(
        &self,
        job_id: String,
        request: &GitChange,
        repository: [u8; 32],
    ) -> Result<GitResult, ErrorCode> {
        let lock = self.lock.as_deref().ok_or(ErrorCode::Unavailable)?;
        *self.checked.lock().map_err(|_| ErrorCode::Unavailable)? = None;
        self.jobs
            .start_bound(&job_id)
            .map_err(|_| ErrorCode::Unavailable)?;
        let mut result = git::apply(&self.root, lock, request, repository);
        if result.outcome == GitOutcome::Applied
            && request.action == GitAction::Install
            && let Some(data) = &self.data
            && now()
                .and_then(|ts| {
                    StateFiles::open(data)
                        .and_then(|f| f.record_git_install(ts))
                        .map_err(|_| ErrorCode::Unavailable)
                })
                .is_err()
        {
            // Keep the observed position, but never promise a saved timestamp or arm a reboot.
            result.outcome = GitOutcome::Unknown;
        }
        let status = match result.outcome {
            GitOutcome::Applied | GitOutcome::Unchanged => JobStatus::Succeeded,
            GitOutcome::Unknown => JobStatus::Interrupted,
            _ => JobStatus::Failed,
        };
        let receipt = serde_json::to_string(&result.outcome).ok();
        if self.jobs.finish_bound(&job_id, status, receipt).is_err() {
            result.outcome = GitOutcome::Unknown;
        }
        result.job_id = Some(job_id);
        Ok(result)
    }

    fn replay(&self, job: Job, request: &GitChange) -> GitResult {
        let (head, branch) = match git::position(&self.root) {
            Ok((head, branch)) => (Some(head), branch),
            Err(()) => (None, None),
        };
        let stored = self
            .jobs
            .receipt(&job.job_id)
            .ok()
            .flatten()
            .and_then(|value| serde_json::from_str(&value).ok());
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
        let outcome = match (job.status, stored) {
            (
                JobStatus::Succeeded,
                Some(outcome @ (GitOutcome::Applied | GitOutcome::Unchanged)),
            ) if head.as_ref() == Some(&request.target) && branch.as_deref() == expected => outcome,
            (JobStatus::Failed, Some(GitOutcome::Applied | GitOutcome::Unchanged)) => {
                GitOutcome::Unknown
            }
            (JobStatus::Failed, Some(outcome)) => outcome,
            _ => GitOutcome::Unknown,
        };
        GitResult {
            outcome,
            head,
            branch,
            job_id: Some(job.job_id),
        }
    }
}
