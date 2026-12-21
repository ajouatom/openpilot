//! Checks and writes share one queue. Local reads and paged walks each have
//! their own bounded concurrency and never wait for the network.
mod automatic;
mod git;
pub use automatic::{AutoCheck, AutomaticUpdates, RebootSignals};

use crate::jobs::{JobError, JobStore, Submission};
use carrot_platform::{StateFiles, WebSettings};
use carrot_protocol::{
    ErrorCode,
    jobs::JobKind,
    update::{
        GitAction, GitChange, GitOutcome, GitPolicy, GitResult, HistoryPage, HistoryRequest,
        UpdateReport,
    },
};
use std::{
    path::PathBuf,
    sync::{Arc, Mutex as SyncMutex},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::Mutex;

#[derive(Clone)]
pub(crate) struct Updates {
    root: PathBuf,
    operation: Arc<Mutex<()>>,
    status: Arc<Mutex<()>>,
    pages: Arc<Mutex<()>>,
    checked: Arc<SyncMutex<Option<Snapshot>>>,
    lock: Option<PathBuf>,
    data: Option<PathBuf>,
    jobs: JobStore,
}

fn now() -> Result<u64, ErrorCode> {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|t| t.as_secs())
        .map_err(|_| ErrorCode::Unavailable)
}

impl Updates {
    pub(crate) fn new(
        root: PathBuf,
        lock: Option<PathBuf>,
        data: Option<PathBuf>,
        jobs: JobStore,
    ) -> Self {
        Self {
            root,
            operation: Arc::default(),
            status: Arc::default(),
            pages: Arc::default(),
            checked: Arc::default(),
            lock,
            data,
            jobs,
        }
    }

    pub(crate) fn writable(&self) -> bool {
        self.lock.is_some()
    }

    pub(crate) fn has_policy(&self) -> bool {
        self.writable() && self.data.is_some()
    }

    pub(crate) fn policy(&self, patch: Option<GitPolicy>) -> Result<GitPolicy, ErrorCode> {
        use serde_json::{Value, from_value, to_value};
        let root = self.data.as_deref().ok_or(ErrorCode::Unavailable)?;
        let fields = match patch {
            Some(changes) => {
                let Ok(Value::Object(fields)) = to_value(changes) else {
                    return Err(ErrorCode::InvalidRequest);
                };
                WebSettings::patch_update_policy(root, &fields).and_then(|v| v.update_policy())
            }
            None => WebSettings::read_update_policy(root),
        }
        .map_err(|_| ErrorCode::Unavailable)?;
        from_value(Value::Object(fields)).map_err(|_| ErrorCode::Unavailable)
    }

    async fn run<T: Send + 'static>(
        &self,
        queue: &Arc<Mutex<()>>,
        task: impl FnOnce(&Self) -> Result<T, ErrorCode> + Send + 'static,
    ) -> Result<T, ErrorCode> {
        let guard = queue.clone().lock_owned().await;
        let service = self.clone();
        tokio::task::spawn_blocking(move || {
            // A disconnected HTTP client must not release an active Git operation.
            let _guard = guard;
            task(&service)
        })
        .await
        .map_err(|_| ErrorCode::Unavailable)?
    }

    pub(crate) async fn change(&self, id: u64, request: GitChange) -> Result<GitResult, ErrorCode> {
        self.run(&self.operation, move |service| service.apply(id, &request))
            .await
    }

    // Manual and scheduled installs share the job ledger, checkout lock and verification.
    fn apply(&self, id: u64, request: &GitChange) -> Result<GitResult, ErrorCode> {
        let lock = self.lock.as_deref().ok_or(ErrorCode::Unavailable)?;
        if request.key.len() != 16 || !request.key.bytes().all(|c| c.is_ascii_hexdigit()) {
            return Err(ErrorCode::InvalidRequest);
        }
        let key = u64::from_str_radix(&request.key, 16).map_err(|_| ErrorCode::InvalidRequest)?;
        let submitted = self
            .jobs
            .submit(Submission {
                request_id: id,
                key,
                kind: JobKind::GitUpdate,
                total: 1,
                cancelable: false,
            })
            .map_err(|e| match e {
                JobError::Conflict => ErrorCode::Conflict,
                _ => ErrorCode::Unavailable,
            })?;
        if !submitted.created {
            // A replay cannot prove that the same result is still installed. Re-read status.
            return Err(ErrorCode::Conflict);
        }
        *self.checked.lock().map_err(|_| ErrorCode::Unavailable)? = None;
        let mut result = git::apply(&self.root, lock, request);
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
        let success = matches!(result.outcome, GitOutcome::Applied | GitOutcome::Unchanged);
        let job_id = submitted.job.job_id;
        if self
            .jobs
            .finish(&job_id, u32::from(success), u32::from(!success))
            .is_err()
        {
            result.outcome = GitOutcome::Unknown;
        }
        result.job_id = Some(job_id);
        Ok(result)
    }
}

struct Snapshot {
    fingerprint: git::Fingerprint,
    finished: Instant,
    report: UpdateReport,
}

impl Snapshot {
    fn reusable(&self, requested: Option<Instant>) -> bool {
        if let Some(requested) = requested {
            self.finished >= requested
        } else {
            self.finished.elapsed() < STATUS_TTL
        }
    }
}

// Match the existing update status window. The next explicit check always
// bypasses this window, except when it was queued behind the same check.
const STATUS_TTL: Duration = Duration::from_secs(600);

impl Updates {
    pub(crate) async fn history(&self, request: HistoryRequest) -> Result<HistoryPage, ErrorCode> {
        self.run(&self.pages, move |service| {
            git::history(&service.root, &request)
        })
        .await
    }

    pub(crate) async fn status(&self, after_change: bool) -> Result<UpdateReport, ErrorCode> {
        let queue = if after_change {
            &self.operation
        } else {
            &self.status
        };
        self.run(queue, |service| service.read(None)).await
    }

    pub(crate) async fn check(&self) -> Result<UpdateReport, ErrorCode> {
        let requested = Instant::now();
        self.run(&self.operation, move |service| {
            service.read(Some(requested))
        })
        .await
    }

    fn read(&self, requested: Option<Instant>) -> Result<UpdateReport, ErrorCode> {
        let fingerprint = git::fingerprint(&self.root).map_err(|_| ErrorCode::Unavailable)?;
        if let Some(last) = &*self.checked.lock().map_err(|_| ErrorCode::Unavailable)?
            && last.fingerprint == fingerprint
            && last.reusable(requested)
        {
            return Ok(last.report.clone());
        }

        let mut report = git::read(&self.root, requested.is_some(), &fingerprint)
            .map_err(|_| ErrorCode::Unavailable)?;
        // The checkout can change independently during a network round trip.
        if git::fingerprint(&self.root).map_err(|_| ErrorCode::Unavailable)? != fingerprint {
            return Err(ErrorCode::Conflict);
        }
        // Only the serialized check may publish. A local read finishing late
        // must not overwrite a newer comparison or undo an install's invalidation.
        if requested.is_some() {
            report.checked_at = Some(now()?);
            *self.checked.lock().map_err(|_| ErrorCode::Unavailable)? = Some(Snapshot {
                fingerprint,
                finished: Instant::now(),
                report: report.clone(),
            });
        }
        Ok(report)
    }
}
