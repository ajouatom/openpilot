//! Serialize checks for one checkout. Page visits never contact the remote.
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
    sync::Arc,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::Mutex;

#[derive(Clone)]
pub(crate) struct Updates {
    pub(crate) inner: Arc<Mutex<Service>>,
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
            inner: Arc::new(Mutex::new(Service { root, cache: None })),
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

    // Manual and scheduled installs share the job ledger, checkout lock and verification.
    pub(crate) fn apply(
        &self,
        repo: &mut Service,
        id: u64,
        request: &GitChange,
    ) -> Result<GitResult, ErrorCode> {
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
        repo.cache = None;
        let mut result = git::apply(&repo.root, lock, request);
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

pub(crate) struct Service {
    root: PathBuf,
    cache: Option<Snapshot>,
}

struct Snapshot {
    fingerprint: String,
    finished: Instant,
    report: UpdateReport,
}

impl Snapshot {
    fn reusable(&self, refresh: bool, requested: Instant) -> bool {
        if refresh {
            self.report.checked_at.is_some() && self.finished >= requested
        } else {
            self.finished.elapsed() < STATUS_TTL
        }
    }
}

// Match the existing update status window. The next explicit check always
// bypasses this window, except when it was queued behind the same check.
const STATUS_TTL: Duration = Duration::from_secs(600);

impl Service {
    pub(crate) fn history(&self, request: &HistoryRequest) -> Result<HistoryPage, ErrorCode> {
        git::history(&self.root, request)
    }

    pub(crate) fn read(
        &mut self,
        refresh: bool,
        requested: Instant,
    ) -> Result<UpdateReport, ErrorCode> {
        let fingerprint = git::fingerprint(&self.root).map_err(|_| ErrorCode::Unavailable)?;
        if let Some(last) = &self.cache
            && last.fingerprint == fingerprint
            && last.reusable(refresh, requested)
        {
            return Ok(last.report.clone());
        }

        let mut report =
            git::read(&self.root, refresh, &fingerprint).map_err(|_| ErrorCode::Unavailable)?;
        // The checkout can change independently during a network round trip.
        if git::fingerprint(&self.root).map_err(|_| ErrorCode::Unavailable)? != fingerprint {
            return Err(ErrorCode::Conflict);
        }
        if refresh {
            report.checked_at = Some(now()?);
        }
        self.cache = Some(Snapshot {
            fingerprint,
            finished: Instant::now(),
            report: report.clone(),
        });
        Ok(report)
    }
}
