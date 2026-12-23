//! Checks and writes share one queue. Local reads and paged walks each have
//! their own bounded concurrency and never wait for the network.
mod automatic;
mod git;
#[cfg(all(target_os = "linux", feature = "candidate"))]
pub use git::delivery_tree;
mod submission;
pub use automatic::{AutoCheck, AutomaticUpdates, RebootSignals};

use crate::jobs::JobStore;
use carrot_platform::{WebSettings, WriteError};
use carrot_protocol::{
    ErrorCode,
    update::{
        GitBranch, GitPolicy, GitPolicyPatch, GitRemoteChange, GitRemotes, HistoryPage,
        HistoryRequest, RemoteBranchRequest, UpdateReport,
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
    admission: Arc<Mutex<()>>,
    operation: Arc<Mutex<()>>,
    status: Arc<Mutex<()>>,
    pages: Arc<Mutex<()>>,
    checked: Arc<SyncMutex<Option<Snapshot>>>,
    lock: Option<PathBuf>,
    data: Option<PathBuf>,
    check_remote: bool,
    jobs: JobStore,
}

fn now() -> Result<u64, ErrorCode> {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|t| t.as_secs())
        .map_err(|_| ErrorCode::Unavailable)
}

pub(crate) fn policy(
    root: &std::path::Path,
    patch: Option<GitPolicyPatch>,
) -> Result<GitPolicy, ErrorCode> {
    use serde_json::{Value, from_value, json};
    let fields = match patch {
        Some(changes) => {
            let (key, expected, value) = match changes {
                GitPolicyPatch::AutoUpdateGitPull { expected, value } => {
                    ("auto_update_git_pull", json!(expected), json!(value))
                }
                GitPolicyPatch::AutoUpdateReboot { expected, value } => {
                    ("auto_update_reboot", json!(expected), json!(value))
                }
            };
            WebSettings::patch_update_policy(root, key, expected, value)
                .map_err(|error| match error {
                    WriteError::Conflict => ErrorCode::Conflict,
                    WriteError::Forbidden => ErrorCode::Forbidden,
                    WriteError::Unavailable => ErrorCode::Unavailable,
                })?
                .update_policy()
        }
        None => WebSettings::read_update_policy(root),
    }
    .map_err(|_| ErrorCode::Unavailable)?;
    from_value(Value::Object(fields)).map_err(|_| ErrorCode::Unavailable)
}

impl Updates {
    pub(crate) async fn remotes(
        &self,
        change: Option<GitRemoteChange>,
    ) -> Result<GitRemotes, ErrorCode> {
        self.run(&self.operation, move |service| {
            if let Some(request) = change {
                let lock = service.lock.as_deref().ok_or(ErrorCode::Unavailable)?;
                git::save_remote(&service.root, lock, request)?;
                *service.checked.lock().map_err(|_| ErrorCode::Unavailable)? = None;
            }
            git::remotes(&service.root)
        })
        .await
    }

    pub(crate) async fn remote_branches(
        &self,
        request: RemoteBranchRequest,
    ) -> Result<Vec<GitBranch>, ErrorCode> {
        self.run(&self.operation, move |service| {
            let list = git::remotes(&service.root)?;
            if list.revision != request.expected {
                return Err(ErrorCode::Conflict);
            }
            if !list
                .remotes
                .iter()
                .any(|remote| remote.name == request.name)
            {
                return Err(ErrorCode::InvalidRequest);
            }
            // A remote edit outside our queue may race the transport. Do not
            // publish its branches or substitute this for an upstream check.
            let result = git::remote_branches(&service.root, &request.name);
            if git::remotes(&service.root)?.revision != request.expected {
                return Err(ErrorCode::Conflict);
            }
            result
        })
        .await
    }

    pub(crate) fn new(
        root: PathBuf,
        lock: Option<PathBuf>,
        data: Option<PathBuf>,
        check_remote: bool,
        jobs: JobStore,
    ) -> Self {
        Self {
            root,
            admission: Arc::default(),
            operation: Arc::default(),
            status: Arc::default(),
            pages: Arc::default(),
            checked: Arc::default(),
            lock,
            data,
            check_remote,
            jobs,
        }
    }

    pub(crate) fn writable(&self) -> bool {
        self.lock.is_some()
    }

    pub(crate) fn can_check(&self) -> bool {
        self.check_remote
    }

    fn policy(&self) -> Result<GitPolicy, ErrorCode> {
        policy(self.data.as_deref().ok_or(ErrorCode::Unavailable)?, None)
    }
    async fn run<T: Send + 'static>(
        &self,
        queue: &Arc<Mutex<()>>,
        task: impl FnOnce(&Self) -> Result<T, ErrorCode> + Send + 'static,
    ) -> Result<T, ErrorCode> {
        self.clone().run_owned(queue.clone(), task).await
    }

    async fn run_owned<T: Send + 'static>(
        self,
        queue: Arc<Mutex<()>>,
        task: impl FnOnce(&Self) -> Result<T, ErrorCode> + Send + 'static,
    ) -> Result<T, ErrorCode> {
        let guard = queue.lock_owned().await;
        tokio::task::spawn_blocking(move || {
            // Keep the operation alive on disconnect. Release its ledger handle
            // before the next operation (including reconciliation) can start.
            let _guard = guard;
            let service = self;
            task(&service)
        })
        .await
        .map_err(|_| ErrorCode::Unavailable)?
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
            // A dropped reply can leave an admission in progress. Wait until it
            // has a place in the operation queue before reading the checkout.
            drop(self.admission.lock().await);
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
