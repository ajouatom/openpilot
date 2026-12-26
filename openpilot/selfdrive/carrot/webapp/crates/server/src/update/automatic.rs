//! Host-driven automatic update policy. No timer, power command or device I/O
//! starts when a router is assembled. The scheduler owns sampling and actuation.
mod reboot;

use super::{Updates, git};
use carrot_protocol::{
    ErrorCode,
    update::{GitAction, GitChange, GitOutcome, GitRecord, GitResult, RebootMode, UpdateState},
};
use std::{
    path::Path,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

const PULL_COOLDOWN: Duration = Duration::from_secs(300);
type Ready = Arc<dyn Fn() -> bool + Send + Sync>;

#[derive(Clone, Copy)]
pub(super) struct AutoPolicy<'a> {
    pub root: &'a Path,
    pub ready: &'a dyn Fn() -> bool,
}

/// Missing or stale signals are represented by None.
#[derive(Clone, Copy, Default)]
pub struct RebootSignals {
    pub engaged: Option<bool>,
    pub parked: Option<bool>,
    pub started: Option<bool>,
}

#[derive(Debug)]
pub enum AutoCheck {
    Disabled,
    Compared(UpdateState),
    Finished(GitResult),
}

struct Pending {
    head: String,
    branch: String,
    repository: [u8; 32],
    mode: RebootMode,
    since: Option<Instant>,
}

pub struct AutomaticUpdates {
    updates: Updates,
    pending: Option<Pending>,
    // The worker can outlive a canceled poll. Remember attempts even in that case.
    last_pull: Arc<Mutex<Option<Attempt>>>,
}

struct Attempt {
    at: tokio::time::Instant,
    target: String,
    failures: u32,
}

impl Attempt {
    /// Mobile data costs money. Wait longer each time the same download fails,
    /// at most about five hours.
    fn waits(&self, target: &str) -> bool {
        let factor = if self.target == target {
            1 << self.failures.min(6)
        } else {
            1
        };
        self.at.elapsed() < PULL_COOLDOWN * factor
    }
}

impl Updates {
    /// One shared remote comparison per poll, even when installation is disabled.
    pub(crate) async fn poll(
        &self,
        automatic: Option<&mut AutomaticUpdates>,
        ready: Ready,
    ) -> Result<AutoCheck, ErrorCode> {
        if !self.can_check() {
            return Ok(AutoCheck::Disabled);
        }
        match automatic {
            Some(auto) => auto.check_inner(Some(ready)).await,
            None => self
                .check()
                .await
                .map(|report| AutoCheck::Compared(report.state)),
        }
    }
}

impl AutomaticUpdates {
    pub(crate) fn new(updates: &Updates) -> Option<Self> {
        (updates.writable() && updates.can_check()).then(|| Self {
            updates: updates.clone(),
            pending: None,
            last_pull: Arc::default(),
        })
    }

    /// One scheduled attempt. Never derive an install target from the cached badge.
    pub async fn check(&mut self) -> Result<AutoCheck, ErrorCode> {
        self.check_inner(None).await
    }

    async fn check_inner(&mut self, scheduled: Option<Ready>) -> Result<AutoCheck, ErrorCode> {
        let requested = Instant::now();
        let last_pull = self.last_pull.clone();
        // A canceled check or an uncertain result invalidates the prior decision.
        let previous = self.pending.take();
        let (check, pending) = self
            .updates
            .run(&self.updates.operation, move |updates| {
                let ready = || scheduled.as_ref().is_none_or(|check| check());
                let before = updates.policy();
                let enabled = before.as_ref().is_ok_and(|p| p.auto_update_git_pull);
                if scheduled.is_none() && !enabled {
                    return before.map(|_| (AutoCheck::Disabled, None));
                }
                let can_install = enabled && ready();
                let report = updates.read(Some(requested))?;
                let policy = updates.policy()?;
                if !before?.auto_update_git_pull || !policy.auto_update_git_pull {
                    updates.block(None);
                    return Ok((AutoCheck::Disabled, None));
                }
                if !can_install || !ready() {
                    return Ok((AutoCheck::Compared(report.state), None));
                }
                if report.state != UpdateState::Available {
                    if report.state == UpdateState::Diverged {
                        let target = report.target.clone();
                        updates.block(target.map(|target| (target, GitOutcome::Diverged)));
                    }
                    let mut pending = previous.filter(|p| {
                        report.state == UpdateState::Current
                            && report.head == p.head
                            && report.branch.as_ref() == Some(&p.branch)
                            && policy.auto_update_reboot == p.mode
                    });
                    if let Some(pending) = &mut pending {
                        // No continuous samples were available during the remote check.
                        pending.since = None;
                    }
                    return Ok((AutoCheck::Compared(report.state), pending));
                }
                let key = getrandom::u64().map_err(|_| ErrorCode::Unavailable)?;
                let request = GitChange {
                    action: GitAction::Install,
                    head: report.head,
                    branch: report.branch,
                    target: report.target.ok_or(ErrorCode::Unavailable)?,
                    name: report.upstream,
                    keep: false,
                    key: format!("{key:016x}"),
                };
                // Local work waits for the user. Do not add a failed job for
                // it every time.
                let lock = updates.lock.as_deref().ok_or(ErrorCode::Unavailable)?;
                let repository =
                    git::repository_id(&updates.root).map_err(|()| ErrorCode::Unavailable)?;
                if let Some(reason) = git::refusal(&updates.root, lock, &request, repository) {
                    updates.block(Some((request.target, reason)));
                    return Ok((AutoCheck::Compared(report.state), None));
                }
                let mut failures = 0;
                if scheduled.is_some() {
                    let mut last = last_pull.lock().map_err(|_| ErrorCode::Unavailable)?;
                    if let Some(last) = &*last {
                        if last.waits(&request.target) {
                            return Ok((AutoCheck::Compared(report.state), None));
                        }
                        if last.target == request.target {
                            failures = last.failures;
                        }
                    }
                    *last = Some(Attempt {
                        at: tokio::time::Instant::now(),
                        target: request.target.clone(),
                        failures: failures + 1,
                    });
                }
                let (result, repository) = updates.apply_automatic(&request, &ready)?;
                let installed =
                    matches!(result.outcome, GitOutcome::Applied | GitOutcome::Unchanged);
                updates.block((!installed).then(|| (request.target.clone(), result.outcome)));
                let mode = policy.auto_update_reboot;
                let pending = if result.outcome == GitOutcome::Applied
                    && result.install_record == GitRecord::Saved
                    && result.job_receipt == GitRecord::Saved
                    && result.head.as_ref() == Some(&request.target)
                    && result.branch == request.branch
                    && mode != RebootMode::Off
                    && updates.policy() == Ok(policy)
                    && ready()
                {
                    request.branch.map(|branch| Pending {
                        head: request.target,
                        branch,
                        repository,
                        mode,
                        since: None,
                    })
                } else {
                    None
                };
                Ok((AutoCheck::Finished(result), pending))
            })
            .await?;
        self.pending = pending;
        Ok(check)
    }
}
