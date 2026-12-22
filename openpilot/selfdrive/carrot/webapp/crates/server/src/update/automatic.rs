//! Host-driven automatic update policy. No timer, power command or device I/O
//! starts when a router is assembled. The scheduler owns sampling and actuation.
mod reboot;

use super::Updates;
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
    last_pull: Arc<Mutex<Option<tokio::time::Instant>>>,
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
                    return Ok((AutoCheck::Disabled, None));
                }
                if !can_install || !ready() {
                    return Ok((AutoCheck::Compared(report.state), None));
                }
                if report.state != UpdateState::Available {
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
                    key: format!("{key:016x}"),
                };
                if scheduled.is_some() {
                    let mut last = last_pull.lock().map_err(|_| ErrorCode::Unavailable)?;
                    let now = tokio::time::Instant::now();
                    if last.is_some_and(|at| now.duration_since(at) < PULL_COOLDOWN) {
                        return Ok((AutoCheck::Compared(report.state), None));
                    }
                    *last = Some(now);
                }
                let (result, repository) = updates.apply_automatic(&request, &ready)?;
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
