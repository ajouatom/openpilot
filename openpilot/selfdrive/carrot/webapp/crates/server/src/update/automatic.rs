//! Host-driven automatic update policy. No timer, power command or device I/O
//! starts when a router is assembled. The scheduler owns sampling and actuation.
use super::{Updates, git};
use carrot_protocol::{
    ErrorCode,
    update::{GitAction, GitChange, GitOutcome, GitRecord, GitResult, RebootMode, UpdateState},
};
use std::time::{Duration, Instant};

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
}

impl AutomaticUpdates {
    pub(crate) fn new(updates: &Updates) -> Option<Self> {
        (updates.writable() && updates.can_check()).then(|| Self {
            updates: updates.clone(),
            pending: None,
        })
    }

    /// One scheduled attempt. Never derive an install target from the cached badge.
    pub async fn check(&mut self) -> Result<AutoCheck, ErrorCode> {
        let requested = Instant::now();
        // A canceled check or an uncertain result invalidates the prior decision.
        let previous = self.pending.take();
        let (check, pending) = self
            .updates
            .run(&self.updates.operation, move |updates| {
                if !updates.policy()?.auto_update_git_pull {
                    return Ok((AutoCheck::Disabled, None));
                }
                let report = updates.read(Some(requested))?;
                let policy = updates.policy()?;
                if !policy.auto_update_git_pull {
                    return Ok((AutoCheck::Disabled, None));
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
                let (result, repository) = updates.apply_automatic(&request)?;
                let mode = policy.auto_update_reboot;
                let pending = if result.outcome == GitOutcome::Applied
                    && result.install_record == GitRecord::Saved
                    && result.job_receipt == GitRecord::Saved
                    && result.head.as_ref() == Some(&request.target)
                    && result.branch == request.branch
                    && mode != RebootMode::Off
                    && updates.policy() == Ok(policy)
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

    /// Return the verified installation once. This emits a decision, never a reboot.
    /// The scheduler must supply fresh signals and monotonic observation times.
    pub async fn take_reboot(
        &mut self,
        signals: RebootSignals,
        at: Instant,
    ) -> Result<Option<String>, ErrorCode> {
        let Some(mut pending) = self.pending.take() else {
            return Ok(None);
        };
        // Do not carry a vehicle sample across a queued network operation.
        let Ok(operation) = self.updates.operation.clone().try_lock_owned() else {
            return Ok(None);
        };
        let disengaged = signals.engaged == Some(false);
        let ready = match pending.mode {
            RebootMode::Off => false,
            RebootMode::Park => disengaged && signals.parked == Some(true),
            RebootMode::Disengaged if disengaged || signals.started == Some(false) => {
                let start = *pending.since.get_or_insert(at);
                at.saturating_duration_since(start) >= Duration::from_secs(1)
            }
            RebootMode::Disengaged => {
                pending.since = None;
                false
            }
        };
        let updates = self.updates.clone();
        let (waiting, decision) = tokio::task::spawn_blocking(move || {
            let _operation = operation;
            // Use the live checkout under the launcher's lock, never a cached
            // comparison. Failures and canceled observations consume the intent.
            let _lock = if ready {
                let path = updates.lock.as_deref().ok_or(ErrorCode::Unavailable)?;
                match git::verified_checkout(
                    &updates.root,
                    path,
                    pending.repository,
                    &pending.head,
                    &pending.branch,
                ) {
                    Ok(lock) => Some(lock),
                    Err(GitOutcome::Busy | GitOutcome::Conflict | GitOutcome::Dirty) => {
                        return Ok((None, None));
                    }
                    Err(_) => return Err(ErrorCode::Unavailable),
                }
            } else {
                None
            };
            let policy = updates.policy()?;
            if !policy.auto_update_git_pull || policy.auto_update_reboot != pending.mode {
                return Ok((None, None));
            }
            if ready {
                Ok((None, Some(pending.head)))
            } else {
                Ok((Some(pending), None))
            }
        })
        .await
        .map_err(|_| ErrorCode::Unavailable)??;
        self.pending = waiting;
        Ok(decision)
    }
}
