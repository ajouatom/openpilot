//! Host-driven automatic update policy. No timer, power command or device I/O
//! starts when a router is assembled. The scheduler owns sampling and actuation.
use super::Updates;
use carrot_protocol::{
    ErrorCode,
    update::{GitAction, GitChange, GitOutcome, GitResult, RebootMode, UpdateState},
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
    mode: RebootMode,
    since: Option<Instant>,
}

pub struct AutomaticUpdates {
    updates: Updates,
    pending: Option<Pending>,
}

impl AutomaticUpdates {
    pub(crate) fn new(updates: &Updates) -> Option<Self> {
        (updates.writable() && updates.can_check() && updates.has_policy(true)).then(|| Self {
            updates: updates.clone(),
            pending: None,
        })
    }

    /// One scheduled attempt. Never derive an install target from the cached badge.
    pub async fn check(&mut self) -> Result<AutoCheck, ErrorCode> {
        let requested = Instant::now();
        let (check, mode) = self
            .updates
            .run(&self.updates.operation, move |updates| {
                if !updates.policy(None)?.auto_update_git_pull {
                    return Ok((AutoCheck::Disabled, RebootMode::Off));
                }
                let report = updates.read(Some(requested))?;
                if report.state != UpdateState::Available {
                    return Ok((AutoCheck::Compared(report.state), RebootMode::Off));
                }
                let policy = updates.policy(None)?;
                if !policy.auto_update_git_pull {
                    return Ok((AutoCheck::Disabled, RebootMode::Off));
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
                let result = updates.apply(0, &request)?;
                Ok((AutoCheck::Finished(result), policy.auto_update_reboot))
            })
            .await?;

        match &check {
            AutoCheck::Finished(result) if result.outcome == GitOutcome::Applied => {
                self.pending = result
                    .head
                    .clone()
                    .zip(result.branch.clone())
                    .filter(|_| mode != RebootMode::Off)
                    .map(|(head, branch)| Pending {
                        head,
                        branch,
                        mode,
                        since: None,
                    });
            }
            AutoCheck::Disabled => self.pending = None,
            _ => {}
        }
        Ok(check)
    }

    /// Return the verified installation once. This emits a decision, never a reboot.
    /// The scheduler must supply fresh signals and monotonic observation times.
    pub async fn take_reboot(
        &mut self,
        signals: RebootSignals,
        at: Instant,
    ) -> Result<Option<String>, ErrorCode> {
        let Some(pending) = self.pending.as_mut() else {
            return Ok(None);
        };
        // Do not carry a vehicle sample across a queued network operation.
        let Ok(operation) = self.updates.operation.clone().try_lock_owned() else {
            pending.since = None;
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
        let observed = tokio::task::spawn_blocking(move || {
            let _operation = operation;
            let report = ready.then(|| updates.read(None)).transpose()?;
            Ok((report, updates.policy(None)?))
        })
        .await
        .unwrap_or(Err(ErrorCode::Unavailable));
        let (report, policy) = match observed {
            Ok(pair) => pair,
            Err(error) => {
                pending.since = None;
                return Err(error);
            }
        };
        if !policy.auto_update_git_pull || policy.auto_update_reboot != pending.mode {
            self.pending = None;
            return Ok(None);
        }
        let Some(report) = report else {
            return Ok(None);
        };
        Ok(self
            .pending
            .take()
            .filter(|p| report.head == p.head && report.branch.as_ref() == Some(&p.branch))
            .map(|p| p.head))
    }
}
