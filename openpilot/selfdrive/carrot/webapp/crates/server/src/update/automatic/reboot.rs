use super::{AutomaticUpdates, Pending, RebootSignals};
use crate::update::git;
use carrot_platform::StateFiles;
use carrot_protocol::{
    ErrorCode,
    update::{GitOutcome, RebootMode},
};
use std::{
    sync::Arc,
    time::{Duration, Instant},
};
use tokio::sync::{oneshot, watch};

impl Pending {
    fn ready(&mut self, signals: RebootSignals, at: Instant) -> bool {
        let disengaged = signals.engaged == Some(false);
        match self.mode {
            RebootMode::Off => false,
            RebootMode::Park => disengaged && signals.parked == Some(true),
            RebootMode::Disengaged if disengaged || signals.started == Some(false) => {
                let start = *self.since.get_or_insert(at);
                at.saturating_duration_since(start) >= Duration::from_secs(1)
            }
            RebootMode::Disengaged => {
                self.since = None;
                false
            }
        }
    }
}

impl AutomaticUpdates {
    pub(crate) fn pending(&self) -> bool {
        self.pending.is_some()
    }

    pub(crate) fn disarm(&mut self) {
        self.pending = None;
    }

    /// Return the verified installation once. This emits a decision, never a reboot.
    /// The scheduler must supply fresh signals and monotonic observation times.
    pub async fn take_reboot(
        &mut self,
        signals: RebootSignals,
        at: Instant,
    ) -> Result<Option<String>, ErrorCode> {
        self.observe(at, move || Some(signals), || Ok(())).await
    }

    /// Only a live scheduler may consume the intent. None means the source was
    /// lost; individual unknown fields instead reset the corresponding condition.
    pub(crate) async fn observe_reboot(
        &mut self,
        at: Instant,
        sample: Arc<dyn Fn() -> Option<RebootSignals> + Send + Sync>,
        request: Arc<dyn Fn() -> Result<(), ErrorCode> + Send + Sync>,
        shutdown: watch::Receiver<bool>,
    ) -> Result<bool, ErrorCode> {
        let sample = move || {
            let signals = sample()?;
            (shutdown.has_changed().is_ok() && !*shutdown.borrow()).then_some(signals)
        };
        self.observe(at, sample, move || request())
            .await
            .map(|head| head.is_some())
    }

    async fn observe(
        &mut self,
        at: Instant,
        sample: impl Fn() -> Option<RebootSignals> + Send + 'static,
        request: impl FnOnce() -> Result<(), ErrorCode> + Send + 'static,
    ) -> Result<Option<String>, ErrorCode> {
        // Do not carry a vehicle sample across a queued network operation. The
        // reboot itself still waits for the next observation.
        let Ok(operation) = self.updates.operation.clone().try_lock_owned() else {
            return Ok(None);
        };
        let Some(mut pending) = self.pending.take() else {
            return Ok(None);
        };
        let Some(signals) = sample() else {
            return Ok(None);
        };
        let ready = pending.ready(signals, at);
        let updates = self.updates.clone();
        // Dropping a future does not abort its blocking worker.
        let (live, _observer) = oneshot::channel::<()>();
        let (waiting, decision) = tokio::task::spawn_blocking(move || {
            let _operation = operation;
            // The checkout and the policy must both stay pinned through the
            // synchronous request. Policy writes use the same state lock.
            let _locks = if ready {
                let path = updates.lock.as_deref().ok_or(ErrorCode::Unavailable)?;
                let checkout = match git::verified_checkout(
                    &updates.root,
                    path,
                    pending.repository,
                    &pending.head,
                    &pending.branch,
                ) {
                    Ok(lock) => lock,
                    Err(GitOutcome::Busy) => return Ok((Some(pending), None)),
                    Err(GitOutcome::Conflict | GitOutcome::Dirty) => {
                        return Ok((None, None));
                    }
                    Err(_) => return Err(ErrorCode::Unavailable),
                };
                let data = updates.data.as_deref().ok_or(ErrorCode::Unavailable)?;
                let state = StateFiles::open(data).map_err(|_| ErrorCode::Unavailable)?;
                Some((checkout, state))
            } else {
                None
            };
            let policy = updates.policy()?;
            if !policy.auto_update_git_pull || policy.auto_update_reboot != pending.mode {
                return Ok((None, None));
            }
            if !ready {
                return Ok((Some(pending), None));
            }
            // Git and lock contention can outlast the original vehicle sample.
            // A revoked decision or an uncertain write must never be retried.
            if !sample().is_some_and(|fresh| pending.ready(fresh, at)) || live.is_closed() {
                return Ok((None, None));
            }
            request()?;
            Ok((None, Some(pending.head)))
        })
        .await
        .map_err(|_| ErrorCode::Unavailable)??;
        self.pending = waiting;
        Ok(decision)
    }
}
