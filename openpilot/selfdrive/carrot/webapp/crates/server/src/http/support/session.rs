//! One live session. The listener owns socket lifetimes and drops this state on stop.
use carrot_protocol::support::{
    SupportAction, SupportClose, SupportError, SupportGuestCommand, SupportGuestEvent, SupportMode,
    SupportOutcome, SupportOwnerCommand, SupportOwnerEvent, SupportPending, SupportReading,
};
use std::time::Duration;
use tokio::time::Instant;

#[cfg(test)]
mod tests;

pub(super) type Peer = u64;
const PIN_FAILURE_LIMIT: u8 = 5;

#[derive(Default)]
pub(super) struct Update {
    pub guests: Vec<(Peer, SupportGuestEvent)>,
    /// The owner snapshot changed.
    pub changed: bool,
}

struct Request {
    id: String,
    action: SupportAction,
    deadline: Instant,
}

impl Request {
    fn finish(
        self,
        outcome: SupportOutcome,
        terminal: Option<SupportReading>,
    ) -> SupportGuestEvent {
        SupportGuestEvent::Result {
            request_id: self.id,
            action: self.action,
            outcome,
            terminal: terminal.map(|value| value.scoped(self.action)),
        }
    }
}

struct Guest {
    peer: Peer,
    pending: Option<Request>,
}

pub(super) struct Session {
    id: String,
    pin: String,
    failures: u8,
    deadline: Instant,
    mode: SupportMode,
    timeout: u32,
    note: String,
    // Authentication order doubles as the allow_all controller queue.
    guests: Vec<Guest>,
}

fn random_id() -> Result<String, SupportError> {
    let mut bytes = [0; 16];
    getrandom::fill(&mut bytes).map_err(|_| SupportError::Unavailable)?;
    Ok(format!("{:032x}", u128::from_be_bytes(bytes)))
}

fn random_pin() -> Result<String, SupportError> {
    const RANGE: u32 = 1_000_000;
    loop {
        let n = getrandom::u32().map_err(|_| SupportError::Unavailable)?;
        // Reject the partial range so each six-digit PIN is equally likely.
        if n < (u32::MAX / RANGE) * RANGE {
            return Ok(format!("{:06}", n % RANGE));
        }
    }
}

fn remaining(deadline: Instant, now: Instant) -> u32 {
    let time = deadline.saturating_duration_since(now);
    time.as_secs() as u32 + u32::from(time.subsec_nanos() != 0)
}

impl Session {
    pub(super) fn start(cmd: SupportOwnerCommand, now: Instant) -> Result<Self, SupportError> {
        let SupportOwnerCommand::Start {
            ttl_seconds,
            command_timeout_seconds,
            permission_mode,
            note,
        } = cmd
        else {
            return Err(SupportError::Invalid);
        };
        if !matches!(ttl_seconds, 900 | 1800 | 3600)
            || !matches!(command_timeout_seconds, 15 | 30 | 60 | 120)
            || note.chars().count() > 160
        {
            return Err(SupportError::Invalid);
        }
        Ok(Self {
            id: random_id()?,
            pin: random_pin()?,
            failures: 0,
            deadline: now + Duration::from_secs(ttl_seconds.into()),
            mode: permission_mode,
            timeout: command_timeout_seconds,
            note,
            guests: Vec::new(),
        })
    }

    pub(super) fn id(&self) -> &str {
        &self.id
    }

    pub(super) fn expired(&self, now: Instant) -> bool {
        now >= self.deadline
    }

    pub(super) fn next_deadline(&self) -> Instant {
        self.guests
            .iter()
            .filter_map(|guest| guest.pending.as_ref().map(|request| request.deadline))
            .fold(self.deadline, Instant::min)
    }

    pub(super) fn snapshot(&self, url: &str, reveal_pin: bool, now: Instant) -> SupportOwnerEvent {
        if self.expired(now) {
            return SupportOwnerEvent::Idle {};
        }
        let pending = self
            .guests
            .iter()
            .filter_map(|guest| guest.pending.as_ref())
            .filter(|request| request.deadline > now)
            .map(|request| SupportPending {
                request_id: request.id.clone(),
                action: request.action,
                expires_in: remaining(request.deadline, now),
            })
            .collect();
        SupportOwnerEvent::Active {
            session_id: self.id.clone(),
            guest_url: url.to_owned(),
            pin: reveal_pin.then(|| self.pin.clone()),
            permission_mode: self.mode,
            expires_in: remaining(self.deadline, now),
            guest_count: self.guests.len() as u32,
            command_timeout_seconds: self.timeout,
            note: self.note.clone(),
            pending,
        }
    }

    pub(super) fn expire_pending(&mut self, now: Instant) -> Update {
        let mut update = Update::default();
        for guest in &mut self.guests {
            if let Some(request) = guest.pending.take_if(|request| request.deadline <= now) {
                update.changed = true;
                update
                    .guests
                    .push((guest.peer, request.finish(SupportOutcome::Expired, None)));
            }
        }
        update
    }

    pub(super) fn leave(&mut self, peer: Peer, now: Instant) -> Update {
        let mut update = Update::default();
        if let Some(index) = self.guests.iter().position(|guest| guest.peer == peer) {
            self.guests.remove(index);
            update.changed = true;
            if index == 0
                && matches!(self.mode, SupportMode::AllowAll)
                && !self.expired(now)
                && let Some(next) = self.guests.first()
            {
                update.guests.push((next.peer, self.ready(true, now)));
            }
        }
        update
    }

    fn ready(&self, control_granted: bool, now: Instant) -> SupportGuestEvent {
        SupportGuestEvent::Ready {
            permission_mode: self.mode,
            expires_in: remaining(self.deadline, now),
            control_granted,
        }
    }

    pub(super) fn guest(
        &mut self,
        peer: Peer,
        cmd: SupportGuestCommand,
        reading: &SupportReading,
        now: Instant,
    ) -> Update {
        if self.expired(now) {
            let closed = SupportGuestEvent::Closed {
                reason: SupportClose::Expired,
            };
            return Update {
                guests: vec![(peer, closed)],
                changed: false,
            };
        }
        let mut update = self.expire_pending(now);
        let index = self.guests.iter().position(|guest| guest.peer == peer);
        let result = match (index, cmd) {
            (Some(_), SupportGuestCommand::Auth { .. }) => Err(SupportError::Conflict),
            (Some(i), SupportGuestCommand::Request { action }) => {
                self.request(i, action, reading, now)
            }
            (None, _) if self.failures >= PIN_FAILURE_LIMIT => Err(SupportError::Unavailable),
            (None, SupportGuestCommand::Auth { pin }) => self.join(peer, pin, now),
            (None, SupportGuestCommand::Request { .. }) => Err(SupportError::Forbidden),
        };
        let event = result.unwrap_or_else(|code| SupportGuestEvent::Error { code });
        update.changed |= matches!(
            event,
            SupportGuestEvent::Ready { .. } | SupportGuestEvent::Pending { .. }
        );
        update.guests.push((peer, event));
        update
    }

    fn join(
        &mut self,
        peer: Peer,
        pin: String,
        now: Instant,
    ) -> Result<SupportGuestEvent, SupportError> {
        if pin != self.pin {
            self.failures += 1;
            return Err(if self.failures >= PIN_FAILURE_LIMIT {
                SupportError::Unavailable
            } else {
                SupportError::Forbidden
            });
        }
        let granted = self.guests.is_empty() || matches!(self.mode, SupportMode::ApproveEach);
        self.guests.push(Guest {
            peer,
            pending: None,
        });
        Ok(self.ready(granted, now))
    }

    fn request(
        &mut self,
        index: usize,
        action: SupportAction,
        reading: &SupportReading,
        now: Instant,
    ) -> Result<SupportGuestEvent, SupportError> {
        let automatic = matches!(self.mode, SupportMode::AllowAll);
        let guest = &mut self.guests[index];
        if (automatic && index != 0) || guest.pending.is_some() {
            return Err(SupportError::Busy);
        }
        let request = Request {
            id: random_id()?,
            action,
            deadline: self
                .deadline
                .min(now + Duration::from_secs(self.timeout.into())),
        };
        if automatic {
            return Ok(request.finish(SupportOutcome::Approved, Some(reading.clone())));
        }
        let event = SupportGuestEvent::Pending {
            request_id: request.id.clone(),
            action,
            expires_in: remaining(request.deadline, now),
        };
        guest.pending = Some(request);
        Ok(event)
    }

    pub(super) fn decide(
        &mut self,
        cmd: SupportOwnerCommand,
        reading: &SupportReading,
        now: Instant,
    ) -> Result<Update, SupportError> {
        let SupportOwnerCommand::Decide {
            session_id,
            request_id,
            approve,
        } = cmd
        else {
            return Err(SupportError::Invalid);
        };
        if self.id != session_id || self.expired(now) {
            return Err(SupportError::Conflict);
        }
        // A delayed timer tick must never extend the approval window.
        for guest in &mut self.guests {
            if let Some(request) = guest
                .pending
                .take_if(|r| r.id == request_id && r.deadline > now)
            {
                let event = if approve {
                    request.finish(SupportOutcome::Approved, Some(reading.clone()))
                } else {
                    request.finish(SupportOutcome::Rejected, None)
                };
                return Ok(Update {
                    guests: vec![(guest.peer, event)],
                    changed: true,
                });
            }
        }
        Err(SupportError::Conflict)
    }
}
