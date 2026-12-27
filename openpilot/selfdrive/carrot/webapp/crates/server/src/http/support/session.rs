//! One live session. The listener owns socket lifetimes and drops this state on stop.
use carrot_protocol::support::{
    SupportClose, SupportError, SupportGuestCommand, SupportGuestEvent, SupportKey, SupportMode,
    SupportNotice, SupportOutcome, SupportOwnerCommand, SupportOwnerEvent, SupportPending,
    SupportRequest,
};
use std::time::Duration;
use tokio::time::Instant;

#[cfg(test)]
mod tests;

pub(super) type Peer = u64;
const PIN_FAILURE_LIMIT: u8 = 5;
/// As in the previous web. A longer line does not fit a terminal's own line buffer.
const COMMAND_LIMIT: usize = 4000;
const NOTE_LIMIT: usize = 500;
/// Lines pasted together wait side by side.
const WAITING_LIMIT: usize = 16;
/// As in the previous web. The shell has the same commands under this name.
const SHORTCUT: &str = "::";

#[derive(Default)]
pub(super) struct Update {
    pub guests: Vec<(Peer, SupportGuestEvent)>,
    /// The owner snapshot changed.
    pub changed: bool,
    /// Type this into the terminal, then report the outcome with `finish`.
    pub run: Option<Run>,
}

pub(super) struct Run {
    peer: Peer,
    id: String,
    pub input: Vec<u8>,
    /// The next guest starts on an empty screen as well.
    pub clears: bool,
}

impl Run {
    pub(super) fn finish(self, typed: bool) -> (Peer, SupportGuestEvent) {
        let outcome = if typed {
            SupportOutcome::Approved
        } else {
            SupportOutcome::Failed
        };
        (self.peer, result(self.id, outcome))
    }
}

fn result(request_id: String, outcome: SupportOutcome) -> SupportGuestEvent {
    SupportGuestEvent::Result {
        request_id,
        outcome,
    }
}

struct Request {
    id: String,
    ask: SupportRequest,
    deadline: Instant,
}

impl Request {
    fn run(self, peer: Peer) -> Run {
        let clears = matches!(
            self.ask,
            SupportRequest::Key {
                key: SupportKey::Clear
            }
        );
        let input = match self.ask {
            SupportRequest::Run { command } => typed(command) + "\r",
            SupportRequest::Key {
                key: SupportKey::CtrlC,
            } => "\x03".into(),
            SupportRequest::Key {
                key: SupportKey::Clear,
            } => "clear\r".into(),
        };
        Run {
            peer,
            id: self.id,
            input: input.into(),
            clears,
        }
    }
}

fn typed(command: String) -> String {
    match command.trim().strip_prefix(SHORTCUT).map(str::trim) {
        Some("") => "carrot help".into(),
        Some(rest) => format!("carrot {rest}"),
        None => command,
    }
}

/// The owner approves what is on screen. Refuse everything that shows as something
/// else: more lines, terminal codes and invisible or reordering characters.
fn plain(command: &str) -> bool {
    let hidden = |c: char| {
        c.is_control()
            || matches!(c, '\u{ad}' | '\u{61c}' | '\u{180e}' | '\u{feff}'
                | '\u{200b}'..='\u{200f}' | '\u{2028}'..='\u{202e}' | '\u{2060}'..='\u{206f}')
    };
    !command.trim().is_empty()
        && command.chars().count() <= COMMAND_LIMIT
        && !command.chars().any(hidden)
}

enum Asked {
    Waits(SupportGuestEvent),
    Runs(Run),
}

struct Guest {
    peer: Peer,
    pending: Vec<Request>,
}

/// The end of what someone writes, without anything a terminal would obey.
pub(super) fn draft(text: &str) -> String {
    let mut text: Vec<_> = text.chars().filter(|c| !c.is_control()).collect();
    text.drain(..text.len().saturating_sub(160));
    text.into_iter().collect()
}

/// The owner's checked choices. The time only starts once a guest can join.
pub(super) struct Plan {
    pub id: String,
    pub ttl: u32,
    pub mode: SupportMode,
    pub timeout: u32,
    pub note: String,
}

impl Plan {
    pub(super) fn new(cmd: SupportOwnerCommand) -> Result<Self, SupportError> {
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
            || note.chars().count() > NOTE_LIMIT
            || note.chars().any(char::is_control)
        {
            return Err(SupportError::Invalid);
        }
        Ok(Self {
            id: random_id()?,
            ttl: ttl_seconds,
            mode: permission_mode,
            timeout: command_timeout_seconds,
            note,
        })
    }
}

pub(super) struct Session {
    plan: Plan,
    url: String,
    pin: String,
    pub notice: SupportNotice,
    failures: u8,
    deadline: Instant,
    owner: bool,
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
    pub(super) fn start(
        plan: Plan,
        url: String,
        notice: SupportNotice,
        now: Instant,
    ) -> Result<Self, SupportError> {
        Ok(Self {
            url,
            pin: random_pin()?,
            notice,
            failures: 0,
            deadline: now + Duration::from_secs(plan.ttl.into()),
            owner: true,
            guests: Vec::new(),
            plan,
        })
    }

    pub(super) fn id(&self) -> &str {
        &self.plan.id
    }

    pub(super) fn plan(&self) -> &Plan {
        &self.plan
    }

    pub(super) fn url(&self) -> &str {
        &self.url
    }

    pub(super) fn pin(&self) -> &str {
        &self.pin
    }

    pub(super) fn expired(&self, now: Instant) -> bool {
        now >= self.deadline
    }

    pub(super) fn next_deadline(&self) -> Instant {
        self.guests
            .iter()
            .flat_map(|guest| guest.pending.iter().map(|request| request.deadline))
            .fold(self.deadline, Instant::min)
    }

    pub(super) fn snapshot(&self, now: Instant) -> SupportOwnerEvent {
        if self.expired(now) {
            return SupportOwnerEvent::Idle { failed: None };
        }
        let mut waiting: Vec<_> = self
            .guests
            .iter()
            .flat_map(|guest| &guest.pending)
            .filter(|request| request.deadline > now)
            .collect();
        // Every request waits equally long, so this is the order they came in.
        waiting.sort_by_key(|request| request.deadline);
        let pending = waiting
            .into_iter()
            .map(|request| SupportPending {
                request_id: request.id.clone(),
                request: request.ask.clone(),
                expires_in: remaining(request.deadline, now),
            })
            .collect();
        SupportOwnerEvent::Active {
            session_id: self.plan.id.clone(),
            guest_url: self.url.clone(),
            pin: self.pin.clone(),
            permission_mode: self.plan.mode,
            expires_in: remaining(self.deadline, now),
            guest_count: self.guests.len() as u32,
            command_timeout_seconds: self.plan.timeout,
            note: self.plan.note.clone(),
            notice: self.notice,
            pending,
        }
    }

    pub(super) fn expire_pending(&mut self, now: Instant) -> Update {
        let mut update = Update::default();
        for guest in &mut self.guests {
            for request in guest
                .pending
                .extract_if(.., |request| request.deadline <= now)
            {
                update.changed = true;
                update
                    .guests
                    .push((guest.peer, result(request.id, SupportOutcome::Expired)));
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
                && matches!(self.plan.mode, SupportMode::AllowAll)
                && !self.expired(now)
                && !self.guests.is_empty()
            {
                update
                    .guests
                    .push((self.guests[0].peer, self.ready(0, now)));
            }
        }
        update
    }

    /// Guests wait while nobody can see what they do.
    pub(super) fn attend(&mut self, owner: bool, now: Instant) -> Update {
        let mut update = Update::default();
        if self.owner != owner {
            self.owner = owner;
            for (index, guest) in self.guests.iter().enumerate() {
                update.guests.push((guest.peer, self.ready(index, now)));
            }
        }
        update
    }

    fn granted(&self, index: usize) -> bool {
        index == 0 || matches!(self.plan.mode, SupportMode::ApproveEach)
    }

    fn ready(&self, index: usize, now: Instant) -> SupportGuestEvent {
        SupportGuestEvent::Ready {
            permission_mode: self.plan.mode,
            expires_in: remaining(self.deadline, now),
            command_timeout_seconds: self.plan.timeout,
            control_granted: self.granted(index),
            owner_present: self.owner,
        }
    }

    /// Whether this guest's keystrokes may reach the terminal as they are.
    pub(super) fn types(&self, peer: Peer, now: Instant) -> Result<(), SupportError> {
        let first = self.guests.first().is_some_and(|guest| guest.peer == peer);
        if !first || !matches!(self.plan.mode, SupportMode::AllowAll) || self.expired(now) {
            return Err(SupportError::Forbidden);
        }
        if !self.owner {
            return Err(SupportError::Conflict);
        }
        Ok(())
    }

    /// The end of what a guest is writing, for the owner to follow.
    pub(super) fn draft(&self, peer: Peer, text: &str) -> Option<String> {
        let index = self.guests.iter().position(|guest| guest.peer == peer)?;
        self.granted(index).then(|| draft(text))
    }

    pub(super) fn joined(&self, peer: Peer) -> bool {
        self.guests.iter().any(|guest| guest.peer == peer)
    }

    pub(super) fn mode(&self) -> SupportMode {
        self.plan.mode
    }

    pub(super) fn guest(&mut self, peer: Peer, cmd: SupportGuestCommand, now: Instant) -> Update {
        if self.expired(now) {
            let closed = SupportGuestEvent::Closed {
                reason: SupportClose::Expired,
            };
            return Update {
                guests: vec![(peer, closed)],
                ..Update::default()
            };
        }
        let mut update = self.expire_pending(now);
        let index = self.guests.iter().position(|guest| guest.peer == peer);
        let event = match (index, cmd) {
            (Some(_), SupportGuestCommand::Auth { .. }) => Err(SupportError::Conflict),
            (Some(i), SupportGuestCommand::Request { request }) => {
                match self.request(i, request, now) {
                    Ok(Asked::Waits(event)) => Ok(event),
                    Ok(Asked::Runs(run)) => {
                        update.run = Some(run);
                        return update;
                    }
                    Err(code) => Err(code),
                }
            }
            // The host passes these on by itself.
            (Some(_), _) => Err(SupportError::Invalid),
            (None, _) if self.failures >= PIN_FAILURE_LIMIT => Err(SupportError::Unavailable),
            (None, SupportGuestCommand::Auth { pin }) => self.join(peer, pin, now),
            (None, _) => Err(SupportError::Forbidden),
        };
        let event = event.unwrap_or_else(|code| SupportGuestEvent::Error { code });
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
            let remaining = PIN_FAILURE_LIMIT - self.failures;
            if remaining == 0 {
                return Err(SupportError::Unavailable);
            }
            return Ok(SupportGuestEvent::Denied {
                remaining: remaining.into(),
            });
        }
        self.guests.push(Guest {
            peer,
            pending: Vec::new(),
        });
        Ok(self.ready(self.guests.len() - 1, now))
    }

    fn request(
        &mut self,
        index: usize,
        ask: SupportRequest,
        now: Instant,
    ) -> Result<Asked, SupportError> {
        if matches!(&ask, SupportRequest::Run { command } if !plain(command)) {
            return Err(SupportError::Invalid);
        }
        if !self.owner {
            return Err(SupportError::Conflict);
        }
        let granted = self.granted(index);
        let guest = &mut self.guests[index];
        if !granted || guest.pending.len() >= WAITING_LIMIT {
            return Err(SupportError::Busy);
        }
        let request = Request {
            id: random_id()?,
            ask,
            deadline: self
                .deadline
                .min(now + Duration::from_secs(self.plan.timeout.into())),
        };
        if matches!(self.plan.mode, SupportMode::AllowAll) {
            return Ok(Asked::Runs(request.run(guest.peer)));
        }
        let event = SupportGuestEvent::Pending {
            request_id: request.id.clone(),
            expires_in: remaining(request.deadline, now),
        };
        guest.pending.push(request);
        Ok(Asked::Waits(event))
    }

    pub(super) fn decide(
        &mut self,
        cmd: SupportOwnerCommand,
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
        if self.plan.id != session_id || self.expired(now) {
            return Err(SupportError::Conflict);
        }
        // A delayed timer tick must never extend the approval window.
        for guest in &mut self.guests {
            let found = guest
                .pending
                .iter()
                .position(|r| r.id == request_id && r.deadline > now);
            if let Some(request) = found.map(|index| guest.pending.remove(index)) {
                let mut update = Update {
                    changed: true,
                    ..Update::default()
                };
                if approve {
                    update.run = Some(request.run(guest.peer));
                } else {
                    let event = result(request.id, SupportOutcome::Rejected);
                    update.guests.push((guest.peer, event));
                }
                return Ok(update);
            }
        }
        Err(SupportError::Conflict)
    }
}
