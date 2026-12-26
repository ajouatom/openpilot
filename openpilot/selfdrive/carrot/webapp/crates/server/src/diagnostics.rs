//! Only the host can opt into local commands and clock changes. No browser-supplied
//! command line, path, upload URL or log contents cross this boundary.
mod capture;
mod clock;
mod redact;

use crate::upload::Uploads;
use capture::{Capture, MAX_CAPTURE_BYTES};
use carrot_protocol::{
    ErrorCode,
    diagnostics::{DiagnosticCommand, DiagnosticDocument, TmuxPreview, TmuxReceipt},
};
use clock::Clock;
use std::{
    path::PathBuf,
    sync::Mutex,
    time::{Duration, Instant},
};

pub(crate) use redact::{egpu, masked};

pub struct Diagnostics {
    capture: Capture,
    pub(crate) clock: Clock,
    preview: Mutex<Option<Preview>>,
    console: Mutex<()>,
}

struct Preview {
    ticket: String,
    created: Instant,
    content: String,
    revision: Option<String>,
}

impl Diagnostics {
    pub fn device(checkout: PathBuf, media: PathBuf) -> Self {
        Self::new(Capture::device(checkout, media), Clock::device())
    }

    pub fn trial(root: PathBuf) -> Self {
        Self::new(Capture::trial(root.clone()), Clock::trial(root))
    }

    fn new(capture: Capture, clock: Clock) -> Self {
        Self {
            capture,
            clock,
            preview: Mutex::default(),
            console: Mutex::default(),
        }
    }

    pub(crate) fn run(&self, command: DiagnosticCommand) -> Result<DiagnosticDocument, ErrorCode> {
        let _slot = self.console.try_lock().map_err(|_| ErrorCode::Conflict)?;
        let content = masked(&self.capture.console(command)?);
        Ok(DiagnosticDocument { content })
    }

    fn tmux_text(raw: &str) -> Result<String, ErrorCode> {
        let content = masked(raw);
        if content.trim().is_empty() || content.len() > MAX_CAPTURE_BYTES {
            return Err(ErrorCode::Unavailable);
        }
        Ok(content)
    }

    pub(crate) fn saved_tmux(&self) -> Result<String, ErrorCode> {
        // Older device writers may have left unfiltered output in tmux.log.
        Self::tmux_text(&self.capture.saved()?)
    }

    pub(crate) fn preview(&self, uploads: Option<&Uploads>) -> Result<TmuxPreview, ErrorCode> {
        let mut latest = self.preview.try_lock().map_err(|_| ErrorCode::Conflict)?;
        let content = Self::tmux_text(&self.capture.tmux()?)?;
        let (target, revision) = uploads.and_then(|u| u.tmux_target().ok()).unzip();
        let ticket = crate::confirmation_ticket()?;
        *latest = Some(Preview {
            ticket: ticket.clone(),
            created: Instant::now(),
            content: content.clone(),
            revision,
        });
        Ok(TmuxPreview {
            ticket,
            content,
            target,
        })
    }

    /// Keep just the last masked preview. A send consumes its destination before
    /// contacting the server, even if the final receipt is lost.
    pub(crate) fn confirm(
        &self,
        ticket: &str,
        send: Option<(&Uploads, u64)>,
    ) -> Result<TmuxReceipt, ErrorCode> {
        let mut latest = self.preview.try_lock().map_err(|_| ErrorCode::Conflict)?;
        let plan = latest
            .as_mut()
            .filter(|plan| {
                plan.ticket == ticket && plan.created.elapsed() < Duration::from_secs(300)
            })
            .ok_or(ErrorCode::Conflict)?;
        let bytes = plan.content.len();
        if let Some((uploads, request_id)) = send {
            let revision = plan.revision.take().ok_or(ErrorCode::Conflict)?;
            uploads.send_tmux(request_id, ticket, &revision, plan.content.as_bytes())?;
        } else {
            self.capture.save(plan.content.as_bytes())?;
        }
        Ok(TmuxReceipt {
            bytes,
            sent: send.is_some(),
        })
    }
}
