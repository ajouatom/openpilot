//! Serialize checks for one checkout. Page visits never contact the remote.
mod git;

use carrot_protocol::{ErrorCode, update::UpdateReport};
use std::{
    path::PathBuf,
    sync::Arc,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::Mutex;

pub(crate) type Reader = Arc<Mutex<Service>>;

pub(crate) fn reader(root: PathBuf) -> Reader {
    Arc::new(Mutex::new(Service { root, cache: None }))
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
            report.checked_at = Some(
                SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map_err(|_| ErrorCode::Unavailable)?
                    .as_secs(),
            );
        }
        self.cache = Some(Snapshot {
            fingerprint,
            finished: Instant::now(),
            report: report.clone(),
        });
        Ok(report)
    }
}
