//! Host-scoped observation. Preview and delivery use the same immutable, typed snapshot.
#[cfg(unix)]
mod delivery;
mod probe;

#[cfg(unix)]
pub use delivery::ReportTarget;
#[cfg(not(unix))]
#[derive(Clone)]
pub enum ReportTarget {}

use crate::telemetry::Telemetry;
use carrot_protocol::camera::{CameraMetrics, CameraReport, CameraSnapshot};
use probe::Probe;
use std::{
    collections::VecDeque,
    sync::{Arc, Mutex},
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use tokio::time::Instant;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum CameraAction {
    Start,
    Stop,
    Status,
}

#[derive(Clone)]
pub(crate) struct Camera {
    pub probe: Probe,
    target: Option<ReportTarget>,
    previews: Arc<Mutex<VecDeque<Preview>>>,
}

const MAX_PREVIEWS: usize = 8;
const PREVIEW_TTL: Duration = Duration::from_secs(300);

struct Preview {
    created: Instant,
    id: String,
    bytes: Vec<u8>,
}

#[cfg(unix)]
pub(crate) enum SendError {
    Missing,
    Unavailable,
    Delivery(delivery::DeliveryError),
}

impl Camera {
    pub fn new(telemetry: Telemetry, server: VideoServer, target: Option<ReportTarget>) -> Self {
        Self {
            probe: Probe::new(telemetry, server),
            target,
            previews: Default::default(),
        }
    }

    pub fn can_send(&self) -> bool {
        self.target.is_some()
    }

    pub async fn preview(&self, browser: CameraMetrics) -> Option<CameraReport> {
        let status = self.probe.run(CameraAction::Status).await;
        let report = CameraSnapshot {
            captured_at_ms: SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .ok()?
                .as_millis()
                .try_into()
                .ok()?,
            status,
            browser,
        };
        let mut random = [0; 16];
        getrandom::fill(&mut random).ok()?;
        let id = format!("{:032x}", u128::from_be_bytes(random));
        if self.can_send() {
            let bytes = serde_json::to_vec_pretty(&report).ok()?;
            self.remember(Preview {
                id: id.clone(),
                created: Instant::now(),
                bytes,
            });
        }
        Some(CameraReport { id, report })
    }

    fn remember(&self, preview: Preview) {
        let mut previews = self.previews.lock().unwrap();
        previews.retain(|p| p.created.elapsed() < PREVIEW_TTL);
        if previews.len() == MAX_PREVIEWS {
            previews.pop_front();
        }
        previews.push_back(preview);
    }

    #[cfg(unix)]
    pub async fn send(&self, id: &str) -> Result<(), SendError> {
        let target = self.target.as_ref().ok_or(SendError::Unavailable)?;
        // Claim before I/O. A double tap or a disconnected client cannot silently replay a POST.
        let preview = {
            let mut previews = self.previews.lock().unwrap();
            let index = previews
                .iter()
                .position(|p| p.id == id)
                .ok_or(SendError::Missing)?;
            previews.remove(index).unwrap()
        };
        if preview.created.elapsed() >= PREVIEW_TTL {
            return Err(SendError::Missing);
        }
        if let Err(error) = target.send(preview.bytes.clone()).await {
            self.remember(preview);
            return Err(SendError::Delivery(error));
        }
        Ok(())
    }
}

#[cfg(unix)]
pub(crate) use delivery::DeliveryError;
pub(crate) use probe::VideoServer;
