//! The screen recorder is independent of realdata and of the ScreenRecord request flag.
#[cfg(unix)]
use {
    carrot_platform::dashcam::{
        mp4,
        recordings::{Entry, Error, Recordings},
    },
    carrot_protocol::{
        ErrorCode,
        dashcam::{ScreenRecording, ScreenRecordingInfo, ScreenRecordings},
    },
    std::{fs::File, sync::Arc},
    tokio::sync::Mutex,
};

#[derive(Clone)]
pub(crate) struct RecordingLibrary {
    pub writable: bool,
    #[cfg(unix)]
    catalog: Arc<Mutex<Recordings>>,
}

#[cfg(unix)]
fn recording(item: Entry) -> ScreenRecording {
    ScreenRecording {
        id: item.id,
        name: item.name,
        modified: item.modified,
        size: item.size,
        ext: item.ext,
        active: item.active,
        elapsed_ms: item.elapsed_ms,
        duration_ms: item.duration_ms,
    }
}

#[cfg(unix)]
impl RecordingLibrary {
    pub(crate) fn new(catalog: Recordings, writable: bool) -> Self {
        Self {
            catalog: Arc::new(Mutex::new(catalog)),
            writable: writable && cfg!(target_os = "linux"),
        }
    }

    // Serialize index changes, but never hold the lock while rendering or streaming.
    async fn lookup<T: Send + 'static>(
        &self,
        work: impl FnOnce(&mut Recordings) -> Result<T, Error> + Send + 'static,
    ) -> Result<T, ErrorCode> {
        let mut catalog = self.catalog.clone().lock_owned().await;
        tokio::task::spawn_blocking(move || work(&mut catalog))
            .await
            .map_err(|_| ErrorCode::Unavailable)?
            .map_err(|err| match err {
                Error::Invalid => ErrorCode::InvalidRequest,
                Error::Missing => ErrorCode::NotFound,
                Error::Conflict => ErrorCode::Conflict,
                Error::Unavailable => ErrorCode::Unavailable,
            })
    }

    pub(crate) async fn page(
        &self,
        offset: usize,
        limit: usize,
        desc: bool,
    ) -> Result<ScreenRecordings, ErrorCode> {
        let page = self
            .lookup(move |catalog| catalog.list(offset, limit, desc))
            .await?;
        Ok(ScreenRecordings {
            revision: page.revision,
            total: page.total,
            items: page.items.into_iter().map(recording).collect(),
        })
    }

    pub(crate) async fn info(&self, id: String) -> Result<ScreenRecordingInfo, ErrorCode> {
        self.lookup(move |catalog| {
            let (mut entry, file) = catalog.open(&id)?;
            let info = if !entry.active && matches!(entry.ext.as_str(), "mp4" | "mov") {
                mp4::inspect(&file).unwrap_or_default()
            } else {
                mp4::Info::default()
            };
            entry.duration_ms = info.duration_ms;
            Ok(ScreenRecordingInfo {
                recording: recording(entry),
                width: info.width,
                height: info.height,
                codec: info.codec,
                fps: info.fps,
                frames: info.frames,
            })
        })
        .await
    }

    pub(crate) async fn file(&self, id: String) -> Result<(Entry, File), ErrorCode> {
        self.lookup(move |catalog| {
            let result = catalog.open(&id)?;
            if result.0.active {
                return Err(Error::Conflict);
            }
            Ok(result)
        })
        .await
    }

    pub(crate) async fn remove(&self, id: String) -> Result<(), ErrorCode> {
        if !self.writable {
            return Err(ErrorCode::Unavailable);
        }
        self.lookup(move |catalog| catalog.remove(&id)).await
    }
}
