//! The host supplies the recording tree independently of the writable web state.
#[cfg(target_os = "linux")]
mod media;
#[cfg(unix)]
mod sources;

use std::path::PathBuf;
#[cfg(unix)]
use {
    carrot_platform::{
        StateFile, StateFiles,
        dashcam::{Catalog, Error, valid_segment},
    },
    carrot_protocol::{ErrorCode, dashcam::*},
    std::{
        sync::Arc,
        time::{SystemTime, UNIX_EPOCH},
    },
    tokio::sync::Mutex,
};

#[derive(Clone)]
pub struct Dashcam {
    #[cfg(unix)]
    catalog: Arc<Mutex<Catalog>>,
    state: Option<PathBuf>,
    writable: bool,
    #[cfg(target_os = "linux")]
    media: Option<Arc<media::Media>>,
}

impl Dashcam {
    pub(crate) fn recent_enabled(&self, write: bool) -> bool {
        self.state.is_some() && (!write || self.writable)
    }

    pub(crate) fn media_enabled(&self) -> bool {
        #[cfg(target_os = "linux")]
        return self.media.is_some();
        #[cfg(not(target_os = "linux"))]
        false
    }
}

#[cfg(unix)]
impl Dashcam {
    pub fn new(realdata: PathBuf) -> Self {
        Self {
            catalog: Arc::new(Mutex::new(Catalog::new(realdata))),
            state: None,
            writable: false,
            #[cfg(target_os = "linux")]
            media: None,
        }
    }

    pub fn with_recent(mut self, data_root: PathBuf, writable: bool) -> Self {
        self.state = Some(data_root);
        self.writable = writable;
        self
    }

    #[cfg(target_os = "linux")]
    pub fn with_ffmpeg(mut self, executable: PathBuf) -> Self {
        self.media = Some(Arc::new(media::Media::new(executable)));
        self
    }

    // Queue for the catalog asynchronously. Never hold it across media conversion.
    pub(crate) async fn lookup<T: Send + 'static>(
        &self,
        work: impl FnOnce(&mut Catalog) -> Result<T, Error> + Send + 'static,
    ) -> Result<T, ErrorCode> {
        let mut catalog = self.catalog.clone().lock_owned().await;
        tokio::task::spawn_blocking(move || work(&mut catalog))
            .await
            .map_err(|_| ErrorCode::Unavailable)?
            .map_err(|error| match error {
                Error::Invalid => ErrorCode::InvalidRequest,
                Error::Missing => ErrorCode::NotFound,
                Error::Unavailable => ErrorCode::Unavailable,
            })
    }

    pub(crate) async fn routes(
        &self,
        offset: usize,
        limit: usize,
    ) -> Result<DashcamRoutes, ErrorCode> {
        let page = self
            .lookup(move |catalog| catalog.routes(offset, limit))
            .await?;
        Ok(DashcamRoutes {
            revision: page.revision,
            total: page.total,
            items: page
                .items
                .into_iter()
                .map(|r| DashcamRoute {
                    route: r.route,
                    count: r.count,
                    start: r.start,
                    end: r.end,
                    cover: r.cover,
                    video: r.video,
                })
                .collect(),
        })
    }

    pub(crate) async fn segments(
        &self,
        route: String,
        offset: usize,
        limit: usize,
        desc: bool,
    ) -> Result<DashcamSegments, ErrorCode> {
        let page = self
            .lookup(move |catalog| catalog.segments(&route, offset, limit, desc))
            .await?;
        Ok(DashcamSegments {
            revision: page.revision,
            total: page.total,
            items: page
                .items
                .into_iter()
                .map(|s| DashcamSegment {
                    segment: s.segment,
                    index: s.index,
                    start: s.start,
                    end: s.end,
                    video: s.video,
                })
                .collect(),
        })
    }

    pub(crate) fn recent(&self) -> Result<DashcamRecent, ErrorCode> {
        let root = self.state.as_ref().ok_or(ErrorCode::Unavailable)?;
        let bytes = StateFiles::read_only(root)
            .and_then(|files| files.read(StateFile::DashcamRead))
            .map_err(|_| ErrorCode::Unavailable)?;
        #[derive(serde::Deserialize)]
        struct Saved {
            #[serde(rename = "recentSegment")]
            segment: String,
        }
        let segment = bytes
            .and_then(|v| serde_json::from_slice::<Saved>(&v).ok())
            .map(|s| s.segment)
            .filter(|s| valid_segment(s))
            .unwrap_or_default();
        Ok(DashcamRecent { segment })
    }

    pub(crate) async fn mark(&self, recent: DashcamRecent) -> Result<DashcamRecent, ErrorCode> {
        let root = self
            .state
            .clone()
            .filter(|_| self.writable)
            .ok_or(ErrorCode::Unavailable)?;
        self.lookup(move |catalog| {
            if !catalog.contains(&recent.segment)? {
                return Err(Error::Missing);
            }
            let now = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_err(|_| Error::Unavailable)?;
            let payload = serde_json::json!({
                "version": 1, "recentSegment": recent.segment, "updatedAt": now.as_secs(),
            });
            StateFiles::open(&root)
                .and_then(|files| {
                    files.write(StateFile::DashcamRead, payload.to_string().as_bytes())
                })
                .map_err(|_| Error::Unavailable)?;
            Ok(recent)
        })
        .await
    }

    #[cfg(target_os = "linux")]
    pub(crate) async fn image(
        &self,
        segment: String,
        preview: bool,
    ) -> Result<axum::body::Bytes, ErrorCode> {
        let media = self.media.as_ref().ok_or(ErrorCode::Unavailable)?;
        let video = self.lookup(move |catalog| catalog.video(&segment)).await?;
        media
            .render(video.file, video.mp4, preview)
            .await
            .map_err(|err| match err {
                media::Error::Missing => ErrorCode::NotFound,
                media::Error::Busy | media::Error::Unavailable => ErrorCode::Unavailable,
            })
    }
}
