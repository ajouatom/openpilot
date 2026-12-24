//! Identifiers are logger names, never filesystem paths. Times are Unix seconds, zero if unknown.
use serde::{Deserialize, Serialize};

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamRoute {
    pub route: String,
    pub count: usize,
    pub start: u64,
    pub end: u64,
    /// First visible segment with a video, for the cover image and for starting playback.
    pub cover: String,
    pub video: bool,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamSegment {
    pub segment: String,
    pub index: u32,
    pub start: u64,
    pub end: u64,
    pub video: bool,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamRoutes {
    pub revision: String,
    pub total: usize,
    pub items: Vec<DashcamRoute>,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamSegments {
    pub revision: String,
    pub total: usize,
    pub items: Vec<DashcamSegment>,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct DashcamRecent {
    /// Empty when no segment is marked.
    pub segment: String,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamDownloadPreview {
    pub selected: usize,
    /// Identifies the exact selection and its available files.
    pub stamp: String,
    pub options: Vec<DashcamDownloadOption>,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamDownloadOption {
    pub kind: DashcamKind,
    pub files: usize,
    pub bytes: u64,
    /// Zero-based indices in catalog order.
    pub missing: Vec<u32>,
}

#[derive(Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum DashcamKind {
    Video,
    Rlog,
    Qlog,
    Front,
    Wide,
    Driver,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum DashcamFormat {
    Mp4,
    Mpegts,
    Hevc,
    Raw,
    Zstd,
    Bzip2,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamFile {
    pub kind: DashcamKind,
    pub format: DashcamFormat,
    pub name: String,
    pub size: u64,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamSources {
    pub segment: String,
    pub index: u32,
    /// Only nonempty files available in this segment. A video need not have a log.
    pub files: Vec<DashcamFile>,
}

/// The id names a particular revision of a file, not a path.
#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ScreenRecording {
    pub id: String,
    pub name: String,
    pub ext: String,
    pub modified: u64,
    pub size: u64,
    /// The writer is active or hasn't finished the movie yet.
    pub active: bool,
    /// Device time since file creation. Only present for a recently writing recorder.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub elapsed_ms: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub duration_ms: Option<u64>,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ScreenRecordings {
    pub revision: String,
    pub total: usize,
    pub items: Vec<ScreenRecording>,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ScreenRecordingInfo {
    pub recording: ScreenRecording,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub width: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub height: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub codec: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fps: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub frames: Option<u32>,
}
