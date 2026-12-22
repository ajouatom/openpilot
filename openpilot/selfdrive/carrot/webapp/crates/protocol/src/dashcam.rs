//! Identifiers are logger names, never filesystem paths. Times are Unix seconds, zero if unknown.
use serde::{Deserialize, Serialize};

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DashcamRoute {
    pub route: String,
    pub count: usize,
    pub start: u64,
    pub end: u64,
    /// Visible segment to use for the cover image.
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
