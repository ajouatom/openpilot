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
