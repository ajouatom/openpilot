//! Read-only update comparison. Branches are display names, never remote URLs.
use serde::Serialize;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum UpdateState {
    Current,
    Available,
    Ahead,
    Diverged,
    Detached,
    NoUpstream,
    Offline,
    /// The available history cannot prove the relationship between the tips.
    Incomplete,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GitCommit {
    pub hash: String,
    pub message: String,
    /// ISO 8601 with the committer's offset. Preserve the Git calendar date.
    pub committed_at: String,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GitBranch {
    pub name: String,
    pub hash: String,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct UpdateReport {
    pub state: UpdateState,
    /// Unix seconds of the last explicit check. Absent for local refs only.
    pub checked_at: Option<u64>,
    pub branch: Option<String>,
    pub upstream: Option<String>,
    pub head: String,
    pub version: Option<String>,
    pub target: Option<String>,
    pub target_version: Option<String>,
    /// Exact incoming count when known, independent of the preview length.
    pub pending_count: Option<u32>,
    pub changes: Vec<GitCommit>,
    pub branches: Vec<GitBranch>,
    pub history: Vec<GitCommit>,
    pub shallow: bool,
}
