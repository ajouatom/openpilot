//! Fixed console reads, reviewed tmux output and browser clock reconciliation.
use serde::{Deserialize, Serialize};

#[derive(Debug, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum DiagnosticCommand {
    GitStatus,
    GitBranch,
    GitLog,
    GitDiff,
    Uptime,
    Disk,
    Memory,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct DiagnosticRequest {
    pub command: DiagnosticCommand,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DiagnosticDocument {
    pub content: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct TmuxPreview {
    pub content: String,
    pub ticket: String,
    /// Public origin only. A capture can still be saved without an upload destination.
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub target: Option<String>,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct TmuxConfirmation {
    pub ticket: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct TmuxReceipt {
    pub bytes: usize,
    pub sent: bool,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct ClockRequest {
    pub epoch_ms: u64,
    pub timezone: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ClockStatus {
    pub epoch_ms: u64,
    pub threshold_sec: u32,
    pub timezone_changed: bool,
    pub time_changed: bool,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub failed_step: Option<String>,
}
