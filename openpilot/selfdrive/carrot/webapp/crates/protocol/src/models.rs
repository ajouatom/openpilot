use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelSnapshot {
    pub external: ModelGroup,
    pub internal: ModelGroup,
    /// The model a Jetson runs. `default` follows the external one.
    pub jetson: ModelGroup,
    pub internal_failed: bool,
    pub jetson_fresh: bool,
    pub gpu: Option<GpuStatus>,
    /// Absent when no external host has been involved.
    pub jetlink: Option<JetlinkStatus>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelGroup {
    /// Selection frozen for this boot. This does not attest runtime readiness.
    pub current: Option<String>,
    pub pending: String,
    pub options: Vec<ModelChoice>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelChoice {
    pub id: String,
    pub name: String,
    pub noo: bool,
    pub jetson_only: bool,
    pub size: Option<u64>,
    /// Full-sized local file only. Validation and loading belong to modeld.
    pub downloaded: bool,
    pub partial_bytes: u64,
    pub jetson_bytes: Option<u64>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GpuStatus {
    /// Remembered across boots. It does not say that the hardware is attached now.
    pub seen: Option<bool>,
    /// Last USB check by modeld in this drive session. Cleared between sessions.
    pub connected: Option<bool>,
    pub active: Option<bool>,
    pub loading: Option<bool>,
    pub phase: Option<String>,
    pub model: Option<String>,
    pub downloaded_bytes: Option<u64>,
    pub total_bytes: Option<u64>,
    pub blocked: bool,
    pub failure_phase: Option<String>,
    pub retry_pending: bool,
    /// Present only for a matching failure that can be queued for next boot.
    pub retry_key: Option<String>,
    /// Stable code for why delivery or the runtime failed.
    pub error: Option<String>,
    /// Seconds until the installer tries the network again.
    pub retry_seconds: Option<u32>,
    pub block: Option<ModelBlock>,
    /// Present only while the link supervisor's report is current.
    pub recovery: Option<GpuRecovery>,
}

#[derive(Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum ModelBlock {
    /// The next full reboot repeats verification on its own.
    Restart,
    Verify,
    /// No matching evidence, so it cannot be cleared here.
    Unknown,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GpuRecovery {
    /// waiting, recovering, ready or stopped.
    pub state: String,
    pub reason: Option<String>,
    pub attempts: Option<u32>,
    pub limit: Option<u32>,
    pub retry_seconds: Option<u32>,
}

#[derive(Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum JetlinkHost {
    Jetson,
    Mac,
    Ios,
    Android,
    Other,
}

#[derive(Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum JetlinkSeverity {
    Ok,
    Warning,
    Error,
    Unknown,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct JetlinkUpdate {
    /// checking, waiting_internet, downloading, verifying or failed.
    pub state: String,
    pub fraction: Option<f64>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct JetlinkStatus {
    pub host: JetlinkHost,
    pub state: String,
    pub severity: JetlinkSeverity,
    /// Connection or preparation step, when one is current.
    pub stage: Option<String>,
    /// Stable code when comma could not hand its USB port to the host.
    pub usb_block: Option<String>,
    /// Redacted text reported by the host or driver.
    pub detail: Option<String>,
    pub update: Option<JetlinkUpdate>,
    pub addresses: Vec<String>,
    pub temperature: Option<f64>,
    pub active: bool,
    /// Whether the host's health report is current.
    pub fresh: bool,
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum ModelKind {
    Internal,
    External,
    Jetson,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelSelection {
    pub kind: ModelKind,
    pub id: String,
    /// Previously displayed pending ID for this group.
    pub expected: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelRetry {
    pub key: String,
}
