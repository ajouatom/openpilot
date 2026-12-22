use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ModelSnapshot {
    pub external: ModelGroup,
    pub internal: ModelGroup,
    pub internal_failed: bool,
    pub jetson_fresh: bool,
    pub gpu: Option<GpuStatus>,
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
    pub seen: Option<bool>,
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
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum ModelKind {
    Internal,
    External,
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
