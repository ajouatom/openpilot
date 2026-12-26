//! Read-only support information. Optional fields never stand in for a successful reading.
use serde::Serialize;

#[derive(Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SystemSnapshot {
    pub identity: SystemIdentity,
    pub software: SystemSoftware,
    pub connectivity: SystemConnectivity,
    pub runtime: SystemRuntime,
    /// Leaf names only. A missing field without an error is not available on this device.
    pub failed_fields: Vec<String>,
}

#[derive(Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SystemIdentity {
    pub device_type: Option<String>,
    pub dongle_id: Option<String>,
    pub hardware_serial: Option<String>,
    pub position: Option<String>,
    pub imei: Option<String>,
}

#[derive(Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SystemSoftware {
    pub version: Option<String>,
    pub branch: Option<String>,
    pub commit: Option<String>,
    pub commit_date: Option<String>,
    /// Unix seconds from the last successful Git pull.
    pub last_update: Option<String>,
    /// External model selected for this boot, independent of worker readiness.
    pub model: Option<String>,
}

#[derive(Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SystemConnectivity {
    pub ipv4: Option<String>,
    pub carrier: Option<String>,
    pub technology: Option<String>,
    pub state: Option<String>,
    pub sim_state: Option<String>,
    pub modem_version: Option<String>,
}

#[derive(Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SystemRuntime {
    pub uptime_seconds: Option<u64>,
    /// OS boot time in Unix seconds, independent of telemetry and browser time.
    pub boot_time: Option<u64>,
    pub state: DiagnosticState,
    pub memory_usage_percent: Option<i8>,
    pub free_space_percent: Option<f32>,
    /// Maximum of available CPU sensor readings, in Celsius.
    pub cpu_temp_c: Option<f32>,
}

#[derive(Default, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum DiagnosticState {
    #[default]
    Unavailable,
    Stale,
    Invalid,
    Live,
}
