//! Vision diagnostics never carry addresses, identifiers, SDP, process output or video.
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum CameraPhase {
    Idle,
    Running,
    Stopped,
    Expired,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum CameraSignal {
    Unavailable,
    Waiting,
    Invalid,
    Stale,
    Fresh,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct CameraEvent {
    pub elapsed_s: u32,
    pub phase: CameraPhase,
    pub camera: CameraSignal,
    pub signaling: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct CameraStatus {
    pub phase: CameraPhase,
    pub elapsed_s: u32,
    pub camera: CameraSignal,
    /// TCP reachability of the local signaling service. Video decoding is measured separately.
    pub signaling: bool,
    pub events: Vec<CameraEvent>,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum CameraControl {
    Start,
    Stop,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct CameraRequest {
    pub action: CameraControl,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct CameraMetrics {
    pub width: u16,
    pub height: u16,
    pub frames: u32,
    pub dropped: u32,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct CameraSnapshot {
    pub captured_at_ms: u64,
    pub status: CameraStatus,
    pub browser: CameraMetrics,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct CameraReport {
    pub id: String,
    pub report: CameraSnapshot,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct CameraSend {
    pub id: String,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct CameraReceipt {
    pub sent: bool,
}
