//! Drive controls and signaling. The browser and the road-camera service exchange media directly.
use serde::{Deserialize, Serialize};

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct DriveStreamOffer {
    /// A receive-only video transceiver and the frame mapping data channel.
    pub sdp: String,
    /// Shared by tabs on one browser. Identifiers are 1–128 ASCII letters, digits
    /// or . _ : - with no leading or trailing hyphen.
    pub device_id: String,
    pub tab_id: String,
    pub attempt_id: String,
    /// Only an explicit handoff may replace another device's stream.
    pub takeover: bool,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "lowercase")]
pub enum DriveStreamAnswerType {
    Answer,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DriveStreamAnswer {
    pub sdp: String,
    #[serde(rename = "type")]
    pub kind: DriveStreamAnswerType,
    pub attempt_id: String,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct RecordingRequest {
    pub enabled: bool,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct RecordingReceipt {
    /// Value read back from ScreenRecord. Actual recording is reported by uiDebug.
    pub requested: bool,
}
