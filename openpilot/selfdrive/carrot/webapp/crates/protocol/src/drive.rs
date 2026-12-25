//! Drive controls and the state of the camera video.
use serde::{Deserialize, Serialize};

/// Why the road video of this socket is or is not moving.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "camelCase")]
pub enum RoadVideoStatus {
    /// Carrot Vision is switched off in the settings.
    Disabled,
    /// The ignition is off. The video starts by itself with the next drive.
    Offroad,
    /// The driver camera only: the car is on, so the driving software needs it.
    Onroad,
    Starting,
    /// The vehicle is on, but no camera picture has arrived for a while. Values may
    /// still arrive.
    NoCamera,
    /// The device cannot compress the picture now. Values still arrive.
    NoEncoder,
    Live,
}

/// The only text message of the road video socket. The server repeats it while it
/// has nothing else to send, so a silent socket is a lost one.
#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct RoadVideoEvent {
    pub status: RoadVideoStatus,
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
