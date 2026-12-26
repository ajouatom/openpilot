use serde::{Deserialize, Serialize};

/// Pairing with comma Connect.
#[derive(Debug, Serialize, Deserialize, PartialEq, Eq)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum DevicePairing {
    /// comma Connect is turned off on this device.
    Disabled,
    Paired,
    /// The device has no Dongle ID yet.
    Unregistered,
    /// Whoever opens the link within the hour can claim the device.
    Ready {
        url: String,
    },
}
