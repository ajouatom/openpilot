//! Two-step confirmation for host-owned power requests, settings resets and media cleanup.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum PowerAction {
    Reboot,
    Shutdown,
    CompileRestart,
    RebuildAll,
    ResetSettings,
    /// Stock device action, including learned parameters and the onroad cycle.
    ResetCalibration,
    /// Carrot Tools and assistant action. Keep all driving adaptations.
    ResetCameraCalibration,
    DeleteVideos,
    DeleteLogs,
    /// Factory reset. The device asks again on its own screen after the reboot.
    Uninstall,
    /// Restart the external computer's link, or give a failed USB GPU another chance.
    RestartGpu,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct PowerRequest {
    pub action: PowerAction,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct PowerPreview {
    pub action: PowerAction,
    pub ticket: String,
    pub count: u32,
    pub skipped: u32,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct PowerConfirmation {
    pub action: PowerAction,
    pub ticket: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct PowerReceipt {
    pub action: PowerAction,
    /// Eligible targets or planned writes. Excluded targets are counted separately.
    pub count: u32,
    pub skipped: u32,
    pub applied: u32,
    /// The manager request was published. Device shutdown or restart is not observable here.
    pub requested: bool,
}
