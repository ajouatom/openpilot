//! Device-scoped setup. Only an explicit review can submit an installation.
use crate::{backup::BackupRestore, vehicle::VehiclePatch};
use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct IntroState {
    pub completed: bool,
    pub completed_at: u64,
    pub should_show: bool,
    pub reason: String,
    pub revision: String,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum IntroPreset {
    RadarLong,
    CameraLong,
    Stock,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum IntroSetup {
    New {
        vehicle: VehiclePatch,
        preset: IntroPreset,
        hda: Option<bool>,
    },
    Restore {
        backup: BackupRestore,
    },
    Skip {},
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct IntroRequest {
    pub expected_revision: String,
    pub setup: IntroSetup,
}
