use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct VehicleSnapshot {
    pub selected: Option<String>,
    pub fingerprint: Option<String>,
    pub restart_required: Option<bool>,
    pub version: Option<String>,
    pub vehicles: Vec<VehicleOption>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct VehicleOption {
    pub name: String,
    /// A native document name may be visible without a manual selection mapping.
    pub platform: Option<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct VehiclePatch {
    pub name: String,
    pub version: String,
}
