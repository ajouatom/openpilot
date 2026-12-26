use crate::settings::SettingValue;
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Clone, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct PopularBucket {
    pub value: SettingValue,
    pub count: u32,
}

#[derive(Clone, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct PopularDistribution {
    /// Includes samples outside the ranked subset.
    pub sample: u32,
    pub top_values: Vec<PopularBucket>,
}

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum PopularStatus {
    Ready,
    Stale,
    NoVehicle,
    Unavailable,
}

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum PopularUpload {
    Disabled,
    NotRequested,
    Uploaded,
    Failed,
}

#[derive(Clone, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct PopularValues {
    pub status: PopularStatus,
    /// Unix seconds of the last successful download, zero before the first.
    pub fetched_at: u64,
    pub upload: PopularUpload,
    pub popular_values: BTreeMap<String, PopularDistribution>,
}
