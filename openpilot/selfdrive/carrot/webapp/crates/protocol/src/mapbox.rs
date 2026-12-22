//! Only explicit mutations and validation requests can contain raw credentials.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "lowercase")]
pub enum MapboxKey {
    Public,
    Secret,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct MapboxStatus {
    pub configured: bool,
    pub masked: String,
    pub revision: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct MapboxKeys {
    pub public: MapboxStatus,
    pub secret: MapboxStatus,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct MapboxPatch {
    pub key: MapboxKey,
    pub expected: String,
    /// A clear requires explicit null. Omitting the field is an invalid request.
    #[serde(deserialize_with = "Option::deserialize")]
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub token: Option<String>,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct MapboxValidation {
    pub key: MapboxKey,
    /// Omit to check the stored value without exposing it to the browser.
    pub token: Option<String>,
}

#[derive(Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum MapboxCheck {
    Valid,
    FormatOnly,
    Missing,
    Invalid,
    Rejected,
    RateLimited,
    Offline,
    Unavailable,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct MapboxCheckResult {
    pub result: MapboxCheck,
}
