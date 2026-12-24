//! Device destination and short-lived geocoding results.
use serde::{Deserialize, Serialize};

#[derive(Debug, Deserialize, PartialEq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct Destination {
    pub latitude: f64,
    pub longitude: f64,
    pub place_name: String,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DestinationState {
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub destination: Option<Destination>,
    /// Straight line from the device's last position. Null without a usable position.
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub distance_m: Option<f64>,
    pub revision: String,
    pub has_waypoints: bool,
    pub invalid_destination: bool,
    pub key_configured: bool,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct DestinationPatch {
    pub expected: String,
    /// Explicit null clears the current destination and its waypoints.
    #[serde(deserialize_with = "Option::deserialize")]
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub destination: Option<Destination>,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct DestinationSearch {
    pub query: String,
}

#[derive(Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum SearchStatus {
    Ok,
    Missing,
    Rejected,
    RateLimited,
    Offline,
    Unavailable,
}

/// One match. `place_name` is the full label to save as the destination.
#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DestinationPlace {
    pub latitude: f64,
    pub longitude: f64,
    pub place_name: String,
    pub name: String,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub address: Option<String>,
    /// Straight line from the device's last position. Null without a usable position.
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub distance_m: Option<f64>,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct DestinationResults {
    pub status: SearchStatus,
    pub results: Vec<DestinationPlace>,
}
