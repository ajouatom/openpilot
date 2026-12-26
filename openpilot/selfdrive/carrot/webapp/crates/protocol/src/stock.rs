//! Stock comma menus are separate from the Carrot catalog and user profiles.
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct StockSnapshot {
    pub identity: BTreeMap<String, String>,
    pub software: BTreeMap<String, String>,
    pub controls: Vec<StockControl>,
    pub calibration: Option<Calibration>,
    pub guide_pages: u8,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct Calibration {
    pub status: String,
    pub pitch: Option<f32>,
    pub yaw: Option<f32>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct StockControl {
    pub key: String,
    pub value: Option<String>,
    pub version: Option<String>,
    pub writable: bool,
    pub confirm: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct StockPatch {
    pub key: String,
    pub value: String,
    pub version: String,
    pub confirmed: bool,
}

#[derive(Clone, Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct StockNetwork {
    pub ipv4: Option<String>,
    pub networks: Vec<WifiNetwork>,
    pub sim_state: Option<String>,
    /// Stored stock choices, shown but never changed here. Null means unreadable or never saved.
    pub hotspot: Option<bool>,
    pub roaming: Option<bool>,
    pub metered: Option<bool>,
    /// Empty when the carrier's APN is chosen automatically.
    pub apn: Option<String>,
}

#[derive(Clone, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct WifiNetwork {
    pub ssid: String,
    pub connected: bool,
    pub security: String,
    pub signal: Option<u8>,
}
