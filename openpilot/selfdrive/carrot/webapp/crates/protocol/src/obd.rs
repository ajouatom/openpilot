//! Normal snapshots never claim or release an ECU watch.
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ObdEcu {
    pub ecu: String,
    pub name: String,
    pub dids: Vec<String>,
}

#[derive(Debug, Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ObdDid {
    pub did: String,
    pub hex: String,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub age: Option<f64>,
}

#[derive(Debug, Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ObdTire {
    pub psi: f64,
    pub temperature: f64,
}

#[derive(Debug, Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ObdStatus {
    /// Selected dongle. Empty if none was chosen.
    pub address: String,
    pub onroad: bool,
    pub running: bool,
    pub connected: bool,
    pub profile: String,
    pub state: String,
    pub dongle: String,
    pub last_error: String,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub qps: Option<f64>,
    pub values: BTreeMap<String, f64>,
    pub cells: Vec<Option<f64>>,
    pub temperatures: Vec<Option<f64>>,
    pub deterioration: Vec<Option<f64>>,
    pub tires: Vec<ObdTire>,
    pub ecus: Vec<ObdEcu>,
    pub ident: Vec<String>,
    pub quick_ident: Vec<String>,
    pub mode01: String,
    pub watching: String,
    pub rows: Vec<ObdDid>,
}

#[derive(Debug, Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ObdReply {
    pub ok: bool,
    pub hex: String,
    pub error: String,
}

#[derive(Debug, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct ObdRequest {
    pub ecu: String,
    /// One supported diagnostic read in uppercase hexadecimal.
    pub req: String,
}

#[derive(Debug, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct ObdWatch {
    /// Empty releases this view’s watch only.
    pub ecu: String,
    /// Random per-view identifier. Never used as a path.
    pub owner: String,
}
