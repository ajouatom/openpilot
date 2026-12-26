//! Browser-facing wire types. No device, HTTP framework or storage dependencies.
pub mod assistant;
pub mod backup;
pub mod bluetooth;
pub mod commands;
pub mod dashcam;
pub mod destination;
pub mod diagnostics;
pub mod drive;
pub mod intro;
pub mod jobs;
pub mod lifecycle;
pub mod mapbox;
pub mod models;
pub mod obd;
pub mod pairing;
pub mod popular;
pub mod power;
pub mod preferences;
pub mod profiles;
pub mod recovery;
pub mod research;
pub mod settings;
pub mod sound;
pub mod ssh;
pub mod stock;
pub mod stream;
pub mod support;
pub mod system;
pub mod terminal;
pub mod update;
pub mod upload;
pub mod vehicle;
use serde::{Deserialize, Serialize};

pub const API_VERSION: &str = env!("CARGO_PKG_VERSION");
pub const PROTOCOL_VERSION: u16 = match u16::from_str_radix(env!("CARGO_PKG_VERSION_MAJOR"), 10) {
    Ok(major) => major,
    Err(_) => panic!("protocol major version must fit u16"),
};

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct Health {
    pub server_build_id: String,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct Capabilities {
    pub protocol_version: u16,
    pub server_build_id: String,
    /// Operations available on this server.
    pub supported_features: Vec<String>,
}

#[derive(Debug, Serialize, Deserialize, PartialEq, Eq)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ErrorCode {
    InvalidRequest,
    Forbidden,
    NotFound,
    MethodNotAllowed,
    UnknownToolAction,
    Unavailable,
    PartialFailure,
    Conflict,
    NotCancelable,
}

#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ApiError {
    #[serde(rename = "type")]
    pub problem_type: String,
    pub title: String,
    pub status: u16,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
    pub code: ErrorCode,
    /// Server-generated correlation ID, scoped to this process.
    pub request_id: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub result: Option<ApplyResult>,
}

/// Only confirmed keys. Re-read settings before retrying any unconfirmed key.
#[derive(Serialize, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct ApplyResult {
    pub applied: Vec<String>,
    pub failed: Vec<String>,
    pub incomplete: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub history_failed: bool,
}
