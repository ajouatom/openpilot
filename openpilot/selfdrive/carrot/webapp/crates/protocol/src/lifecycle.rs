use serde::Serialize;

/// Public registration messages never contain receiver text or host errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum HeartbeatMessage {
    Registered,
    InvalidRegistration,
    RequestFailed,
    Rejected,
    InvalidResponse,
}

/// Last completed registration. All fields are null before the first attempt.
#[derive(Clone, Default, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct HeartbeatStatus {
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub ok: Option<bool>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub checked_at: Option<u64>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub message: Option<HeartbeatMessage>,
    /// Cached IPv4 for that attempt. Null if no address was available.
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub local_ip: Option<String>,
}
