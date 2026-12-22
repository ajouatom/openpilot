use serde::Serialize;

/// Last completed registration. Both fields are null before the first attempt.
#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct HeartbeatStatus {
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub ok: Option<bool>,
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub checked_at: Option<u64>,
}
