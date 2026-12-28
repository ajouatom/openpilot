use super::{RequestId, SettingsSource, Streams};
use axum::{Extension, response::Response};
#[cfg(feature = "openapi")]
use carrot_protocol::{ApiError, system::SystemSnapshot};

pub(super) const SYSTEM_STATUS: &str = "/api/v1/system/status";

#[cfg_attr(feature = "openapi", utoipa::path(get, path = SYSTEM_STATUS, responses(
    (status = 200, description = "Device information and current diagnostics", body = SystemSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn system_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    Extension(streams): Extension<Streams>,
) -> Response {
    #[cfg(unix)]
    return super::settings::execute(id, move || {
        let params = source.params()?;
        Ok(crate::system::snapshot(
            &params,
            source.state_root.as_deref(),
            source.system.as_ref(),
            source.network.as_ref(),
            &streams.telemetry,
        ))
    })
    .await;
    #[cfg(not(unix))]
    {
        let _ = (source, streams);
        super::failure(
            id,
            axum::http::StatusCode::SERVICE_UNAVAILABLE,
            carrot_protocol::ErrorCode::Unavailable,
        )
    }
}
