use super::{RequestId, SettingsSource};
use axum::{Extension, response::Response};
#[cfg(feature = "openapi")]
use carrot_protocol::{ApiError, update::UpdateReport};

pub(super) const UPDATE_STATUS: &str = "/api/v1/system/update";
pub(super) const CHECK_UPDATE: &str = "/api/v1/system/update/check";

#[cfg_attr(feature = "openapi", utoipa::path(get, path = UPDATE_STATUS, responses(
    (status = 200, description = "Local history and last known upstream comparison", body = UpdateReport),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn update_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    report(id, source, false).await
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = CHECK_UPDATE, responses(
    (status = 200, description = "Compare the configured upstream without installing or changing refs", body = UpdateReport),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn check_update(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    report(id, source, true).await
}

async fn report(id: RequestId, source: SettingsSource, refresh: bool) -> Response {
    #[cfg(unix)]
    if let Some(service) = source.updates {
        let requested = std::time::Instant::now();
        let mut reader = service.lock_owned().await;
        return super::settings::execute(id, move || reader.read(refresh, requested)).await;
    }
    #[cfg(not(unix))]
    let _ = (source, refresh);
    super::failure(
        id,
        axum::http::StatusCode::SERVICE_UNAVAILABLE,
        carrot_protocol::ErrorCode::Unavailable,
    )
}
