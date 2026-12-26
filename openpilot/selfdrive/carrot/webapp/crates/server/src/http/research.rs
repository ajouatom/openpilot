use super::{RequestId, SettingsSource, access::LocalPeer, failure};
use axum::{Extension, http::StatusCode, response::Response};
use carrot_protocol::ErrorCode;
#[cfg(feature = "openapi")]
use carrot_protocol::{ApiError, research::SteeringSummary};

pub(super) const STEERING_SUMMARY: &str = "/api/v1/system/steering-summary";

#[cfg(target_os = "linux")]
async fn permitted(source: &SettingsSource) -> Result<(), ErrorCode> {
    let source = source.clone();
    tokio::task::spawn_blocking(move || crate::research::permitted(&source.params()?))
        .await
        .unwrap_or(Err(ErrorCode::Unavailable))
}

/// Pool the recorded steering comparison for this browser. Nothing is uploaded.
#[cfg_attr(feature = "openapi", utoipa::path(post, path = STEERING_SUMMARY, responses(
    (status = 200, description = "Pooled counts and error totals", body = SteeringSummary),
    (status = 403, description = "Research is off or the request is not from the local network", body = ApiError, content_type = "application/problem+json"),
    (status = 404, description = "No comparison has been recorded", body = ApiError, content_type = "application/problem+json"),
    (status = 409, description = "The ignition is on", body = ApiError, content_type = "application/problem+json"),
    (status = 422, description = "The recorded files are not usable", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn export_steering_summary(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    LocalPeer(local): LocalPeer,
) -> Response {
    if !local {
        return failure(id, StatusCode::FORBIDDEN, ErrorCode::Forbidden);
    }
    #[cfg(target_os = "linux")]
    if let Some(research) = source.research.clone() {
        use super::settings::request_error;
        use axum::{Json, response::IntoResponse};
        if let Err(code) = permitted(&source).await {
            return request_error(id, code);
        }
        let summary = match research.export().await {
            Ok(Some(summary)) => summary,
            Ok(None) => return request_error(id, ErrorCode::NotFound),
            Err(()) => {
                return failure(id, StatusCode::UNPROCESSABLE_ENTITY, ErrorCode::Unavailable);
            }
        };
        // Consent may end or the car may start while the files are read.
        return match permitted(&source).await {
            Ok(()) => Json(summary).into_response(),
            Err(code) => request_error(id, code),
        };
    }
    let _ = source;
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}
