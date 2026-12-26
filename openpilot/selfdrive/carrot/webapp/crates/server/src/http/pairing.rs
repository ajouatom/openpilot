use super::{RequestId, SettingsSource, failure};
use axum::{Extension, http::StatusCode, response::Response};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
use carrot_protocol::{ErrorCode, pairing::DevicePairing};

pub(super) const PAIRING: &str = "/api/v1/system/pairing";

/// The same link as the QR code on the device's own pairing screen.
#[cfg_attr(feature = "openapi", utoipa::path(post, path = PAIRING, responses(
    (status = 200, description = "A link to claim the device, or why there is none", body = DevicePairing),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn pair_device(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(target_os = "linux")]
    if let Some(pairing) = source.pairing.clone() {
        use axum::{Json, response::IntoResponse};
        let host = pairing.clone();
        let device = tokio::task::spawn_blocking(move || Ok(host.device(&source.params()?))).await;
        let answer = match device.unwrap_or(Err(ErrorCode::Unavailable)) {
            Ok(Ok(dongle)) => pairing.link(&dongle).await,
            Ok(Err(answer)) => Ok(answer),
            Err(code) => Err(code),
        };
        return match answer {
            Ok(answer) => Json::<DevicePairing>(answer).into_response(),
            Err(code) => super::settings::request_error(id, code),
        };
    }
    let _ = source;
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}
