use super::{RequestId, SettingsSource, failure};
use axum::{
    Extension, Json, extract::rejection::JsonRejection, http::StatusCode, response::Response,
};
#[cfg(feature = "openapi")]
use carrot_protocol::{ApiError, recovery::RecoveryPush};
use carrot_protocol::{ErrorCode, recovery::RecoveryPushPatch};

pub(super) const RECOVERY_PUSH: &str = "/api/v1/recovery/push";

#[cfg_attr(feature = "openapi", utoipa::path(get, path = RECOVERY_PUSH, responses(
    (status = 200, description = "Whether the phone hears of the recovery page at each start", body = RecoveryPush),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn recovery_push(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    if let Some(recovery) = source.recovery.clone() {
        return super::settings::execute(id, move || recovery.push.status(&source.params()?)).await;
    }
    let _ = source;
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = RECOVERY_PUSH, request_body = RecoveryPushPatch, responses(
    (status = 200, description = "The setting as it is now", body = RecoveryPush),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn save_recovery_push(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<RecoveryPushPatch>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return super::invalid_json(id, error),
    };
    #[cfg(unix)]
    if let Some(recovery) = source.recovery.clone() {
        return super::settings::execute(id, move || {
            recovery.push.save(&source.params()?, input.enabled)
        })
        .await;
    }
    let _ = (source, input.enabled);
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}
