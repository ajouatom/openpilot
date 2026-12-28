use super::{RequestId, SettingsSource, failure, invalid_json};
#[cfg(target_os = "linux")]
use axum::response::IntoResponse;
use axum::{
    Extension, Json, extract::rejection::JsonRejection, http::StatusCode, response::Response,
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
#[cfg(feature = "openapi")]
use carrot_protocol::obd::{ObdReply, ObdStatus};
use carrot_protocol::{
    ErrorCode,
    obd::{ObdRequest, ObdWatch},
};

pub(super) const OBD: &str = "/api/v1/obd";
pub(super) const OBD_WATCH: &str = "/api/v1/obd/watch";
pub(super) const OBD_REQUEST: &str = "/api/v1/obd/request";

#[cfg(target_os = "linux")]
impl SettingsSource {
    pub(super) async fn obd_params(&self) -> Option<carrot_platform::Params> {
        let source = self.clone();
        tokio::task::spawn_blocking(move || source.params().ok())
            .await
            .ok()
            .flatten()
    }
}

fn unavailable(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg(target_os = "linux")]
fn respond<T: serde::Serialize>(id: RequestId, result: Result<T, crate::obd::Failure>) -> Response {
    use crate::obd::Failure;
    match result {
        Ok(status) => Json(status).into_response(),
        Err(Failure::Invalid) => failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest),
        Err(Failure::Conflict) => failure(id, StatusCode::CONFLICT, ErrorCode::Conflict),
        Err(Failure::Timeout) => failure(id, StatusCode::GATEWAY_TIMEOUT, ErrorCode::Unavailable),
        Err(Failure::Missing | Failure::Unavailable) => unavailable(id),
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = OBD, responses(
    (status = 200, description = "Latest daemon snapshot and available diagnostic reads", body = ObdStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn obd_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(target_os = "linux")]
    if let Some(service) = source.obd.as_ref()
        && let Some(params) = source.obd_params().await
    {
        return respond(id, service.status(params).await);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = source;
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = OBD_WATCH, request_body = ObdWatch, responses(
    (status = 200, description = "Renew or release this view's ECU watch", body = ObdStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn watch_obd_ecu(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<ObdWatch>, JsonRejection>,
) -> Response {
    let input = match body {
        Ok(Json(input)) => input,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(target_os = "linux")]
    if let Some(service) = source.obd.as_ref().filter(|o| o.writable())
        && let Some(params) = source.obd_params().await
    {
        return respond(id, service.watch(params, input).await);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = (source, input);
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = OBD_REQUEST, request_body = ObdRequest, responses(
    (status = 200, description = "Response to one supported diagnostic read", body = ObdReply),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn request_obd_read(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<ObdRequest>, JsonRejection>,
) -> Response {
    let input = match body {
        Ok(Json(input)) => input,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(target_os = "linux")]
    if let Some(service) = source.obd.as_ref().filter(|o| o.writable())
        && let Some(params) = source.obd_params().await
    {
        return respond(id, service.ask(params, input).await);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = (source, input);
    unavailable(id)
}
