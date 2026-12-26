use super::{RequestId, SettingsSource, failure, invalid_json};
#[cfg(target_os = "linux")]
use axum::response::IntoResponse;
use axum::{
    Extension, Json, extract::rejection::JsonRejection, http::StatusCode, response::Response,
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
#[cfg(any(target_os = "linux", feature = "openapi"))]
use carrot_protocol::bluetooth::BluetoothStatus;
use carrot_protocol::{ErrorCode, bluetooth::BluetoothChange};

pub(super) const BLUETOOTH: &str = "/api/v1/bluetooth";

#[cfg(target_os = "linux")]
async fn dongles(source: &SettingsSource) -> Option<std::sync::Arc<carrot_platform::Params>> {
    if source.obd.as_ref()?.writable() {
        source.obd_params().await.map(std::sync::Arc::new)
    } else {
        None
    }
}

fn unavailable(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg(target_os = "linux")]
fn respond(id: RequestId, result: Result<BluetoothStatus, crate::bluetooth::Failure>) -> Response {
    use crate::bluetooth::Failure;
    match result {
        Ok(status) => Json(status).into_response(),
        Err(Failure::Missing) => failure(id, StatusCode::NOT_FOUND, ErrorCode::NotFound),
        Err(Failure::Invalid) => failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest),
        Err(Failure::Conflict) => failure(id, StatusCode::CONFLICT, ErrorCode::Conflict),
        Err(Failure::Unavailable) => unavailable(id),
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = BLUETOOTH, responses(
    (status = 200, description = "Radio, devices, pairing and learning state", body = BluetoothStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn bluetooth_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(target_os = "linux")]
    if let Some(service) = source.bluetooth.as_ref() {
        return respond(id, service.status(dongles(&source).await).await);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = source;
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = BLUETOOTH, request_body = BluetoothChange, responses(
    (status = 200, description = "Change accepted. Inspect pairing state for pending user input.", body = BluetoothStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn change_bluetooth(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<BluetoothChange>, JsonRejection>,
) -> Response {
    let change = match body {
        Ok(Json(change)) => change,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(target_os = "linux")]
    if let Some(service) = source
        .bluetooth
        .as_ref()
        .filter(|service| service.writable())
    {
        return respond(id, service.change(change, dongles(&source).await).await);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = (source, change);
    unavailable(id)
}
