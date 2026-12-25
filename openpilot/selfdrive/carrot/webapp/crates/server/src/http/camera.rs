use super::{RequestId, failure, invalid_json};
use crate::camera::{Camera, CameraAction};
use axum::{
    Extension, Json,
    extract::rejection::JsonRejection,
    http::StatusCode,
    response::{IntoResponse, Response},
};
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::camera::CameraReceipt;
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    camera::{CameraReport, CameraStatus},
};
use carrot_protocol::{
    ErrorCode,
    camera::{CameraControl, CameraMetrics, CameraRequest, CameraSend},
};

pub const CAMERA_TEST: &str = "/api/v1/drive/diagnostics";
pub(super) const CAMERA_REPORT: &str = "/api/v1/drive/diagnostics/report";
pub(super) const CAMERA_SEND: &str = "/api/v1/drive/diagnostics/send";

fn unavailable(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = CAMERA_TEST, responses(
    (status = 200, description = "Camera and signaling observations", body = CameraStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_camera_status(
    Extension(id): Extension<RequestId>,
    Extension(camera): Extension<Option<Camera>>,
) -> Response {
    let Some(camera) = camera else {
        return unavailable(id);
    };
    Json(camera.probe.run(CameraAction::Status).await).into_response()
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = CAMERA_TEST, request_body = CameraRequest, responses(
    (status = 200, description = "Start or stop the shared observation window", body = CameraStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn control_camera_test(
    Extension(id): Extension<RequestId>,
    Extension(camera): Extension<Option<Camera>>,
    body: Result<Json<CameraRequest>, JsonRejection>,
) -> Response {
    let Some(camera) = camera else {
        return unavailable(id);
    };
    let action = match body {
        Ok(Json(request)) => match request.action {
            CameraControl::Start => CameraAction::Start,
            CameraControl::Stop => CameraAction::Stop,
        },
        Err(error) => return invalid_json(id, error),
    };
    Json(camera.probe.run(action).await).into_response()
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = CAMERA_REPORT, request_body = CameraMetrics, responses(
    (status = 200, description = "Preview the exact snapshot before downloading or sending", body = CameraReport),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn create_camera_report(
    Extension(id): Extension<RequestId>,
    Extension(camera): Extension<Option<Camera>>,
    body: Result<Json<CameraMetrics>, JsonRejection>,
) -> Response {
    let Some(camera) = camera else {
        return unavailable(id);
    };
    let metrics = match body {
        Ok(Json(value)) => value,
        Err(error) => return invalid_json(id, error),
    };
    if metrics.dropped > metrics.frames || (metrics.width == 0) != (metrics.height == 0) {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    }
    match camera.preview(metrics).await {
        Some(report) => Json(report).into_response(),
        None => unavailable(id),
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = CAMERA_SEND, request_body = CameraSend, responses(
    (status = 200, description = "Receiver acknowledged the attachment", body = CameraReceipt),
    (status = 404, description = "Preview expired or consumed", body = ApiError, content_type = "application/problem+json"),
    (status = 409, description = "A delivery is in progress", body = ApiError, content_type = "application/problem+json"),
    (status = 502, description = "Missing receipt or failed delivery", body = ApiError, content_type = "application/problem+json"),
    (status = 504, description = "Delivery not confirmed before deadline", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn send_camera_report(
    Extension(id): Extension<RequestId>,
    Extension(camera): Extension<Option<Camera>>,
    body: Result<Json<CameraSend>, JsonRejection>,
) -> Response {
    let Some(camera) = camera.filter(Camera::can_send) else {
        return unavailable(id);
    };
    let key = match body {
        Ok(Json(request)) => request.id,
        Err(error) => return invalid_json(id, error),
    };
    if key.len() != 32
        || !key
            .bytes()
            .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
    {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    }
    #[cfg(unix)]
    {
        use crate::camera::{DeliveryError, SendError};
        match camera.send(&key).await {
            Ok(()) => Json(CameraReceipt { sent: true }).into_response(),
            Err(SendError::Missing) => failure(id, StatusCode::NOT_FOUND, ErrorCode::NotFound),
            Err(SendError::Unavailable) => unavailable(id),
            Err(SendError::Delivery(DeliveryError::Busy)) => {
                failure(id, StatusCode::CONFLICT, ErrorCode::Conflict)
            }
            Err(SendError::Delivery(DeliveryError::Timeout)) => {
                failure(id, StatusCode::GATEWAY_TIMEOUT, ErrorCode::Unavailable)
            }
            Err(SendError::Delivery(DeliveryError::Failed)) => {
                failure(id, StatusCode::BAD_GATEWAY, ErrorCode::Unavailable)
            }
        }
    }
    #[cfg(not(unix))]
    {
        let _ = camera;
        unavailable(id)
    }
}
