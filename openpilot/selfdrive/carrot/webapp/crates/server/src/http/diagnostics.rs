#[cfg(feature = "openapi")]
use super::dashcam::Binary;
#[cfg(unix)]
use super::settings::{execute, respond};
use super::{Access, Policy, RequestId, SettingsSource, failure, invalid_json};
use axum::{
    Extension, Json, Router, extract::rejection::JsonRejection, http::StatusCode,
    response::Response, routing::get,
};
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    diagnostics::{ClockStatus, DiagnosticDocument, TmuxPreview, TmuxReceipt},
    lifecycle::HeartbeatStatus,
};
use carrot_protocol::{
    ErrorCode,
    diagnostics::{ClockRequest, DiagnosticRequest, TmuxConfirmation},
};

pub(super) const HEARTBEAT_STATUS: &str = "/api/v1/system/heartbeat";
pub(super) const DIAGNOSTIC_REPORT: &str = "/api/v1/diagnostics/report";
pub(super) const EGPU_REPORT: &str = "/api/v1/diagnostics/egpu";
pub(super) const DIAGNOSTIC_CONSOLE: &str = "/api/v1/diagnostics/console";
pub(super) const TMUX_CAPTURE: &str = "/api/v1/diagnostics/tmux";
pub(super) const TMUX_DOWNLOAD: &str = "/api/v1/diagnostics/tmux/download";
pub(super) const TMUX_SAVE: &str = "/api/v1/diagnostics/tmux/save";
pub(super) const TMUX_SEND: &str = "/api/v1/diagnostics/tmux/send";
pub(super) const DEVICE_CLOCK: &str = "/api/v1/diagnostics/clock";

pub(super) fn legacy_routes(access: &Access) -> Router {
    Router::new().route(
        "/download/tmux.log",
        access.guard(Policy::Read, get(download_tmux)),
    )
}

#[cfg(unix)]
impl SettingsSource {
    fn tools(&self) -> Result<&super::Diagnostics, ErrorCode> {
        self.diagnostics.as_deref().ok_or(ErrorCode::Unavailable)
    }
}

#[cfg(not(unix))]
fn unsupported(id: RequestId, _: impl Sized) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = HEARTBEAT_STATUS, responses(
    (status = 200, description = "Last registration result, message code, local IPv4 and Unix time in seconds", body = HeartbeatStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn heartbeat_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return respond(
        id,
        source
            .heartbeat
            .as_ref()
            .map(|service| service.status())
            .ok_or(ErrorCode::Unavailable),
    );
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DIAGNOSTIC_REPORT, responses(
    (status = 200, description = "Allowlisted health summary without identifiers or console contents", body = DiagnosticDocument),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn diagnostic_report(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    Extension(streams): Extension<super::Streams>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        crate::system::report(
            &source.params()?,
            source.system.as_ref(),
            &streams.telemetry,
        )
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, streams))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = EGPU_REPORT, responses(
    (status = 200, description = "Redacted failure report for the installed eGPU model", body = Object),
    (status = 404, description = "No matching failure", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn egpu_report(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    {
        use axum::http::{HeaderValue, header::CONTENT_DISPOSITION};
        use carrot_platform::ReadError;
        let mut response = execute(id, move || {
            source
                .models
                .ok_or(ErrorCode::Unavailable)?
                .egpu_report()
                .map(crate::diagnostics::egpu)
                .map_err(|error| match error {
                    ReadError::MissingFile => ErrorCode::NotFound,
                    _ => ErrorCode::Unavailable,
                })
        })
        .await;
        if response.status().is_success() {
            response.headers_mut().insert(
                CONTENT_DISPOSITION,
                HeaderValue::from_static("attachment; filename=\"egpu-diagnostics.json\""),
            );
        }
        response
    }
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = DIAGNOSTIC_CONSOLE, request_body = DiagnosticRequest, responses(
    (status = 200, description = "Output of a fixed read-only command", body = DiagnosticDocument),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn run_diagnostic(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<DiagnosticRequest>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.tools()?.run(input.command)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = TMUX_CAPTURE, responses(
    (status = 200, description = "Masked capture for explicit review", body = TmuxPreview),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn capture_tmux(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || source.tools()?.preview(source.uploads.as_ref())).await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = TMUX_DOWNLOAD, responses(
    (status = 200, description = "Saved tmux.log with sensitive fields masked, at most 256 KiB", body = inline(Binary), content_type = "application/octet-stream", headers(("Content-Disposition" = String))),
    (status = 404, description = "No saved tmux log", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn download_tmux(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    {
        use axum::{http::header, response::IntoResponse};
        let result = tokio::task::spawn_blocking(move || source.tools()?.saved_tmux())
            .await
            .unwrap_or(Err(ErrorCode::Unavailable));
        match result {
            Ok(content) => (
                [
                    (
                        header::CONTENT_DISPOSITION,
                        "attachment; filename=\"tmux.log\"",
                    ),
                    (header::X_CONTENT_TYPE_OPTIONS, "nosniff"),
                ],
                content.into_bytes(),
            )
                .into_response(),
            Err(code) => super::settings::request_error(id, code),
        }
    }
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = TMUX_SAVE, request_body = TmuxConfirmation, responses(
    (status = 200, description = "Verified local tmux.log write", body = TmuxReceipt),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn save_tmux(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<TmuxConfirmation>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.tools()?.confirm(&input.ticket, None)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = TMUX_SEND, request_body = TmuxConfirmation, responses(
    (status = 200, description = "Server confirmed the reviewed tmux.log length", body = TmuxReceipt),
    (status = 502, description = "Delivery could not be confirmed", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn send_tmux(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<TmuxConfirmation>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        let (Some(tools), Some(uploads)) = (source.diagnostics, source.uploads) else {
            return super::settings::request_error(id, ErrorCode::Unavailable);
        };
        let result = tokio::task::spawn_blocking(move || {
            tools.confirm(&input.ticket, Some((&uploads, id.0)))
        })
        .await
        .unwrap_or(Err(ErrorCode::Unavailable));
        match result {
            Err(ErrorCode::Unavailable) => {
                failure(id, StatusCode::BAD_GATEWAY, ErrorCode::Unavailable)
            }
            other => respond(id, other),
        }
    }
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DEVICE_CLOCK, responses(
    (status = 200, description = "Read device clock and drift threshold", body = ClockStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_clock(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || source.tools()?.clock.read()).await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = DEVICE_CLOCK, request_body = ClockRequest, responses(
    (status = 200, description = "Readback after timezone and clock sync, including any failed step", body = ClockStatus),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn sync_clock(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    input: Result<Json<ClockRequest>, JsonRejection>,
) -> Response {
    let input = match input {
        Ok(Json(data)) => data,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || source.tools()?.clock.sync(input)).await;
    #[cfg(not(unix))]
    unsupported(id, (source, input))
}
