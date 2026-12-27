//! The owner stream is part of the local app. Guest sockets use a separate
//! loopback listener with no route to the main application or the PTY.
use super::{RequestId, SettingsSource, failure};
use axum::{
    Extension,
    extract::{
        RawQuery,
        ws::{WebSocketUpgrade, rejection::WebSocketUpgradeRejection},
    },
    http::StatusCode,
    response::Response,
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
use carrot_protocol::ErrorCode;

#[cfg(target_os = "linux")]
mod session;
#[cfg(target_os = "linux")]
mod transport;
#[cfg(target_os = "linux")]
pub(super) use transport::Support;

pub(super) const SUPPORT_STREAM: &str = "/api/v1/support/stream";

#[cfg_attr(feature="openapi", utoipa::path(get, path=SUPPORT_STREAM, responses(
    (status=101, description="Local support owner. SupportOwnerCommand and SupportOwnerEvent JSON messages. The separate guest listener accepts only SupportGuestCommand and replies with SupportGuestEvent and the terminal output as binary frames."),
    (status="default", description="Upgrade refused", body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn support_stream(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    RawQuery(query): RawQuery,
    ws: Result<WebSocketUpgrade, WebSocketUpgradeRejection>,
) -> Response {
    #[cfg(target_os = "linux")]
    if let Some(host) = source.terminal {
        let (Ok(ws), None) = (ws, query) else {
            return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
        };
        return host.support.owner(id, ws);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = (source, query, ws);
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}
