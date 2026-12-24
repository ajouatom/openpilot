//! Dedicated sockets keep large map frames out of the dashboard state feed.
use super::{Access, Policy, RequestId, failure, invalid_json};
use axum::{
    Extension, Json, Router,
    extract::{
        ConnectInfo, DefaultBodyLimit, RawQuery,
        rejection::JsonRejection,
        ws::{WebSocketUpgrade, rejection::WebSocketUpgradeRejection},
    },
    http::StatusCode,
    response::{IntoResponse, Response},
    routing::{get, post},
};
use carrot_protocol::ErrorCode;
use serde_json::{Value, json};
use std::net::SocketAddr;

mod session;
mod status;
pub use session::NaviHub;
use session::{Channel, Client};
#[cfg(target_os = "linux")]
mod fmp4;
#[cfg(target_os = "linux")]
mod media;
#[cfg(target_os = "linux")]
mod source;

pub(super) const NAVI_STATE: &str = "/api/v1/navi/state";
pub(super) const NAVI_MEDIA: &str = "/api/v1/navi/media";
pub(super) const NAVI_STATUS: &str = "/api/v1/navi/status";
pub(super) const NAVI_DIAGNOSTIC: &str = "/api/v1/navi/client-diagnostic";
pub(super) const DIAGNOSTIC_LIMIT: usize = 8192;

// Existing clients use these exact URLs. They share handlers with the v1 routes.
pub(super) fn legacy_routes(access: &Access) -> Router {
    Router::new()
        .route(
            "/api/carrot_navi/capabilities",
            access.guard(Policy::Read, get(discover)),
        )
        .route(
            "/api/carrot_navi/status",
            access.guard(Policy::Read, get(navi_status)),
        )
        .route(
            "/api/carrot_navi/client_diagnostic",
            access
                .guard(Policy::Maintenance, post(navi_diagnostic))
                .layer(DefaultBodyLimit::max(DIAGNOSTIC_LIMIT)),
        )
        .route(
            "/ws/carrot_navi/state",
            access.guard(Policy::CavdyStream, get(navi_state)),
        )
        .route(
            "/ws/carrot_navi/media",
            access.guard(Policy::CavdyStream, get(navi_media)),
        )
}

async fn discover(Extension(hub): Extension<Option<NaviHub>>) -> Json<Value> {
    // Discovery identifies the installed protocol even before the first live route.
    let connected = hub.as_ref().is_some_and(NaviHub::connected);
    Json(json!({
        "ok":true,"feature":"carrotNavi","connected":connected,"stateProtocolVersion":1,"mediaProtocolVersion":1,
        "codec":"avc1.42E01E","mapStream":"render:map_main","overlayStreams":"image:*",
        "requiresWebCodecs":false,"supportsMediaSource":true,"supportsWebRTC":false,
        "browserPipeline":"server-fmp4-v1","sessionProtocolVersion":1,
        "sessionPolicy":"single-viewer-last-entry-wins","sessionTakeoverChannel":"state",
        "sessionBusyCode":"carrot_navi_busy","mapProfiles":["default","cavdy_hud"]
    }))
}

fn unavailable(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = NAVI_STATUS, responses(
    (status = 200, description = "Navigation source freshness and active subscribers", body = Object),
    (status = "default", description = "Navigation unavailable", body = carrot_protocol::ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn navi_status(
    Extension(id): Extension<RequestId>,
    Extension(hub): Extension<Option<NaviHub>>,
) -> Response {
    let Some(hub) = hub else {
        return unavailable(id);
    };
    Json(hub.status()).into_response()
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = NAVI_DIAGNOSTIC, request_body = std::collections::BTreeMap<String, serde_json::Value>, responses(
    (status = 200, description = "Stored a transient playback diagnostic", body = Object),
    (status = "default", description = "Invalid or unavailable", body = carrot_protocol::ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn navi_diagnostic(
    Extension(id): Extension<RequestId>,
    Extension(hub): Extension<Option<NaviHub>>,
    peer: Option<Extension<ConnectInfo<SocketAddr>>>,
    body: Result<Json<Value>, JsonRejection>,
) -> Response {
    let (Some(hub), Some(Extension(ConnectInfo(peer)))) = (hub, peer) else {
        return unavailable(id);
    };
    match body {
        Ok(Json(value @ Value::Object(_))) => {
            hub.diagnostic(peer.ip(), value);
            Json(json!({"ok":true})).into_response()
        }
        Ok(_) => failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest),
        Err(e) => invalid_json(id, e),
    }
}

type Upgrade = Result<WebSocketUpgrade, WebSocketUpgradeRejection>;

fn upgrade(
    id: RequestId,
    hub: Option<NaviHub>,
    query: Option<String>,
    ws: Upgrade,
    channel: Channel,
) -> Response {
    let Some(hub) = hub else {
        return unavailable(id);
    };
    let (Ok(ws), Some(client)) = (ws, Client::parse(query.as_deref(), channel)) else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    if !hub.available() {
        return unavailable(id);
    }
    if !hub.allowed() {
        return failure(id, StatusCode::CONFLICT, ErrorCode::Conflict);
    }
    ws.read_buffer_size(4096)
        .max_message_size(1024)
        .max_frame_size(1024)
        .write_buffer_size(0)
        .max_write_buffer_size(9 * 1024 * 1024)
        .on_upgrade(move |socket| hub.serve(socket, client))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = NAVI_STATE,
    params(("client_id" = String,Query),("takeover" = Option<bool>,Query)),
    responses((status = 101, description = "Navigation session and JSON state stream"),
    (status = "default",description = "Upgrade refused",body = carrot_protocol::ApiError,content_type = "application/problem+json"))
))]
pub(super) async fn navi_state(
    Extension(id): Extension<RequestId>,
    Extension(hub): Extension<Option<NaviHub>>,
    RawQuery(query): RawQuery,
    ws: Upgrade,
) -> Response {
    upgrade(id, hub, query, ws, Channel::State)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = NAVI_MEDIA,
    params(("client_id" = String,Query),("map" = Option<bool>,Query),("profile" = Option<String>,Query)),
    responses((status = 101, description = "CNWB v1 images and fragmented MP4 for the state owner"),
    (status = "default",description = "Upgrade refused",body = carrot_protocol::ApiError,content_type = "application/problem+json"))
))]
pub(super) async fn navi_media(
    Extension(id): Extension<RequestId>,
    Extension(hub): Extension<Option<NaviHub>>,
    RawQuery(query): RawQuery,
    ws: Upgrade,
) -> Response {
    upgrade(id, hub, query, ws, Channel::Media)
}
