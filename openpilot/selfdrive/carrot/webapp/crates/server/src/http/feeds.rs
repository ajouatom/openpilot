//! Addresses for programs outside the web. `DATA` is the one to use for new ones.
//! The others are those of the earlier web and stay as they were.
use super::{Access, Policy, RequestId, failure};
use axum::{
    Extension, Json, Router,
    extract::{
        Path, RawQuery,
        ws::{WebSocketUpgrade, rejection::WebSocketUpgradeRejection},
    },
    http::StatusCode,
    response::{IntoResponse, Response},
    routing::get,
};
use carrot_protocol::{ErrorCode, stream::DataService};

#[cfg(target_os = "linux")]
pub use crate::feeds::FeedHub;
#[cfg(not(target_os = "linux"))]
#[derive(Clone)]
pub enum FeedHub {}
#[cfg(target_os = "linux")]
mod ask;
#[cfg(target_os = "linux")]
use ask::{ask, readings};

pub(super) const DATA: &str = "/api/v1/data";
pub(super) const DATA_SERVICES: &str = "/api/v1/data/services";

type Upgrade = Result<WebSocketUpgrade, WebSocketUpgradeRejection>;

enum Ask {
    Data(Option<String>),
    Raw(String),
    Multiplex(Option<String>),
    Compact(Option<String>),
    Camera(String),
}

pub(super) fn legacy_routes(access: &Access) -> Router {
    let open = |route| access.guard(Policy::Program, route);
    Router::new()
        .route(
            "/ws/raw/{service}",
            open(get(|id, hub, Path(name), ws| async move {
                answer(id, hub, Ask::Raw(name), ws)
            })),
        )
        .route(
            "/ws/raw_multiplex",
            open(get(|id, hub, RawQuery(query), ws| async move {
                answer(id, hub, Ask::Multiplex(query), ws)
            })),
        )
        .route(
            "/ws/compact_state",
            open(get(|id, hub, RawQuery(query), ws| async move {
                answer(id, hub, Ask::Compact(query), ws)
            })),
        )
        .route(
            "/ws/camera/{camera}",
            open(get(|id, hub, Path(name), ws| async move {
                answer(id, hub, Ask::Camera(name), ws)
            })),
        )
}

fn answer(
    Extension(id): Extension<RequestId>,
    Extension(hub): Extension<Option<FeedHub>>,
    request: Ask,
    ws: Upgrade,
) -> Response {
    match hub {
        None => failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable),
        #[cfg(target_os = "linux")]
        Some(hub) => ask(id, &hub, request, ws),
        #[cfg(not(target_os = "linux"))]
        Some(hub) => match (hub, request, ws) {},
    }
}

/// The car's messages for another program. The first message is
/// `{"type":"hello","protocol_version":1,"format":…,"services":[…]}`. Each one after
/// it is the newest of its service, and a slow program misses the ones between.
///
/// `json`: text, `{"service":…,"log_mono_time":"…","valid":…,"data":{…}}`. Unknown
/// numbers are null, 64-bit integers are strings and blobs are left out.
/// `raw`: binary, one byte with the length of the service name, the name, and the
/// cereal event in Cap'n Proto.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = DATA,
    params(
        ("services" = String, Query, description = "Comma-separated names from /api/v1/data/services"),
        ("format" = Option<String>, Query, description = "json, or raw. json if left out"),
        ("hz" = Option<u16>, Query, description = "At most this many messages a second for each service, 1 to 100")
    ),
    responses(
        (status = 101, description = "WebSocket upgraded"),
        (status = 503, description = "Too many programs, or no car data", body = carrot_protocol::ApiError, content_type = "application/problem+json"),
        (status = "default", description = "Upgrade refused", body = carrot_protocol::ApiError, content_type = "application/problem+json")
    )
))]
pub(super) async fn data_stream(
    id: Extension<RequestId>,
    hub: Extension<Option<FeedHub>>,
    RawQuery(query): RawQuery,
    ws: Upgrade,
) -> Response {
    answer(id, hub, Ask::Data(query), ws)
}

/// What /api/v1/data can send, and how often at most.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = DATA_SERVICES, responses(
    (status = 200, description = "Services", body = Vec<DataService>),
    (status = "default", description = "No car data", body = carrot_protocol::ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn data_services(
    Extension(id): Extension<RequestId>,
    Extension(hub): Extension<Option<FeedHub>>,
) -> Response {
    #[cfg(target_os = "linux")]
    if hub.is_some() {
        return Json(readings().collect::<Vec<DataService>>()).into_response();
    }
    let _ = hub;
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}
