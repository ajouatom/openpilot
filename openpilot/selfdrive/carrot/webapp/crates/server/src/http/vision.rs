//! Compatibility routes for the separately managed ONNX diagnostics service.
use super::{Access, Policy, method_not_allowed};
use axum::{
    Extension, Json, Router,
    body::{Bytes, to_bytes},
    extract::Request,
    http::{Method, StatusCode, header},
    response::{IntoResponse, Response},
    routing::{get, post},
};
use serde_json::json;

#[cfg(unix)]
mod upstream;
#[cfg(unix)]
pub use upstream::VisionRelay;
#[cfg(not(unix))]
#[derive(Clone)]
pub enum VisionRelay {}

#[cfg(test)]
mod tests;

const MAX_REQUEST: usize = 64 * 1024;
const STATUS: &str = "/xiaoge/api/status";
const SNAPSHOT: &str = "/xiaoge/api/snapshot";
const CONFIG: &str = "/xiaoge/api/config";
const SETTINGS: &str = "/xiaoge/api/settings";

pub(super) fn routes(access: &Access, relay: Option<VisionRelay>) -> Router {
    // Axum otherwise forwards HEAD to GET, which would request a camera frame.
    let read = || {
        access
            .guard(Policy::Read, get(proxy))
            .head(method_not_allowed)
    };
    Router::new()
        .route(STATUS, read())
        .route(SNAPSHOT, read())
        .route(
            CONFIG,
            read().merge(access.guard(Policy::Maintenance, post(proxy).delete(proxy))),
        )
        .route(SETTINGS, access.guard(Policy::Maintenance, post(proxy)))
        .layer(Extension(relay))
}

fn problem(status: StatusCode, code: &str) -> Response {
    (status, Json(json!({"error": code, "code": code}))).into_response()
}

fn unavailable() -> Response {
    problem(StatusCode::SERVICE_UNAVAILABLE, "vision_unavailable")
}

// Only compare decoded query components to fixed ASCII literals. Never copy
// the original query (including cache busters or URL parameters) upstream.
fn matches_query(mut raw: &str, literal: &str) -> bool {
    for byte in literal.bytes() {
        if let Some(encoded) = raw.strip_prefix('%') {
            let Some((hex, rest)) = encoded.split_at_checked(2) else {
                return false;
            };
            if u8::from_str_radix(hex, 16) != Ok(byte) {
                return false;
            }
            raw = rest;
        } else if let Some(rest) = raw.strip_prefix(char::from(byte)) {
            raw = rest;
        } else {
            return false;
        }
    }
    raw.is_empty()
}

fn endpoint(request: &Request) -> Option<&'static str> {
    match request.uri().path() {
        STATUS => Some("status"),
        CONFIG => Some("config"),
        SETTINGS => Some("settings"),
        SNAPSHOT => {
            let stream = request
                .uri()
                .query()
                .unwrap_or_default()
                .split('&')
                .find_map(|pair| {
                    let (key, value) = pair.split_once('=').unwrap_or((pair, ""));
                    matches_query(key, "stream").then_some(value)
                })
                .unwrap_or("wide");
            if matches_query(stream, "wide") {
                Some("snapshot?stream=wide")
            } else if matches_query(stream, "road") {
                Some("snapshot?stream=road")
            } else {
                None
            }
        }
        _ => None,
    }
}

async fn proxy(Extension(relay): Extension<Option<VisionRelay>>, request: Request) -> Response {
    let Some(path) = endpoint(&request) else {
        return (StatusCode::BAD_REQUEST, "stream must be wide or road").into_response();
    };
    let method = request.method().clone();
    let body = if method == Method::POST {
        let mut types = request.headers().get_all(header::CONTENT_TYPE).iter();
        let mime = types
            .next()
            .and_then(|v| v.to_str().ok())
            .and_then(|v| v.split(';').next())
            .map(str::trim);
        if types.next().is_some()
            || !mime.is_some_and(|v| v.eq_ignore_ascii_case("application/json"))
        {
            return (
                StatusCode::UNSUPPORTED_MEDIA_TYPE,
                "expected application/json",
            )
                .into_response();
        }
        let Ok(bytes) = to_bytes(request.into_body(), MAX_REQUEST).await else {
            return StatusCode::PAYLOAD_TOO_LARGE.into_response();
        };
        bytes
    } else {
        Bytes::new()
    };
    #[cfg(unix)]
    if let Some(relay) = relay {
        return relay.forward(method, path, body).await;
    }
    #[cfg(not(unix))]
    let _ = (relay, path, body);
    unavailable()
}
