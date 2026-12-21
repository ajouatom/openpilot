use axum::{Json, Router, http::header, routing::get};
use serde::Serialize;

#[derive(Serialize)]
struct Health {
    server_build_id: &'static str,
}

// Process liveness only. No Params, device services or readiness claims.
async fn health() -> impl axum::response::IntoResponse {
    (
        [(header::CACHE_CONTROL, "no-store")],
        Json(Health {
            server_build_id: option_env!("CARROT_WEB_BUILD_ID").unwrap_or("local"),
        }),
    )
}

pub fn router() -> Router {
    Router::new().route("/api/v1/health", get(health))
}
