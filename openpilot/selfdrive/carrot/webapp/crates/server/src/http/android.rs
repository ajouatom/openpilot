//! Compatibility requests issued by the installed Android app, outside the v1 API.
use super::{
    Access, Policy, RequestId, SettingsSource,
    assistant::{assistant_move, assistant_proof},
    backup::{ANDROID_BACKUP, download_backup},
    not_found,
    update::{ANDROID_GIT_STATUS, android_git_status},
};
use axum::{
    Extension, Router,
    extract::RawQuery,
    response::Response,
    routing::{get, post},
};
use carrot_protocol::ErrorCode;

pub(super) fn routes(access: &Access) -> Router {
    Router::new()
        .route(
            "/api/params_bulk",
            access.guard(Policy::Read, get(car_name)),
        )
        .route(
            ANDROID_GIT_STATUS,
            access.guard(Policy::Read, get(android_git_status)),
        )
        .route(
            ANDROID_BACKUP,
            access.guard(Policy::Read, get(download_backup)),
        )
        .route(
            "/api/assistant/connection/proof",
            access.guard(Policy::Maintenance, post(assistant_proof)),
        )
        .route(
            "/api/assistant/connection/move",
            access.guard(Policy::Maintenance, post(assistant_move)),
        )
}

async fn car_name(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    RawQuery(query): RawQuery,
) -> Response {
    // MainActivity reads one known key. This is not a general Params reader.
    if query.as_deref() != Some("names=CarName") {
        return not_found(Extension(id)).await;
    }
    #[cfg(unix)]
    return super::settings::execute(id, move || {
        use serde_json::{Value, json};
        let value = source
            .params()?
            .car_name()
            .map_err(|_| ErrorCode::Unavailable)?;
        // The installed app uses the product name for 0 or a blank label.
        let name = value.map_or(json!(0), Value::String);
        Ok(json!({ "ok": true, "values": { "CarName": name } }))
    })
    .await;
    #[cfg(not(unix))]
    {
        let _ = source;
        super::failure(
            id,
            axum::http::StatusCode::SERVICE_UNAVAILABLE,
            ErrorCode::Unavailable,
        )
    }
}
