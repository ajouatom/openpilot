use super::{RequestId, failure};
use axum::{
    Extension, Json, extract::rejection::JsonRejection, http::StatusCode, response::Response,
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::preferences::WebPreferences;
use carrot_protocol::{ErrorCode, preferences::WebPreferencesPatch};
use std::path::PathBuf;

pub(super) const WEB_SETTINGS: &str = "/api/v1/web-settings";

#[derive(Clone)]
pub(super) struct PreferencesRoot(pub Option<PathBuf>);

impl PreferencesRoot {
    pub(super) fn available(&self) -> bool {
        cfg!(unix) && self.0.is_some()
    }
}

fn unavailable(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg(unix)]
async fn respond(
    id: RequestId,
    root: PreferencesRoot,
    patch: Option<WebPreferencesPatch>,
) -> Response {
    use axum::response::IntoResponse;
    use carrot_platform::{ReadError, WebSettings};
    use serde_json::{Value, from_value, to_value};
    let Some(dir) = root.0 else {
        return unavailable(id);
    };
    let result = tokio::task::spawn_blocking(move || {
        let values = if let Some(changes) = patch {
            let Value::Object(map) = to_value(changes).map_err(|_| ReadError::InvalidPatch)? else {
                return Err(ReadError::InvalidPatch);
            };
            WebSettings::update(&dir, &map)?.preferences()?
        } else {
            WebSettings::read_preferences(&dir)?
        };
        from_value::<WebPreferences>(Value::Object(values)).map_err(|_| ReadError::Malformed)
    })
    .await;
    match result {
        Ok(Ok(body)) => Json(body).into_response(),
        Ok(Err(ReadError::InvalidPatch)) => {
            failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest)
        }
        _ => unavailable(id),
    }
}

#[cfg(not(unix))]
async fn respond(id: RequestId, _: PreferencesRoot, _: Option<WebPreferencesPatch>) -> Response {
    unavailable(id)
}

/// Read only public web preferences. Never imports an older file.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = WEB_SETTINGS, security(("bearer" = [])), responses(
    (status = 200, description = "Effective preferences", body = WebPreferences),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_preferences(
    Extension(id): Extension<RequestId>,
    Extension(root): Extension<PreferencesRoot>,
) -> Response {
    respond(id, root, None).await
}

/// Apply a nonempty partial change as a parked administrator.
#[cfg_attr(feature = "openapi", utoipa::path(patch, path = WEB_SETTINGS, security(("bearer" = [], "csrf" = [])),
    request_body = WebPreferencesPatch, responses(
    (status = 200, description = "Stored preferences", body = WebPreferences),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn update_preferences(
    Extension(id): Extension<RequestId>,
    Extension(root): Extension<PreferencesRoot>,
    changes: Result<Json<WebPreferencesPatch>, JsonRejection>,
) -> Response {
    match changes {
        Ok(Json(patch)) => respond(id, root, Some(patch)).await,
        Err(error) => failure(
            id,
            if error.status() == StatusCode::PAYLOAD_TOO_LARGE {
                StatusCode::PAYLOAD_TOO_LARGE
            } else {
                StatusCode::BAD_REQUEST
            },
            ErrorCode::InvalidRequest,
        ),
    }
}
