use super::{RequestId, failure};
use axum::{
    Extension, Json, extract::rejection::JsonRejection, http::StatusCode, response::Response,
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::preferences::{UploadPreference, WebPreferences};
use carrot_protocol::{ErrorCode, preferences::WebPreferencesPatch};
use std::path::PathBuf;

pub(super) const WEB_SETTINGS: &str = "/api/v1/web-settings";
pub(super) const UPLOAD_PREFERENCE: &str = "/api/v1/web-settings/upload";

#[derive(Clone)]
pub(super) struct PreferencesRoot {
    dir: Option<PathBuf>,
    writable: bool,
}

impl PreferencesRoot {
    pub(super) fn new(dir: Option<PathBuf>, writable: bool) -> Self {
        Self { dir, writable }
    }

    pub(super) fn directory(&self, write: bool) -> Option<&PathBuf> {
        self.dir
            .as_ref()
            .filter(|_| cfg!(unix) && (!write || self.writable))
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
    let Some(dir) = root.directory(patch.is_some()).cloned() else {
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
#[cfg_attr(feature = "openapi", utoipa::path(get, path = WEB_SETTINGS, responses(
    (status = 200, description = "Effective preferences", body = WebPreferences),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_preferences(
    Extension(id): Extension<RequestId>,
    Extension(root): Extension<PreferencesRoot>,
) -> Response {
    respond(id, root, None).await
}

/// Apply a nonempty partial change.
#[cfg_attr(feature = "openapi", utoipa::path(patch, path = WEB_SETTINGS,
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
        Err(error) => super::invalid_json(id, error),
    }
}

#[cfg(unix)]
async fn respond_upload(id: RequestId, root: PreferencesRoot, reset: bool) -> Response {
    use axum::response::IntoResponse;
    use carrot_platform::WebSettings;
    let Some(dir) = root.directory(reset).cloned() else {
        return unavailable(id);
    };
    let result = tokio::task::spawn_blocking(move || {
        if reset {
            WebSettings::reset_upload_preference(&dir).map(|()| None)
        } else {
            WebSettings::read_upload_preference(&dir).map(Some)
        }
    })
    .await;
    match result {
        Ok(Ok(Some(stored))) => Json(UploadPreference { stored }).into_response(),
        Ok(Ok(None)) => StatusCode::NO_CONTENT.into_response(),
        _ => unavailable(id),
    }
}

#[cfg(not(unix))]
async fn respond_upload(id: RequestId, _: PreferencesRoot, _: bool) -> Response {
    unavailable(id)
}

/// Check for an upload override without revealing the address.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = UPLOAD_PREFERENCE, responses(
    (status = 200, description = "Stored override status", body = UploadPreference),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_upload_preference(
    Extension(id): Extension<RequestId>,
    Extension(root): Extension<PreferencesRoot>,
) -> Response {
    respond_upload(id, root, false).await
}

/// Clear both the current and legacy upload overrides.
#[cfg_attr(feature = "openapi", utoipa::path(delete, path = UPLOAD_PREFERENCE, responses(
    (status = 204, description = "Upload overrides cleared"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn reset_upload_preference(
    Extension(id): Extension<RequestId>,
    Extension(root): Extension<PreferencesRoot>,
) -> Response {
    respond_upload(id, root, true).await
}
