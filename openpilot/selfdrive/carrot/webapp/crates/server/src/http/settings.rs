use super::{RequestId, failure};
use crate::settings;
use axum::{
    Extension, Json,
    http::StatusCode,
    response::{IntoResponse, Response},
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
use carrot_protocol::{ErrorCode, settings::SettingsSnapshot};
use std::path::PathBuf;

pub(super) const SETTINGS: &str = "/api/v1/settings/snapshot";

#[derive(Clone)]
pub(super) struct SettingsSource(pub Option<(PathBuf, String)>);

impl SettingsSource {
    fn read(self) -> Option<SettingsSnapshot> {
        if let Some((_dir, _prefix)) = self.0 {
            #[cfg(unix)]
            {
                let params = carrot_platform::Params::open(&_dir, &_prefix).ok()?;
                return settings::read(&params);
            }
            #[cfg(not(unix))]
            return None;
        }
        settings::snapshot(String::new(), false, 4)
    }
}

/// Vehicle-filtered settings and known device values. Omitted values are unknown.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = SETTINGS, responses(
    (status = 200, description = "Read-only settings snapshot", body = SettingsSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn settings_snapshot(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    match tokio::task::spawn_blocking(move || source.read().map(|data| Json(data).into_response()))
        .await
    {
        Ok(Some(response)) => response,
        _ => failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable),
    }
}
