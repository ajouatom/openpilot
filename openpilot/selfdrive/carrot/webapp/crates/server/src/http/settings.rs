use super::{Access, RequestId, failure};
use crate::settings;
use axum::{
    Extension, Json,
    extract::rejection::JsonRejection,
    http::StatusCode,
    response::{IntoResponse, Response},
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
#[cfg(any(unix, feature = "openapi"))]
use carrot_protocol::settings::SavedSetting;
use carrot_protocol::{
    ErrorCode,
    settings::{SettingPatch, SettingsSnapshot},
};
use std::path::PathBuf;

pub(super) const SETTINGS: &str = "/api/v1/settings/snapshot";
pub(super) const SETTING_VALUE: &str = "/api/v1/settings/value";

/// Supplying a readable Params root never implicitly enables writes.
/// Only the isolated test host opts into the one-key trial.
#[derive(Clone)]
pub enum SettingsRoot {
    ReadOnly(PathBuf, String),
    BrightnessTrial(PathBuf, String),
}

#[derive(Clone)]
pub(super) struct SettingsSource {
    pub root: Option<SettingsRoot>,
    pub access: Access,
}

impl SettingsSource {
    pub(super) fn trial_enabled(&self) -> bool {
        cfg!(unix) && matches!(self.root, Some(SettingsRoot::BrightnessTrial(..)))
    }

    fn read(self) -> Option<SettingsSnapshot> {
        let Some(root) = &self.root else {
            return settings::snapshot(String::new(), false, 4);
        };
        let editable = self.trial_enabled() && self.access.parked();
        #[cfg(unix)]
        {
            let (SettingsRoot::ReadOnly(dir, prefix) | SettingsRoot::BrightnessTrial(dir, prefix)) =
                root;
            let params = carrot_platform::Params::open(dir, prefix).ok()?;
            settings::read(&params, editable)
        }
        #[cfg(not(unix))]
        {
            let _ = (root, editable);
            None
        }
    }

    #[cfg(unix)]
    fn save(self, patch: SettingPatch) -> Result<SavedSetting, ErrorCode> {
        use carrot_platform::{BRIGHTNESS_KEY, Params, WriteError};
        let Some(SettingsRoot::BrightnessTrial(dir, prefix)) = self.root else {
            return Err(ErrorCode::Unavailable);
        };
        if patch.name != BRIGHTNESS_KEY || patch.expected_version.is_empty() {
            return Err(ErrorCode::InvalidRequest);
        }
        let params = Params::open(&dir, &prefix).map_err(|_| ErrorCode::Unavailable)?;
        let value =
            settings::brightness_value(&params, patch.value).ok_or(ErrorCode::InvalidRequest)?;
        let saved =
            Params::update_brightness(&dir, &prefix, &patch.expected_version, value, || {
                self.access.parked()
            })
            .map_err(|error| match error {
                WriteError::Forbidden => ErrorCode::Forbidden,
                WriteError::Conflict => ErrorCode::Conflict,
                WriteError::Unavailable => ErrorCode::Unavailable,
            })?;
        Ok(SavedSetting {
            name: patch.name,
            value: saved.value.into(),
            version: saved.version,
        })
    }
}

/// Vehicle-filtered settings and known device values. Omitted values are unknown.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = SETTINGS, responses(
    (status = 200, description = "Settings and available edit versions", body = SettingsSnapshot),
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

/// Replace one versioned display setting and return its verified stored value.
#[cfg_attr(feature = "openapi", utoipa::path(patch, path = SETTING_VALUE,
    request_body = SettingPatch, responses(
    (status = 200, description = "Re-read setting", body = SavedSetting),
    (status = 409, description = "Stale version. Read the snapshot again.", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn update_setting(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    changes: Result<Json<SettingPatch>, JsonRejection>,
) -> Response {
    let patch = match changes {
        Ok(Json(data)) => data,
        Err(error) => return super::invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        let code = match tokio::task::spawn_blocking(move || source.save(patch)).await {
            Ok(Ok(saved)) => return Json(saved).into_response(),
            Ok(Err(code)) => code,
            Err(_) => ErrorCode::Unavailable,
        };
        let status = match code {
            ErrorCode::InvalidRequest => StatusCode::BAD_REQUEST,
            ErrorCode::Forbidden => StatusCode::FORBIDDEN,
            ErrorCode::Conflict => StatusCode::CONFLICT,
            _ => StatusCode::SERVICE_UNAVAILABLE,
        };
        failure(id, status, code)
    }
    #[cfg(not(unix))]
    {
        let _ = (source, patch);
        failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
    }
}
