use super::*;
use crate::http::ApiPath;
#[cfg(unix)]
use crate::settings::profiles::Profiles;
use carrot_protocol::profiles::{ApplyProfile, ProfileMutation};
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApplyResult,
    profiles::{ProfileDetail, ProfileIndex},
};

pub(in crate::http) const PROFILES: &str = "/api/v1/settings/profiles";
pub(in crate::http) const PROFILE_DETAIL: &str = "/api/v1/settings/profiles/{id}";
pub(in crate::http) const PROFILE_APPLY: &str = "/api/v1/settings/profiles/apply";

#[cfg_attr(feature = "openapi", utoipa::path(get, path = PROFILES, responses(
    (status = 200, description = "Default and saved profiles", body = ProfileIndex),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn setting_profiles(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        let files = source.read_files()?;
        let profiles = Profiles::load(&files, &source.params()?)?;
        Ok(profiles.index(source.writer(Writer::Profiles).is_some()))
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, source)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = PROFILE_DETAIL, params(("id" = String, Path, description = "Profile ID")), responses(
    (status = 200, description = "Saved and current values visible to this vehicle", body = ProfileDetail),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn preview_setting_profile(
    ApiPath(id, key): ApiPath,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    return execute(id, move || {
        let files = source.read_files()?;
        Profiles::load(&files, &source.params()?)?.preview(key)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, key))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = PROFILES, request_body = ProfileMutation, responses(
    (status = 200, description = "Re-read saved profiles, active settings unchanged", body = ProfileIndex),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn manage_setting_profile(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<ProfileMutation>, JsonRejection>,
) -> Response {
    let patch = match body {
        Ok(Json(data)) => data,
        Err(error) => return crate::http::invalid_json(id, error),
    };
    #[cfg(unix)]
    return execute(id, move || {
        let files = source.write_files(Writer::Profiles)?;
        Profiles::load(&files, &source.params()?)?.change(patch)
    })
    .await;
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = PROFILE_APPLY, request_body = ApplyProfile, responses(
    (status = 200, description = "Selected keys written and verified", body = ApplyResult),
    (status = 500, description = "Partial or unconfirmed writes. Read settings again.", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(in crate::http) async fn apply_setting_profile(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    body: Result<Json<ApplyProfile>, JsonRejection>,
) -> Response {
    let patch = match body {
        Ok(Json(data)) => data,
        Err(error) => return crate::http::invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        let outcome = tokio::task::spawn_blocking(move || {
            let root = source
                .writer(Writer::Profiles)
                .ok_or(ErrorCode::Unavailable)?;
            // State first, then Params. Same ordering as a single brightness write.
            let files = source.write_files(Writer::Profiles)?;
            let writer = carrot_platform::ProfileWriter::open(&root.dir, &root.prefix)
                .map_err(|_| ErrorCode::Unavailable)?;
            Profiles::load(&files, writer.params())?.apply(
                &writer,
                patch,
                source.observer.as_deref(),
            )
        })
        .await
        .unwrap_or(Err(ErrorCode::Unavailable));
        match outcome {
            Ok(result) if result.failed.is_empty() && !result.incomplete => {
                Json(result).into_response()
            }
            Ok(result) => crate::http::problem_response(
                id,
                StatusCode::INTERNAL_SERVER_ERROR,
                ErrorCode::PartialFailure,
                Some(result),
            ),
            Err(code) => request_error(id, code),
        }
    }
    #[cfg(not(unix))]
    unsupported(id, (source, patch))
}
