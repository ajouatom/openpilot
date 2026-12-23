use super::{RequestId, SettingsSource};
use axum::{
    Extension, Json,
    extract::{RawQuery, rejection::JsonRejection},
    response::Response,
};
#[cfg(unix)]
use axum::{http::StatusCode, response::IntoResponse};
use carrot_protocol::update::{GitChange, GitPolicyPatch, HistoryRequest};
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    jobs::Job,
    update::{GitPolicy, GitResult, HistoryPage, UpdateReport},
};

pub(super) const UPDATE_STATUS: &str = "/api/v1/system/update";
pub(super) const CHECK_UPDATE: &str = "/api/v1/system/update/check";
pub(super) const COMMIT_HISTORY: &str = "/api/v1/system/update/history";
pub(super) const APPLY_UPDATE: &str = "/api/v1/system/update/apply";
pub(super) const SUBMIT_UPDATE: &str = "/api/v1/system/update/jobs";
pub(super) const UPDATE_POLICY: &str = "/api/v1/system/update/policy";
pub(super) const ANDROID_GIT_STATUS: &str = "/api/tools/git_status";

/// VoiceWelcome only announces a verified fast-forward. Never refresh a remote
/// from this GET. Local tracking refs alone can also produce an Available state.
pub(super) async fn android_git_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    RawQuery(query): RawQuery,
) -> Response {
    if query.is_some() {
        return super::failure(
            id,
            axum::http::StatusCode::BAD_REQUEST,
            carrot_protocol::ErrorCode::InvalidRequest,
        );
    }
    #[cfg(unix)]
    if let Some(service) = source.updates {
        use carrot_protocol::update::UpdateState;
        use serde_json::json;

        let report = match service.status(false).await {
            Ok(report) => report,
            Err(code) => return super::settings::request_error(id, code),
        };
        if report.checked_at.is_some()
            && report.state == UpdateState::Available
            && let Some(behind @ 1..) = report.pending_count
            && let Some(target) = report.target
            && target != report.head
        {
            return Json(json!({
                "ok": true, "available": true, "state": "ok", "behind": behind,
                "ahead": 0, "head": report.head, "target_head": target,
            }))
            .into_response();
        }
        return Json(json!({"ok": true, "available": false, "state": "unavailable"}))
            .into_response();
    }
    #[cfg(not(unix))]
    let _ = source;
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = UPDATE_STATUS,
    params(("after_change" = Option<bool>, Query, description = "Wait for any pending Git operation before reconciling a lost write response")), responses(
    (status = 200, description = "Local state and last known upstream comparison", body = UpdateReport),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn update_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    RawQuery(query): RawQuery,
) -> Response {
    let after_change = match query.as_deref() {
        None | Some("" | "after_change=false") => false,
        Some("after_change=true") => true,
        _ => {
            return super::failure(
                id,
                axum::http::StatusCode::BAD_REQUEST,
                carrot_protocol::ErrorCode::InvalidRequest,
            );
        }
    };
    #[cfg(unix)]
    if let Some(service) = source.updates {
        return super::settings::respond(id, service.status(after_change).await);
    }
    #[cfg(not(unix))]
    let _ = (source, after_change);
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = CHECK_UPDATE, responses(
    (status = 200, description = "Compare the configured upstream without installing or changing refs", body = UpdateReport),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn check_update(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    if let Some(service) = source.updates.filter(|u| u.can_check()) {
        return super::settings::respond(id, service.check().await);
    }
    #[cfg(not(unix))]
    let _ = source;
    unavailable(id)
}

fn unavailable(id: RequestId) -> Response {
    super::failure(
        id,
        axum::http::StatusCode::SERVICE_UNAVAILABLE,
        carrot_protocol::ErrorCode::Unavailable,
    )
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = COMMIT_HISTORY,
    request_body = HistoryRequest, responses(
    (status = 200, description = "Filtered page from the specified checkout history", body = HistoryPage),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn commit_history(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    payload: Result<Json<HistoryRequest>, JsonRejection>,
) -> Response {
    let Json(request) = match payload {
        Ok(request) => request,
        Err(error) => return super::invalid_json(id, error),
    };
    #[cfg(unix)]
    if let Some(service) = source.updates {
        return super::settings::respond(id, service.history(request).await);
    }
    #[cfg(not(unix))]
    let _ = (source, request);
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = APPLY_UPDATE,
    request_body = GitChange, responses(
    (status = 200, description = "Observed result of the requested Git operation", body = GitResult),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn apply_update(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    payload: Result<Json<GitChange>, JsonRejection>,
) -> Response {
    change(id, source, payload, ChangeResponse::Result).await
}

/// Acceptance does not imply installation. Identical requests share a job while its key is retained.
#[cfg_attr(feature = "openapi", utoipa::path(post, path = SUBMIT_UPDATE,
    request_body = GitChange, responses(
    (status = 202, description = "Durably accepted job or the existing job for this request", body = Job),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn submit_update(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    payload: Result<Json<GitChange>, JsonRejection>,
) -> Response {
    change(id, source, payload, ChangeResponse::Job).await
}

enum ChangeResponse {
    Result,
    Job,
}

async fn change(
    id: RequestId,
    source: SettingsSource,
    payload: Result<Json<GitChange>, JsonRejection>,
    response: ChangeResponse,
) -> Response {
    let Json(request) = match payload {
        Ok(request) => request,
        Err(error) => return super::invalid_json(id, error),
    };
    #[cfg(unix)]
    if let Some(service) = source.updates {
        match response {
            ChangeResponse::Result if service.writable() => {
                return super::settings::respond(id, service.change(id.0, request).await);
            }
            ChangeResponse::Job if service.accepts_jobs() => {
                return match service.submit(id.0, request).await {
                    Ok(job) => (StatusCode::ACCEPTED, Json(job)).into_response(),
                    Err(code) => super::settings::request_error(id, code),
                };
            }
            _ => {}
        }
    }
    #[cfg(not(unix))]
    let _ = (source, request, response);
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = UPDATE_POLICY, responses(
    (status = 200, description = "Automatic install and restart preferences", body = GitPolicy),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn update_policy(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    policy(id, source, None).await
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = UPDATE_POLICY,
    request_body = GitPolicyPatch, responses(
    (status = 200, description = "Saved preferences; does not install or reboot", body = GitPolicy),
    (status = 409, description = "The selected preference has changed", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn save_update_policy(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    payload: Result<Json<GitPolicyPatch>, JsonRejection>,
) -> Response {
    match payload {
        Ok(Json(patch)) => policy(id, source, Some(patch)).await,
        Err(error) => super::invalid_json(id, error),
    }
}

async fn policy(id: RequestId, source: SettingsSource, patch: Option<GitPolicyPatch>) -> Response {
    #[cfg(unix)]
    if let Some(root) = source.policy_root(patch.is_some()).cloned() {
        return super::settings::execute(id, move || crate::update::policy(&root, patch)).await;
    }
    #[cfg(not(unix))]
    let _ = (source, patch);
    unavailable(id)
}
