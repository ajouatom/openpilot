use super::{RequestId, SettingsSource};
use axum::{
    Extension, Json,
    extract::{RawQuery, rejection::JsonRejection},
    response::Response,
};
#[cfg(unix)]
use axum::{http::StatusCode, response::IntoResponse};
use carrot_protocol::update::{
    GitChange, GitPolicyPatch, GitRemoteChange, HistoryRequest, RemoteBranchRequest,
};
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    jobs::Job,
    update::{GitBranch, GitPolicy, GitRemotes, GitResult, GitWorktree, HistoryPage, UpdateReport},
};

pub(super) const UPDATE_STATUS: &str = "/api/v1/system/update";
pub(super) const CHECK_UPDATE: &str = "/api/v1/system/update/check";
pub(super) const COMMIT_HISTORY: &str = "/api/v1/system/update/history";
pub(super) const APPLY_UPDATE: &str = "/api/v1/system/update/apply";
pub(super) const SUBMIT_UPDATE: &str = "/api/v1/system/update/jobs";
pub(super) const UPDATE_POLICY: &str = "/api/v1/system/update/policy";
pub(super) const UPDATE_REMOTES: &str = "/api/v1/system/update/remotes";
pub(super) const UPDATE_WORKTREE: &str = "/api/v1/system/update/worktree";
pub(super) const REMOTE_BRANCHES: &str = "/api/v1/system/update/branches";
pub(super) const ANDROID_GIT_STATUS: &str = "/api/tools/git_status";

#[cfg(unix)]
mod legacy;
#[cfg(target_os = "linux")]
pub(super) use legacy::component;

/// Android reads the badge without a query. Only the old web client's
/// explicit refresh may run the same read-only comparison as CHECK_UPDATE.
pub(super) async fn android_git_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    method: axum::http::Method,
    RawQuery(query): RawQuery,
) -> Response {
    #[cfg(unix)]
    if let Some(service) = source.updates {
        let report = if method == axum::http::Method::GET && legacy::refresh(query.as_deref()) {
            if !service.can_check() {
                return unavailable(id);
            }
            service.check().await
        } else {
            service.status(false).await
        };
        return super::settings::execute(id, move || {
            Ok(legacy::status(report, source.state_root.as_deref()))
        })
        .await;
    }
    #[cfg(not(unix))]
    let _ = (source, method, query);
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

#[cfg_attr(feature = "openapi", utoipa::path(get, path = UPDATE_WORKTREE, responses(
    (status = 200, description = "Number of changed tracked files, without their names", body = GitWorktree),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn update_worktree(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    if let Some(service) = source.updates {
        return super::settings::respond(id, service.worktree().await);
    }
    #[cfg(not(unix))]
    let _ = source;
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = UPDATE_REMOTES, responses(
    (status = 200, description = "Local Git remote names and displayable fetch addresses", body = GitRemotes),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn update_remotes(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    #[cfg(unix)]
    if let Some(service) = source.updates {
        return super::settings::respond(id, service.remotes(None).await);
    }
    #[cfg(not(unix))]
    let _ = source;
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = UPDATE_REMOTES,
    request_body = GitRemoteChange, responses(
    (status = 200, description = "Saved remote configuration without contacting the remote", body = GitRemotes),
    (status = 409, description = "The checkout is busy or its remotes have changed", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn save_update_remote(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    payload: Result<Json<GitRemoteChange>, JsonRejection>,
) -> Response {
    let Json(request) = match payload {
        Ok(request) => request,
        Err(error) => return super::invalid_json(id, error),
    };
    #[cfg(unix)]
    if let Some(service) = source.updates.filter(|u| u.writable()) {
        return super::settings::respond(id, service.remotes(Some(request)).await);
    }
    #[cfg(not(unix))]
    let _ = (source, request);
    unavailable(id)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = REMOTE_BRANCHES,
    request_body = RemoteBranchRequest, responses(
    (status = 200, description = "Advertised branches of the selected remote, without changing refs", body = [GitBranch]),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn remote_branches(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    payload: Result<Json<RemoteBranchRequest>, JsonRejection>,
) -> Response {
    let Json(request) = match payload {
        Ok(request) => request,
        Err(error) => return super::invalid_json(id, error),
    };
    #[cfg(unix)]
    if let Some(service) = source.updates.filter(|u| u.can_check()) {
        return super::settings::respond(id, service.remote_branches(request).await);
    }
    #[cfg(not(unix))]
    let _ = (source, request);
    unavailable(id)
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
