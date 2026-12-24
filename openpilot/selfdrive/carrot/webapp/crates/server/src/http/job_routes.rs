//! Domain routes submit jobs. These generic routes only inspect or manage them.
use super::{ApiPath, RequestId, failure};
use crate::jobs::{JobError, JobStore};
use axum::{
    Extension, Json,
    extract::{RawQuery, rejection::JsonRejection},
    http::StatusCode,
    response::{IntoResponse, Response},
};
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    jobs::{Job, JobSnapshot},
};
use carrot_protocol::{ErrorCode, jobs::JobNotice};
use tokio::task::spawn_blocking;

pub(super) const JOB_NOTICE: &str = "/api/v1/jobs/notice";
pub(super) const JOBS: &str = "/api/v1/jobs";
pub(super) const JOB: &str = "/api/v1/jobs/{job_id}";
pub(super) const CANCEL_JOB: &str = "/api/v1/jobs/{job_id}/cancel";
pub(super) const FINISHED_JOBS: &str = "/api/v1/jobs/finished";

async fn respond<T: IntoResponse + Send + 'static>(
    id: RequestId,
    action: impl FnOnce() -> Result<T, JobError> + Send + 'static,
) -> Response {
    let (status, code) = match spawn_blocking(action).await {
        Ok(Ok(body)) => return body.into_response(),
        Ok(Err(JobError::NotFound)) => (StatusCode::NOT_FOUND, ErrorCode::NotFound),
        Ok(Err(JobError::NotCancelable)) => (StatusCode::CONFLICT, ErrorCode::NotCancelable),
        Ok(Err(JobError::InvalidTransition | JobError::Conflict)) => {
            (StatusCode::CONFLICT, ErrorCode::Conflict)
        }
        Ok(Err(JobError::Unavailable | JobError::Capacity)) | Err(_) => {
            (StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
        }
    };
    failure(id, status, code)
}

/// By default reconnect with a complete snapshot. For previews request a
/// prefix, newest first, without affecting the stored or streamed list.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = JOBS,
    params(("limit" = Option<usize>, Query, description = "Maximum number of recent entries to return")),
    responses(
    (status = 200, description = "Active jobs and recent results", body = JobSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn list_jobs(
    RawQuery(query): RawQuery,
    Extension(id): Extension<RequestId>,
    Extension(store): Extension<JobStore>,
) -> Response {
    let limit = match query.as_deref() {
        None | Some("") => None,
        Some(value) => match value
            .strip_prefix("limit=")
            .and_then(|s| s.parse::<usize>().ok())
        {
            Some(n) => Some(n.max(1)),
            None => return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest),
        },
    };
    respond(id, move || {
        let mut snapshot = store.snapshot()?;
        if let Some(limit) = limit {
            snapshot.jobs.truncate(limit);
        }
        Ok(Json(snapshot))
    })
    .await
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = JOB_NOTICE, request_body = JobNotice, responses(
    (status = 200, description = "Completed browser action", body = Job),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn record_job_notice(
    Extension(id): Extension<RequestId>,
    Extension(store): Extension<JobStore>,
    body: Result<Json<JobNotice>, JsonRejection>,
) -> Response {
    let notice = match body {
        Ok(Json(JobNotice::SettingsCopied { count: 0 })) => {
            return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
        }
        Ok(Json(notice)) => notice,
        Err(error) => return super::invalid_json(id, error),
    };
    respond(id, move || store.notice(id.0, notice).map(Json)).await
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = JOB,
    params(("job_id" = String, Path, description = "Job ID returned by the domain operation")), responses(
    (status = 200, description = "Current progress and confirmed results", body = Job),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn get_job(
    ApiPath(id, key): ApiPath,
    Extension(store): Extension<JobStore>,
) -> Response {
    respond(id, move || store.get(&key).map(Json)).await
}

/// A request is pending until the worker confirms, refuses or finishes.
#[cfg_attr(feature = "openapi", utoipa::path(post, path = CANCEL_JOB,
    params(("job_id" = String, Path, description = "Job to request cancellation for")), responses(
    (status = 202, description = "Cancellation requested", body = Job),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn cancel_job(
    ApiPath(id, key): ApiPath,
    Extension(store): Extension<JobStore>,
) -> Response {
    respond(id, move || {
        Ok((StatusCode::ACCEPTED, Json(store.request_cancel(&key)?)))
    })
    .await
}

/// Delete only completed or interrupted history. Never signal a worker.
#[cfg_attr(feature = "openapi", utoipa::path(delete, path = FINISHED_JOBS, responses(
    (status = 204, description = "Finished records cleared"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn clear_finished_jobs(
    Extension(id): Extension<RequestId>,
    Extension(store): Extension<JobStore>,
) -> Response {
    respond(id, move || {
        store.clear_finished().map(|_| StatusCode::NO_CONTENT)
    })
    .await
}
