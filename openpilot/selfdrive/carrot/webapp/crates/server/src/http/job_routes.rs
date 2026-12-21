//! Trusted domain adapters submit jobs. HTTP clients can only inspect or manage them.
use super::{RequestId, failure};
use crate::jobs::{JobError, JobStore};
use axum::{
    Extension, Json,
    extract::{Path, rejection::PathRejection},
    http::StatusCode,
    response::{IntoResponse, Response},
};
use carrot_protocol::ErrorCode;
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    jobs::{Job, JobSnapshot},
};
use tokio::task::spawn_blocking;

pub(super) const JOBS: &str = "/api/v1/jobs";
pub(super) const JOB: &str = "/api/v1/jobs/{job_id}";
pub(super) const CANCEL_JOB: &str = "/api/v1/jobs/{job_id}/cancel";
pub(super) const FINISHED_JOBS: &str = "/api/v1/jobs/finished";

type JobPath = Result<Path<String>, PathRejection>;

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

/// A full snapshot for both notifications and history, including after reconnect.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = JOBS, security(("bearer" = [])), responses(
    (status = 200, description = "Active jobs and recent results", body = JobSnapshot),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn list_jobs(
    Extension(id): Extension<RequestId>,
    Extension(store): Extension<JobStore>,
) -> Response {
    respond(id, move || store.snapshot().map(Json)).await
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = JOB, security(("bearer" = [])),
    params(("job_id" = String, Path, description = "Job ID returned by the domain operation")), responses(
    (status = 200, description = "Current progress and confirmed results", body = Job),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn get_job(
    Extension(id): Extension<RequestId>,
    Extension(store): Extension<JobStore>,
    path: JobPath,
) -> Response {
    let Ok(Path(key)) = path else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    respond(id, move || store.get(&key).map(Json)).await
}

/// A request is pending until the worker confirms, refuses or finishes.
#[cfg_attr(feature = "openapi", utoipa::path(post, path = CANCEL_JOB, security(("bearer" = [], "csrf" = [])),
    params(("job_id" = String, Path, description = "Job to request cancellation for")), responses(
    (status = 202, description = "Cancellation requested", body = Job),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn cancel_job(
    Extension(id): Extension<RequestId>,
    Extension(store): Extension<JobStore>,
    path: JobPath,
) -> Response {
    let Ok(Path(key)) = path else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    respond(id, move || {
        Ok((StatusCode::ACCEPTED, Json(store.request_cancel(&key)?)))
    })
    .await
}

/// Delete only completed or interrupted history. Never signal a worker.
#[cfg_attr(feature = "openapi", utoipa::path(delete, path = FINISHED_JOBS, security(("bearer" = [], "csrf" = [])), responses(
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
