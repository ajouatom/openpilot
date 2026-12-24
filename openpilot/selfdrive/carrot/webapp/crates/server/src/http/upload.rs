use super::{ApiPath, RequestId, SettingsSource, invalid_json, settings::request_error};
use axum::{
    Extension, Json,
    extract::rejection::JsonRejection,
    http::StatusCode,
    response::{IntoResponse, Response},
};
#[cfg(feature = "openapi")]
use carrot_protocol::{ApiError, jobs::Job};
use carrot_protocol::{ErrorCode, upload::*};

pub(super) const UPLOAD_TARGET: &str = "/api/v1/web-settings/upload/target";
pub(super) const UPLOAD_TEST: &str = "/api/v1/web-settings/upload/test";
pub(super) const UPLOAD_PREVIEW: &str = "/api/v1/logs/upload/preview";
pub(super) const UPLOAD_START: &str = "/api/v1/logs/upload";
pub(super) const UPLOAD_DETAIL: &str = "/api/v1/logs/upload/{job_id}";
pub(super) const UPLOAD_RETRY: &str = "/api/v1/logs/upload/{job_id}/retry";

#[cfg(unix)]
async fn run<T: IntoResponse + Send + 'static>(
    id: RequestId,
    work: impl FnOnce() -> Result<T, ErrorCode> + Send + 'static,
) -> Response {
    match tokio::task::spawn_blocking(work).await {
        Ok(Ok(result)) => result.into_response(),
        Ok(Err(code)) => request_error(id, code),
        Err(_) => request_error(id, ErrorCode::Unavailable),
    }
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=UPLOAD_TARGET,
    responses(
    (status=200, description="Effective upload origin and settings revision", body=UploadTarget),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn read_upload_target(
    Extension(id): Extension<RequestId>,
    Extension(settings): Extension<SettingsSource>,
) -> Response {
    let Some(service) = settings.uploads.clone() else {
        return request_error(id, ErrorCode::Unavailable);
    };
    #[cfg(unix)]
    {
        run(id, move || Ok(Json(service.read()?))).await
    }
    #[cfg(not(unix))]
    {
        let _ = service;
        request_error(id, ErrorCode::Unavailable)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(patch, path=UPLOAD_TARGET,
    request_body=UploadChange,
    responses(
    (status=200, description="Replace the override or clear it with a blank address", body=UploadTarget),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn update_upload_target(
    Extension(id): Extension<RequestId>,
    Extension(settings): Extension<SettingsSource>,
    body: Result<Json<UploadChange>, JsonRejection>,
) -> Response {
    let Some(service) = settings.uploads.clone() else {
        return request_error(id, ErrorCode::Unavailable);
    };
    let input = match body {
        Ok(Json(value)) => value,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        run(id, move || Ok(Json(service.save(input)?))).await
    }
    #[cfg(not(unix))]
    {
        let _ = (service, input);
        request_error(id, ErrorCode::Unavailable)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(post, path=UPLOAD_TEST,
    request_body=UploadTest,
    responses(
    (status=204, description="Health check and test session accepted"),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn test_upload_target(
    Extension(id): Extension<RequestId>,
    Extension(settings): Extension<SettingsSource>,
    body: Result<Json<UploadTest>, JsonRejection>,
) -> Response {
    let Some(service) = settings.uploads.clone() else {
        return request_error(id, ErrorCode::Unavailable);
    };
    let input = match body {
        Ok(Json(value)) => value,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        run(id, move || {
            service.test(input, settings.params()?)?;
            Ok(StatusCode::NO_CONTENT)
        })
        .await
    }
    #[cfg(not(unix))]
    {
        let _ = (service, settings, input);
        request_error(id, ErrorCode::Unavailable)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(post, path=UPLOAD_PREVIEW,
    request_body=UploadSelection,
    responses(
    (status=200, description="Eligible segments and target snapshot", body=UploadPreview),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn preview_log_upload(
    Extension(id): Extension<RequestId>,
    Extension(settings): Extension<SettingsSource>,
    body: Result<Json<UploadSelection>, JsonRejection>,
) -> Response {
    let Some(service) = settings.uploads.clone() else {
        return request_error(id, ErrorCode::Unavailable);
    };
    let input = match body {
        Ok(Json(value)) => value,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        let plan = match service.plan(input).await {
            Ok(plan) => plan,
            Err(code) => return request_error(id, code),
        };
        run(id, move || Ok(Json(service.preview(plan)?))).await
    }
    #[cfg(not(unix))]
    {
        let _ = (service, input);
        request_error(id, ErrorCode::Unavailable)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(post, path=UPLOAD_START,
    request_body=UploadStart,
    responses(
    (status=202, description="Transfer queued or existing submission", body=Job),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn start_log_upload(
    Extension(id): Extension<RequestId>,
    Extension(settings): Extension<SettingsSource>,
    body: Result<Json<UploadStart>, JsonRejection>,
) -> Response {
    let Some(service) = settings.uploads.clone() else {
        return request_error(id, ErrorCode::Unavailable);
    };
    let input = match body {
        Ok(Json(value)) => value,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        let include_all = input.selection.include_all;
        let plan = match service.plan(input.selection).await {
            Ok(plan) => plan,
            Err(code) => return request_error(id, code),
        };
        run(id, move || {
            Ok((
                StatusCode::ACCEPTED,
                Json(service.start(
                    id.0,
                    &input.key,
                    &input.stamp,
                    plan,
                    include_all,
                    settings.params()?,
                )?),
            ))
        })
        .await
    }
    #[cfg(not(unix))]
    {
        let _ = (service, settings, input);
        request_error(id, ErrorCode::Unavailable)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=UPLOAD_DETAIL,
    params(("job_id"=String,Path)),
    responses(
    (status=200, description="Progress and separate completion receipts", body=UploadDetails),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn read_log_upload(
    ApiPath(id, job): ApiPath,
    Extension(settings): Extension<SettingsSource>,
) -> Response {
    let Some(service) = settings.uploads.clone() else {
        return request_error(id, ErrorCode::Unavailable);
    };
    #[cfg(unix)]
    {
        run(id, move || Ok(Json(service.details(&job)?))).await
    }
    #[cfg(not(unix))]
    {
        let _ = (service, job);
        request_error(id, ErrorCode::Unavailable)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(post, path=UPLOAD_RETRY,
    params(("job_id"=String,Path)),
    request_body=UploadRetry,
    responses(
    (status=202, description="Retry unconfirmed segments at the original destination", body=Job),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn retry_log_upload(
    ApiPath(id, job): ApiPath,
    Extension(settings): Extension<SettingsSource>,
    body: Result<Json<UploadRetry>, JsonRejection>,
) -> Response {
    let Some(service) = settings.uploads.clone() else {
        return request_error(id, ErrorCode::Unavailable);
    };
    let input = match body {
        Ok(Json(value)) => value,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    {
        run(id, move || {
            Ok((
                StatusCode::ACCEPTED,
                Json(service.retry(id.0, &job, &input.key)?),
            ))
        })
        .await
    }
    #[cfg(not(unix))]
    {
        let _ = (service, job, input);
        request_error(id, ErrorCode::Unavailable)
    }
}
