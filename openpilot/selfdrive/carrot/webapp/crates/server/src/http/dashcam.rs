use super::{ApiPath, Dashcam, RequestId, failure, invalid_json};
use axum::{
    Extension, Json,
    extract::{RawQuery, rejection::JsonRejection},
    http::StatusCode,
    response::Response,
};
#[cfg(target_os = "linux")]
use axum::{http::header, response::IntoResponse};
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    dashcam::{DashcamRoutes, DashcamSegments},
};
use carrot_protocol::{ErrorCode, dashcam::DashcamRecent};

pub(super) const DASHCAM_ROUTES: &str = "/api/v1/logs/routes";
pub(super) const DASHCAM_SEGMENTS: &str = "/api/v1/logs/routes/{route}/segments";
pub(super) const DASHCAM_RECENT: &str = "/api/v1/logs/recent";
pub(super) const DASHCAM_THUMBNAIL: &str = "/api/v1/logs/thumbnail/{segment}";
pub(super) const DASHCAM_PREVIEW: &str = "/api/v1/logs/preview/{segment}";

fn unavailable(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

// Only ASCII integers and two literal sort orders. Do not silently reinterpret
// a duplicate or malformed cursor as a request for the first page.
fn page(query: Option<String>, segments: bool) -> Option<(usize, usize, bool)> {
    let (mut offset, mut limit, mut descending) = (None, None, None);
    for field in query
        .as_deref()
        .unwrap_or_default()
        .split('&')
        .filter(|v| !v.is_empty())
    {
        let (key, value) = field.split_once('=')?;
        match key {
            "offset" if offset.is_none() => offset = Some(value.parse::<u32>().ok()? as usize),
            "limit" if limit.is_none() => {
                limit = Some(
                    value
                        .parse::<usize>()
                        .ok()
                        .filter(|n| (1..=100).contains(n))?,
                )
            }
            "order" if segments && descending.is_none() => {
                descending = Some(match value {
                    "asc" => false,
                    "desc" => true,
                    _ => return None,
                })
            }
            _ => return None,
        }
    }
    Some((
        offset.unwrap_or_default(),
        limit.unwrap_or(if segments { 10 } else { 40 }),
        descending.unwrap_or(false),
    ))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_ROUTES,
    params(("offset" = u32, Query),("limit" = u32, Query, minimum = 1, maximum = 100)), responses(
    (status = 200, description = "Trips in descending creation order without the recording tail", body = DashcamRoutes),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_dashcam_routes(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<Option<Dashcam>>,
    RawQuery(query): RawQuery,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    let Some((offset, limit, _)) = page(query, false) else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    #[cfg(unix)]
    return super::settings::respond(id, source.routes(offset, limit).await);
    #[cfg(not(unix))]
    {
        let _ = (source, offset, limit);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_SEGMENTS,
    params(("route" = String, Path),("offset" = u32, Query),("limit" = u32, Query, minimum = 1, maximum = 100),
        ("order" = String, Query, description = "asc or desc by segment index")), responses(
    (status = 200, description = "One page of trip segments", body = DashcamSegments),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_dashcam_segments(
    ApiPath(id, route): ApiPath,
    Extension(source): Extension<Option<Dashcam>>,
    RawQuery(query): RawQuery,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    let Some((offset, limit, desc)) = page(query, true) else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    #[cfg(unix)]
    return super::settings::respond(id, source.segments(route, offset, limit, desc).await);
    #[cfg(not(unix))]
    {
        let _ = (source, route, offset, limit, desc);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_RECENT, responses(
    (status = 200, description = "Last marked segment", body = DashcamRecent),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_dashcam_recent(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<Option<Dashcam>>,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    #[cfg(unix)]
    return super::settings::execute(id, move || source.recent()).await;
    #[cfg(not(unix))]
    {
        let _ = source;
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(patch, path = DASHCAM_RECENT, request_body = DashcamRecent, responses(
    (status = 200, description = "Persisted segment marker", body = DashcamRecent),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn mark_dashcam_recent(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<Option<Dashcam>>,
    body: Result<Json<DashcamRecent>, JsonRejection>,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    let recent = match body {
        Ok(Json(recent)) => recent,
        Err(error) => return invalid_json(id, error),
    };
    #[cfg(unix)]
    return super::settings::respond(id, source.mark(recent).await);
    #[cfg(not(unix))]
    {
        let _ = (source, recent);
        unavailable(id)
    }
}

#[cfg(any(feature = "openapi", target_os = "linux"))]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[cfg_attr(feature = "openapi", schema(value_type = String, format = Binary))]
struct Image(axum::body::Bytes);

async fn image(ApiPath(id, segment): ApiPath, source: Option<Dashcam>, preview: bool) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    #[cfg(target_os = "linux")]
    {
        let mime = if preview { "image/gif" } else { "image/jpeg" };
        match source.image(segment, preview).await.map(Image) {
            Ok(Image(bytes)) => (
                [
                    (header::CONTENT_TYPE, mime),
                    (header::X_CONTENT_TYPE_OPTIONS, "nosniff"),
                ],
                bytes,
            )
                .into_response(),
            Err(code) => super::settings::request_error(id, code),
        }
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (source, segment, preview);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_THUMBNAIL,
    params(("segment" = String, Path)), responses(
    (status = 200, description = "JPEG frame, up to 512 KiB", body = inline(Image), content_type = "image/jpeg"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn dashcam_thumbnail(
    path: ApiPath,
    Extension(source): Extension<Option<Dashcam>>,
) -> Response {
    image(path, source, false).await
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_PREVIEW,
    params(("segment" = String, Path)), responses(
    (status = 200, description = "Animated preview, up to 2 MiB", body = inline(Image), content_type = "image/gif"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn dashcam_preview(
    path: ApiPath,
    Extension(source): Extension<Option<Dashcam>>,
) -> Response {
    image(path, source, true).await
}
