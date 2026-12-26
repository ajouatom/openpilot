#[cfg(unix)]
mod archive;
#[cfg(unix)]
mod download;

use super::{ApiPath, Dashcam, LogSources, RequestId, failure, invalid_json};
use axum::{
    Extension, Json,
    extract::{RawQuery, rejection::JsonRejection},
    http::{HeaderMap, Method, StatusCode},
    response::Response,
};

#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    dashcam::{DashcamDownloadPreview, DashcamRoutes, DashcamSegments, DashcamSources},
};
use carrot_protocol::{
    ErrorCode,
    dashcam::{DashcamKind, DashcamRecent},
};

pub(super) const DASHCAM_ROUTES: &str = "/api/v1/logs/routes";
pub(super) const DASHCAM_SEGMENTS: &str = "/api/v1/logs/routes/{route}/segments";
pub(super) const DASHCAM_DOWNLOAD_PREVIEW: &str = "/api/v1/logs/routes/{route}/download/preview";
pub(super) const DASHCAM_DOWNLOAD: &str = "/api/v1/logs/routes/{route}/download";
pub(super) const DASHCAM_SOURCES: &str = "/api/v1/logs/segments/{segment}/sources";
pub(super) const DASHCAM_FILE: &str = "/api/v1/logs/segments/{segment}/sources/{kind}";
pub(super) const DASHCAM_RECENT: &str = "/api/v1/logs/recent";
pub(super) const DASHCAM_THUMBNAIL: &str = "/api/v1/logs/thumbnail/{segment}";
pub(super) const DASHCAM_VIDEO: &str = "/api/v1/logs/segments/{segment}/video";
pub(super) const DASHCAM_PREVIEW: &str = "/api/v1/logs/preview/{segment}";

pub(super) fn unavailable(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

// Only ASCII integers and two literal sort orders. Do not silently reinterpret
// a duplicate or malformed cursor as a request for the first page.
pub(super) fn page(query: Option<String>, segments: bool) -> Option<(usize, usize, bool)> {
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
            "order" if descending.is_none() => {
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
        // Lists start with the newest entry, segments with the first of the trip.
        descending.unwrap_or(!segments),
    ))
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_ROUTES,
    params(("offset" = u32, Query),("limit" = u32, Query, minimum = 1, maximum = 100),
        ("order" = Option<String>, Query, description = "asc or desc by creation order. Default desc")), responses(
    (status = 200, description = "Trips in creation order without the recording tail", body = DashcamRoutes),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_dashcam_routes(
    Extension(id): Extension<RequestId>,
    Extension(LogSources {
        dashcam: source, ..
    }): Extension<LogSources>,
    RawQuery(query): RawQuery,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    let Some((offset, limit, desc)) = page(query, false) else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    #[cfg(unix)]
    return super::settings::respond(id, source.routes(offset, limit, desc).await);
    #[cfg(not(unix))]
    {
        let _ = (source, offset, limit, desc);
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
    Extension(LogSources {
        dashcam: source, ..
    }): Extension<LogSources>,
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
    Extension(LogSources {
        dashcam: source, ..
    }): Extension<LogSources>,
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
    Extension(LogSources {
        dashcam: source, ..
    }): Extension<LogSources>,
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
pub(super) struct Binary(pub(super) axum::body::Bytes);

#[cfg(target_os = "linux")]
fn container(mp4: bool) -> crate::dashcam::media::Format {
    use crate::dashcam::media::Format;
    if mp4 { Format::Mov } else { Format::Ts }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_THUMBNAIL,
    params(("segment" = String, Path)), responses(
    (status = 200, description = "JPEG frame, up to 512 KiB", body = inline(Binary), content_type = "image/jpeg"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn dashcam_thumbnail(
    ApiPath(id, segment): ApiPath,
    Extension(logs): Extension<LogSources>,
) -> Response {
    let Some(source) = logs.dashcam.as_ref().filter(|_| logs.media_enabled()) else {
        return unavailable(id);
    };
    #[cfg(target_os = "linux")]
    match source.video(segment).await {
        Ok(video) => logs.render(id, video.file, container(video.mp4)).await,
        Err(code) => super::settings::request_error(id, code),
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (source, segment);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_PREVIEW,
    params(("segment" = String, Path), ("Range" = Option<String>, Header)), responses(
    (status = 200, description = "Two silent seconds of the recording, up to 2 MiB", body = inline(Binary), content_type = "video/mp4"),
    (status = 206, description = "Single byte range", body = inline(Binary), content_type = "video/mp4", headers(("Content-Range" = String))),
    (status = 416, description = "Unsatisfiable byte range", headers(("Content-Range" = String))),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn dashcam_preview(
    ApiPath(id, segment): ApiPath,
    Extension(logs): Extension<LogSources>,
    method: Method,
    headers: HeaderMap,
) -> Response {
    let Some(source) = logs.dashcam.as_ref().filter(|_| logs.media_enabled()) else {
        return unavailable(id);
    };
    #[cfg(target_os = "linux")]
    {
        let video = match source.video(segment).await {
            Ok(video) => video,
            Err(code) => return super::settings::request_error(id, code),
        };
        let clip = match logs.preview(id, video.file, container(video.mp4)).await {
            Ok(clip) => clip,
            Err(response) => return response,
        };
        super::file_range::serve(clip, "video/mp4", &method, &headers)
            .await
            .unwrap_or_else(|_| unavailable(id))
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (source, segment, method, headers);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_VIDEO,
    params(("segment" = String, Path), ("Range" = Option<String>, Header)), responses(
    (status = 200, description = "Low-resolution video in an MP4 container", body = inline(Binary), content_type = "video/mp4"),
    (status = 206, description = "Single byte range", body = inline(Binary), content_type = "video/mp4", headers(("Content-Range" = String))),
    (status = 416, description = "Unsatisfiable byte range", headers(("Content-Range" = String))),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn dashcam_video(
    ApiPath(id, segment): ApiPath,
    Extension(logs): Extension<LogSources>,
    method: Method,
    headers: HeaderMap,
) -> Response {
    let Some(source) = logs.dashcam.as_ref().filter(|_| logs.media_enabled()) else {
        return unavailable(id);
    };
    #[cfg(target_os = "linux")]
    {
        let video = match source.video(segment).await {
            Ok(video) => video,
            Err(code) => return super::settings::request_error(id, code),
        };
        let file = if video.mp4 {
            video.file
        } else {
            match logs.remux(id, video.file).await {
                Ok(file) => file,
                Err(response) => return response,
            }
        };
        super::file_range::serve(file, "video/mp4", &method, &headers)
            .await
            .unwrap_or_else(|_| unavailable(id))
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (source, segment, method, headers);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_DOWNLOAD_PREVIEW,
    params(("route" = String, Path), ("revision" = String, Query),
        ("all" = bool, Query, description = "Select all except ids when true"),
        ("ids" = Option<String>, Query, description = "Comma-separated exact segment suffixes")), responses(
    (status = 200, description = "Available files and missing segments by kind", body = DashcamDownloadPreview),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn preview_dashcam_download(
    ApiPath(id, route): ApiPath,
    Extension(LogSources {
        dashcam: source, ..
    }): Extension<LogSources>,
    RawQuery(query): RawQuery,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    #[cfg(unix)]
    return super::settings::respond(id, download::preview(source, route, query).await);
    #[cfg(not(unix))]
    {
        let _ = (source, route, query);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_DOWNLOAD,
    params(("route" = String, Path), ("revision" = String, Query),
        ("all" = bool, Query, description = "Select all except ids when true"),
        ("ids" = Option<String>, Query, description = "Comma-separated exact segment suffixes"),
        ("stamp" = String, Query), ("kinds" = String, Query, description = "Comma-separated file kinds from the preview")), responses(
    (status = 200, description = "One original file or an uncompressed archive of selected files", content((inline(Binary) = "application/octet-stream"),(inline(Binary) = "application/x-tar"))),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn download_dashcam(
    ApiPath(id, route): ApiPath,
    Extension(LogSources {
        dashcam: source, ..
    }): Extension<LogSources>,
    RawQuery(query): RawQuery,
    method: Method,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    #[cfg(unix)]
    return download::attachment(source, route, query, method == Method::HEAD)
        .await
        .unwrap_or_else(|code| super::settings::request_error(id, code));
    #[cfg(not(unix))]
    {
        let _ = (source, route, query, method);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_SOURCES,
    params(("segment" = String, Path)), responses(
    (status = 200, description = "Available video and log inputs for one finished segment", body = DashcamSources),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_dashcam_sources(
    ApiPath(id, segment): ApiPath,
    Extension(LogSources {
        dashcam: source, ..
    }): Extension<LogSources>,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    #[cfg(unix)]
    return super::settings::respond(id, source.sources(segment).await);
    #[cfg(not(unix))]
    {
        let _ = (source, segment);
        unavailable(id)
    }
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = DASHCAM_FILE,
    params(("segment" = String, Path), ("kind" = DashcamKind, Path), ("Range" = Option<String>, Header)),
    responses(
    (status = 200, description = "Complete recording file", content((inline(Binary) = "application/octet-stream"),(inline(Binary) = "video/mp4"),(inline(Binary) = "video/mp2t"),(inline(Binary) = "video/h265"))),
    (status = 206, description = "Single byte range", content((inline(Binary) = "application/octet-stream"),(inline(Binary) = "video/mp4"),(inline(Binary) = "video/mp2t"),(inline(Binary) = "video/h265")), headers(("Content-Range" = String))),
    (status = 416, description = "Unsatisfiable byte range", headers(("Content-Range" = String))),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn read_dashcam_file(
    ApiPath(id, (segment, kind)): ApiPath<(String, DashcamKind)>,
    Extension(LogSources {
        dashcam: source, ..
    }): Extension<LogSources>,
    method: Method,
    headers: HeaderMap,
) -> Response {
    let Some(source) = source else {
        return unavailable(id);
    };
    #[cfg(unix)]
    {
        let (file, mime) = match source.file(segment, kind).await {
            Ok(pair) => pair,
            Err(code) => return super::settings::request_error(id, code),
        };
        super::file_range::serve(file, mime, &method, &headers)
            .await
            .unwrap_or_else(|_| unavailable(id))
    }
    #[cfg(not(unix))]
    {
        let _ = (source, segment, kind, method, headers);
        unavailable(id)
    }
}
