//! HTTP views over the host's two independent log catalogs.
#[cfg(any(feature = "openapi", target_os = "linux"))]
use super::dashcam::Binary;
#[cfg(unix)]
use super::settings::{request_error, respond};
use super::{
    ApiPath, Dashcam, RecordingLibrary, RequestId,
    dashcam::{page, unavailable},
};
#[cfg(target_os = "linux")]
use crate::dashcam::media::{self, Format};
#[cfg(unix)]
use axum::http::{HeaderValue, header};
use axum::{
    Extension,
    extract::RawQuery,
    http::{HeaderMap, Method, StatusCode},
    response::{IntoResponse, Response},
};
use carrot_protocol::ErrorCode;
#[cfg(feature = "openapi")]
use carrot_protocol::{
    ApiError,
    dashcam::{ScreenRecordingInfo, ScreenRecordings},
};

pub(super) const RECORDINGS: &str = "/api/v1/logs/recordings";
pub(super) const RECORDING_INFO: &str = "/api/v1/logs/recordings/{id}/info";
pub(super) const RECORDING_VIDEO: &str = "/api/v1/logs/recordings/{id}/video";
pub(super) const RECORDING_DOWNLOAD: &str = "/api/v1/logs/recordings/{id}/download";
pub(super) const RECORDING_THUMBNAIL: &str = "/api/v1/logs/recordings/{id}/thumbnail";
pub(super) const RECORDING_DELETE: &str = "/api/v1/logs/recordings/{id}";

#[derive(Clone, Default)]
pub(super) struct LogSources {
    pub dashcam: Option<Dashcam>,
    pub recordings: Option<RecordingLibrary>,
    #[cfg(target_os = "linux")]
    pub media: Option<std::sync::Arc<media::Media>>,
}

#[cfg(target_os = "linux")]
fn media_error(id: RequestId, error: media::Error) -> Response {
    match error {
        media::Error::Missing => request_error(id, ErrorCode::NotFound),
        media::Error::Busy | media::Error::Unavailable => unavailable(id),
    }
}

impl LogSources {
    pub(super) fn media_enabled(&self) -> bool {
        #[cfg(target_os = "linux")]
        return self.media.is_some();
        #[cfg(not(target_os = "linux"))]
        false
    }

    #[cfg(target_os = "linux")]
    pub(super) async fn render(
        &self,
        id: RequestId,
        file: std::fs::File,
        format: Format,
    ) -> Response {
        let Some(media) = self.media.as_ref() else {
            return unavailable(id);
        };
        match media.render(file, format, false).await.map(Binary) {
            Ok(Binary(bytes)) => (
                [
                    (header::CONTENT_TYPE, "image/jpeg"),
                    (header::X_CONTENT_TYPE_OPTIONS, "nosniff"),
                    // Finished recordings do not change, so scrolling back stays off the device.
                    (header::CACHE_CONTROL, "private, max-age=3600"),
                ],
                bytes,
            )
                .into_response(),
            Err(error) => media_error(id, error),
        }
    }

    #[cfg(target_os = "linux")]
    pub(super) async fn preview(
        &self,
        id: RequestId,
        file: std::fs::File,
        format: Format,
    ) -> Result<std::fs::File, Response> {
        let media = self.media.as_ref().ok_or_else(|| unavailable(id))?;
        media
            .preview(file, format)
            .await
            .map_err(|error| media_error(id, error))
    }

    #[cfg(target_os = "linux")]
    pub(super) async fn remux(
        &self,
        id: RequestId,
        file: std::fs::File,
    ) -> Result<std::fs::File, Response> {
        let media = self.media.as_ref().ok_or_else(|| unavailable(id))?;
        media
            .remux(file)
            .await
            .map_err(|error| media_error(id, error))
    }
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=RECORDINGS,
    params(("offset" = u32, Query), ("limit" = u32, Query, minimum = 1, maximum = 100),
        ("order" = Option<String>, Query, description = "asc or desc by modification time. Default desc")), responses(
    (status=200, description="Screen recordings in modification order", body=ScreenRecordings),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn read_screen_recordings(
    Extension(id): Extension<RequestId>,
    Extension(logs): Extension<LogSources>,
    RawQuery(query): RawQuery,
) -> Response {
    let Some(library) = logs.recordings else {
        return unavailable(id);
    };
    let Some((offset, limit, desc)) = page(query, false) else {
        return super::failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    #[cfg(unix)]
    return respond(id, library.page(offset, limit, desc).await);
    #[cfg(not(unix))]
    {
        let _ = (library, offset, limit, desc);
        unavailable(id)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=RECORDING_INFO,
    params(("id"=String,Path)), responses(
    (status=200, description="File details and available movie metadata", body=ScreenRecordingInfo),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn read_screen_recording_info(
    ApiPath(id, key): ApiPath,
    Extension(logs): Extension<LogSources>,
) -> Response {
    let Some(library) = logs.recordings else {
        return unavailable(id);
    };
    #[cfg(unix)]
    return respond(id, library.info(key).await);
    #[cfg(not(unix))]
    {
        let _ = (library, key);
        unavailable(id)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(delete, path=RECORDING_DELETE,
    params(("id"=String,Path)), responses(
    (status=204, description="Removed the specified finalized file"),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn delete_screen_recording(
    ApiPath(id, key): ApiPath,
    Extension(logs): Extension<LogSources>,
) -> Response {
    let Some(library) = logs.recordings else {
        return unavailable(id);
    };
    #[cfg(unix)]
    return match library.remove(key).await {
        Ok(()) => StatusCode::NO_CONTENT.into_response(),
        Err(code) => request_error(id, code),
    };
    #[cfg(not(unix))]
    {
        let _ = (library, key);
        unavailable(id)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=RECORDING_THUMBNAIL,
    params(("id"=String,Path)), responses(
    (status=200, description="Screen recording thumbnail", body=inline(Binary),content_type="image/jpeg"),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn screen_recording_thumbnail(
    ApiPath(id, key): ApiPath,
    Extension(logs): Extension<LogSources>,
) -> Response {
    #[cfg(target_os = "linux")]
    {
        let Some(library) = logs.recordings.as_ref().filter(|_| logs.media_enabled()) else {
            return unavailable(id);
        };
        let (entry, file) = match library.file(key).await {
            Ok(pair) => pair,
            Err(code) => return request_error(id, code),
        };
        let format = match entry.ext.as_str() {
            "mp4" | "mov" => Format::Mov,
            "ts" => Format::Ts,
            "mkv" => Format::Matroska,
            "avi" => Format::Avi,
            "hevc" => Format::Hevc,
            _ => return unavailable(id),
        };
        logs.render(id, file, format).await
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (key, logs);
        unavailable(id)
    }
}

#[cfg(unix)]
fn attachment(name: &str) -> Option<HeaderValue> {
    use std::fmt::Write;
    if name
        .bytes()
        .all(|byte| byte.is_ascii_alphanumeric() || b"-._".contains(&byte))
    {
        return HeaderValue::from_str(&format!("attachment; filename=\"{name}\"")).ok();
    }
    let mut fallback = String::new();
    let mut encoded = String::new();
    for byte in name.bytes() {
        if byte.is_ascii_alphanumeric() || b"-._".contains(&byte) {
            fallback.push(byte as char);
            encoded.push(byte as char);
        } else {
            fallback.push('_');
            write!(encoded, "%{byte:02X}").ok()?;
        }
    }
    HeaderValue::from_str(&format!(
        "attachment; filename=\"{fallback}\"; filename*=UTF-8''{encoded}"
    ))
    .ok()
}

async fn serve(
    ApiPath(id, key): ApiPath,
    logs: LogSources,
    method: Method,
    headers: HeaderMap,
    download: bool,
) -> Response {
    let Some(library) = logs.recordings else {
        return unavailable(id);
    };
    #[cfg(unix)]
    {
        let (entry, file) = match library.file(key).await {
            Ok(pair) => pair,
            Err(code) => return request_error(id, code),
        };
        let mime = match entry.ext.as_str() {
            "mp4" => "video/mp4",
            "mov" => "video/quicktime",
            "ts" => "video/mp2t",
            "mkv" => "video/x-matroska",
            "avi" => "video/x-msvideo",
            "hevc" => "video/h265",
            _ => return unavailable(id),
        };
        let Ok(mut response) = super::file_range::serve(file, mime, &method, &headers).await else {
            return unavailable(id);
        };
        if download && response.status().is_success() {
            let Some(value) = attachment(&entry.name) else {
                return unavailable(id);
            };
            response
                .headers_mut()
                .insert(header::CONTENT_DISPOSITION, value);
        }
        response
    }
    #[cfg(not(unix))]
    {
        let _ = (library, key, method, headers, download);
        unavailable(id)
    }
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=RECORDING_VIDEO,
    params(("id"=String,Path)), responses(
    (status=200, description="Complete screen recording", content((inline(Binary) = "video/mp4"),(inline(Binary) = "video/quicktime"),(inline(Binary) = "video/mp2t"),(inline(Binary) = "video/x-matroska"),(inline(Binary) = "video/x-msvideo"),(inline(Binary) = "video/h265"))),
    (status=206, description="Single byte range", content((inline(Binary) = "video/mp4"),(inline(Binary) = "video/quicktime"),(inline(Binary) = "video/mp2t"),(inline(Binary) = "video/x-matroska"),(inline(Binary) = "video/x-msvideo"),(inline(Binary) = "video/h265")),headers(("Content-Range" = String))),
    (status=416, description="Range outside the file"),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn play_screen_recording(
    path: ApiPath,
    Extension(logs): Extension<LogSources>,
    method: Method,
    headers: HeaderMap,
) -> Response {
    serve(path, logs, method, headers, false).await
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=RECORDING_DOWNLOAD,
    params(("id"=String,Path)), responses(
    (status=200, description="Complete screen recording", content((inline(Binary) = "video/mp4"),(inline(Binary) = "video/quicktime"),(inline(Binary) = "video/mp2t"),(inline(Binary) = "video/x-matroska"),(inline(Binary) = "video/x-msvideo"),(inline(Binary) = "video/h265"))),
    (status=206, description="Single byte range", content((inline(Binary) = "video/mp4"),(inline(Binary) = "video/quicktime"),(inline(Binary) = "video/mp2t"),(inline(Binary) = "video/x-matroska"),(inline(Binary) = "video/x-msvideo"),(inline(Binary) = "video/h265")),headers(("Content-Range" = String))),
    (status=416, description="Range outside the file"),
    (status="default",description="Request failed",body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn download_screen_recording(
    path: ApiPath,
    Extension(logs): Extension<LogSources>,
    method: Method,
    headers: HeaderMap,
) -> Response {
    serve(path, logs, method, headers, true).await
}
