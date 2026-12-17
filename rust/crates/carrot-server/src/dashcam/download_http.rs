use super::{
    download_range::{Plan, Query},
    download_stream,
    file_routes::MetadataFiles,
    recordings::{self, Folder},
    Failure,
};
use crate::{
    http::{Body, RequestBody, ResponseBody},
    http_response::{boxed_body, response, text},
    static_assets,
    static_web::request::{byte_range, condition, FileRequest},
    Error,
};
use hyper::{
    header::{self, HeaderValue},
    Method, Request, Response, StatusCode,
};
use std::sync::Arc;
use tokio::io::AsyncSeekExt;

enum Route<'a> {
    Preview,
    Archive,
    Artifact(&'a str, &'a str),
}

fn decode(value: &str) -> std::borrow::Cow<'_, str> {
    percent_encoding::percent_decode_str(value).decode_utf8_lossy()
}

fn route(path: &str) -> Option<Route<'_>> {
    let mut parts = path.strip_prefix('/')?.split('/');
    if decode(parts.next()?) != "api" || decode(parts.next()?) != "dashcam" {
        return None;
    }
    match decode(parts.next()?).as_ref() {
        "download-preview" if parts.next().is_none() => Some(Route::Preview),
        "download-range" if parts.next().is_none() => Some(Route::Archive),
        "download" => {
            let segment = parts.next().filter(|value| !value.is_empty())?;
            let kind = parts.next().filter(|value| !value.is_empty())?;
            parts
                .next()
                .is_none()
                .then_some(Route::Artifact(segment, kind))
        }
        _ => None,
    }
}

fn failure(error: Failure, head: bool) -> Response<ResponseBody> {
    let (status, message) = match error {
        Failure::Http { status, message } => (
            StatusCode::from_u16(status).unwrap_or(StatusCode::INTERNAL_SERVER_ERROR),
            message,
        ),
        _ => (
            StatusCode::INTERNAL_SERVER_ERROR,
            "dashcam download failed".into(),
        ),
    };
    text(status, &message, head).map(boxed_body)
}

pub(crate) async fn dispatch(
    request: &Request<RequestBody>,
    files: &Arc<MetadataFiles>,
) -> Option<Response<ResponseBody>> {
    let route = route(request.uri().path())?;
    let head = request.method() == Method::HEAD;
    let allow_head = matches!(route, Route::Artifact(..));
    let mut result = if request.method() != Method::GET && !(head && allow_head) {
        let mut response = text(
            StatusCode::METHOD_NOT_ALLOWED,
            "405: Method Not Allowed",
            head,
        )
        .map(boxed_body);
        response.headers_mut().insert(
            header::ALLOW,
            HeaderValue::from_static(if allow_head { "GET,HEAD" } else { "GET" }),
        );
        response
    } else {
        let result = match route {
            Route::Preview | Route::Archive => {
                range(request, files, matches!(route, Route::Preview)).await
            }
            Route::Artifact(segment, kind) => {
                single(request, Arc::clone(files), &decode(segment), &decode(kind)).await
            }
        };
        result.unwrap_or_else(|error| failure(error, head))
    };
    result
        .headers_mut()
        .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    result.headers_mut().insert(
        header::X_CONTENT_TYPE_OPTIONS,
        HeaderValue::from_static("nosniff"),
    );
    Some(result)
}

async fn range(
    request: &Request<RequestBody>,
    files: &MetadataFiles,
    preview: bool,
) -> Result<Response<ResponseBody>, Failure> {
    let query = Query::parse(request.uri().query().unwrap_or_default())?;
    let filename = query.filename.clone();
    let service = Arc::clone(&files.service);
    let plan = tokio::task::spawn_blocking(move || Plan::build(&service, query))
        .await
        .map_err(|error| Error::Source(error.to_string()))??;
    if preview {
        let json = serde_json::to_vec(&plan).map_err(|error| Error::Source(error.to_string()))?;
        return Ok(response(
            StatusCode::OK,
            json,
            "application/json; charset=utf-8",
            false,
        )
        .map(boxed_body));
    }
    if plan.file_count == 0 {
        return Err(Failure::http(404, "no recordings available for this range"));
    }
    Response::builder()
        .header(header::CONTENT_TYPE, "application/x-tar")
        .header(
            header::CONTENT_DISPOSITION,
            format!("attachment; filename=\"{filename}\""),
        )
        .body(download_stream::archive(files.service.root.clone(), plan))
        .map_err(|error| Error::Source(error.to_string()).into())
}

// A resume request for a replaced recording must receive the full new
// representation. The shared static-file helper handles date validators.
fn recording_range(
    request: &FileRequest,
    size: u64,
    modified: f64,
    etag: &str,
) -> Result<Option<(u64, u64)>, ()> {
    if request
        .header(header::IF_RANGE)
        .is_some_and(|value| value != etag && request.date(header::IF_RANGE).is_none())
    {
        return Ok(None);
    }
    let range = byte_range(request, size, modified)?;
    if range.is_some() {
        let raw = request.header(header::RANGE).ok_or(())?;
        if raw
            .strip_prefix("bytes=-")
            .is_some_and(|suffix| suffix.bytes().all(|b| b == b'0'))
        {
            return Err(());
        }
    }
    Ok(range)
}

async fn single(
    request: &Request<RequestBody>,
    files: Arc<MetadataFiles>,
    segment: &str,
    kind: &str,
) -> Result<Response<ResponseBody>, Failure> {
    if !recordings::valid_segment(segment) {
        return Err(Failure::http(400, "bad segment name"));
    }
    let directory = segment.to_owned();
    let kind = kind.trim().to_owned();
    let (file, metadata, name, mime) = tokio::task::spawn_blocking(move || {
        let missing = || Failure::http(404, "artifact not found");
        let folder = Folder::completed(&files.service.root, &directory).map_err(|_| missing())?;
        let (name, _) = folder.select(&kind).ok_or_else(missing)?;
        let (file, metadata) = folder.open_file(name).map_err(|_| missing())?;
        Ok::<_, Failure>((file, metadata, name, files.mime.content_type(name)?))
    })
    .await
    .map_err(|error| Error::Source(error.to_string()))??;

    let request = FileRequest::from_request(request);
    let empty = || boxed_body(Body::default());
    let size = metadata.len();
    let etag = static_assets::etag(&metadata)?;
    let modified = static_assets::modified_seconds(&metadata)?;
    let mut response = Response::builder()
        .header(
            header::CONTENT_DISPOSITION,
            format!("attachment; filename=\"{segment}--{name}\""),
        )
        .header(header::ETAG, &etag)
        .header(
            header::LAST_MODIFIED,
            static_assets::last_modified(&metadata)?,
        );
    let body = if let Some(status) = condition(&request, &etag, modified) {
        response = response.status(status);
        empty()
    } else {
        match recording_range(&request, size, modified, &etag) {
            Err(()) => {
                response = response
                    .status(StatusCode::RANGE_NOT_SATISFIABLE)
                    .header(header::CONTENT_RANGE, format!("bytes */{size}"));
                empty()
            }
            Ok(range) => {
                let (offset, count) = range.unwrap_or((0, size));
                response = response
                    .header(header::ACCEPT_RANGES, "bytes")
                    .header(header::CONTENT_LENGTH, count)
                    .header(header::CONTENT_TYPE, mime);
                if range.is_some() {
                    response = response.status(StatusCode::PARTIAL_CONTENT).header(
                        header::CONTENT_RANGE,
                        format!("bytes {offset}-{}/{size}", offset + count - 1),
                    );
                }
                if request.head {
                    empty()
                } else {
                    let mut file = tokio::fs::File::from_std(file);
                    if offset > 0 {
                        file.seek(std::io::SeekFrom::Start(offset))
                            .await
                            .map_err(Error::from)?;
                    }
                    download_stream::recording(file, count)
                }
            }
        }
    };
    response
        .body(body)
        .map_err(|error| Error::Source(error.to_string()).into())
}
