use super::{catalog, metadata, Failure, Service};
use crate::Value;
use hyper::header::{self, HeaderMap, HeaderValue};
use std::path::PathBuf;

pub(super) fn replay(
    service: &Service,
    segment: &Value,
    kind: &str,
) -> Result<(PathBuf, HeaderMap), Failure> {
    let segment = super::paths::safe_segment(segment)?;
    let directory = metadata::directory(service, &segment)?;
    let (path, name) = match kind {
        "rlog" => catalog::source_rlog(&directory)?,
        "qlog" => catalog::source_qlog(&directory)?,
        "video" => catalog::source_video(&directory)?,
        _ => return Err(Failure::http(404, "replay source not found")),
    };
    let content_type = if kind == "video" {
        if name.ends_with(".mp4") {
            "video/mp4"
        } else {
            "video/mp2t"
        }
    } else if name.ends_with(".zst") {
        "application/zstd"
    } else if name.ends_with(".bz2") {
        "application/x-bzip2"
    } else {
        "application/octet-stream"
    };
    let mut headers = HeaderMap::new();
    headers.insert(header::CONTENT_TYPE, HeaderValue::from_static(content_type));
    headers.insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    headers.insert(
        header::X_CONTENT_TYPE_OPTIONS,
        HeaderValue::from_static("nosniff"),
    );
    Ok((path, headers))
}
