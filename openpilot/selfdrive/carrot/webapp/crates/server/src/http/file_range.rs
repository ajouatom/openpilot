//! Single-range responses for regular files already opened by a trusted caller.

use axum::{
    body::Body,
    http::{HeaderMap, Method, StatusCode, header},
    response::Response,
};
use futures_util::stream::try_unfold;
use std::{
    fs::File,
    io::{self, SeekFrom},
    ops::Range,
};
use tokio::io::{AsyncReadExt, AsyncSeekExt};

const CHUNK: usize = 64 * 1024;

fn single_range<'a>(method: &Method, headers: &'a HeaderMap) -> Option<&'a str> {
    // We have no strong validator to match If-Range. Serve the full file instead.
    if method != Method::GET || headers.contains_key(header::IF_RANGE) {
        return None;
    }
    let mut fields = headers.get_all(header::RANGE).into_iter();
    let (unit, spec) = fields.next()?.to_str().ok()?.trim().split_once('=')?;
    if fields.next().is_some() || !unit.eq_ignore_ascii_case("bytes") || spec.contains(',') {
        return None;
    }
    Some(spec.trim())
}

fn decimal(value: &str) -> Option<u64> {
    if value.is_empty() || !value.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    // An overflowing position is beyond EOF. A suffix that large covers the file.
    Some(value.parse().unwrap_or(u64::MAX))
}

fn resolve(spec: &str, size: u64) -> Option<Range<u64>> {
    let (first, last) = spec.split_once('-')?;
    let range = if first.is_empty() {
        size.saturating_sub(decimal(last)?)..size
    } else {
        let end = if last.is_empty() {
            size
        } else {
            decimal(last)?.saturating_add(1).min(size)
        };
        decimal(first)?..end
    };
    (!range.is_empty()).then_some(range)
}

fn stream(file: tokio::fs::File, len: u64) -> Body {
    // Read only on demand. Growth cannot extend the response and truncation
    // fails the body instead of silently violating the advertised length.
    Body::from_stream(try_unfold(
        (file, len),
        |(mut file, remaining)| async move {
            if remaining == 0 {
                return Ok::<_, io::Error>(None);
            }
            let count = remaining.min(CHUNK as u64);
            let mut bytes = vec![0; count as usize];
            file.read_exact(&mut bytes).await?;
            Ok(Some((bytes, (file, remaining - count))))
        },
    ))
}

pub(super) async fn serve(
    file: File,
    mime: &'static str,
    method: &Method,
    headers: &HeaderMap,
) -> io::Result<Response> {
    let mut file = tokio::fs::File::from_std(file);
    let metadata = file.metadata().await?;
    if !metadata.is_file() {
        return Err(io::ErrorKind::InvalidInput.into());
    }
    let size = metadata.len();
    let mut response = Response::builder()
        .header(header::CONTENT_TYPE, mime)
        .header(header::ACCEPT_RANGES, "bytes")
        .header(header::CACHE_CONTROL, "no-store")
        .header(header::X_CONTENT_TYPE_OPTIONS, "nosniff");
    let range = if let Some(spec) = single_range(method, headers) {
        let Some(range) = resolve(spec, size) else {
            return response
                .status(StatusCode::RANGE_NOT_SATISFIABLE)
                .header(header::CONTENT_RANGE, format!("bytes */{size}"))
                .header(header::CONTENT_LENGTH, 0)
                .body(Body::empty())
                .map_err(io::Error::other);
        };
        response = response.status(StatusCode::PARTIAL_CONTENT).header(
            header::CONTENT_RANGE,
            format!("bytes {}-{}/{size}", range.start, range.end - 1),
        );
        range
    } else {
        0..size
    };
    let len = range.end - range.start;
    let body = if method == Method::HEAD || len == 0 {
        Body::empty()
    } else {
        file.seek(SeekFrom::Start(range.start)).await?;
        stream(file, len)
    };
    response
        .header(header::CONTENT_LENGTH, len)
        .body(body)
        .map_err(io::Error::other)
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::body::to_bytes;
    use futures_util::StreamExt;
    use std::io::{Seek, Write};

    fn fixture(data: &[u8]) -> File {
        let path = std::env::temp_dir().join(format!("cw-range-{}", getrandom::u64().unwrap()));
        let mut file = File::create_new(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        file.write_all(data).unwrap();
        file
    }

    async fn request(method: Method, ranges: &[&str], conditional: bool) -> Response {
        let mut headers = HeaderMap::new();
        for value in ranges {
            headers.append(header::RANGE, value.parse().unwrap());
        }
        if conditional {
            headers.insert(header::IF_RANGE, "\"old\"".parse().unwrap());
        }
        serve(fixture(b"abcdef"), "video/mp4", &method, &headers)
            .await
            .unwrap()
    }

    #[tokio::test]
    async fn partial_content_uses_inclusive_positions() {
        for (spec, selection, data) in [
            ("bytes=1-3", "1-3", "bcd"),
            ("BYTES=4-", "4-5", "ef"),
            ("bytes=-1", "5-5", "f"),
            ("bytes=2-18446744073709551616", "2-5", "cdef"),
            ("bytes=-18446744073709551616", "0-5", "abcdef"),
        ] {
            let response = request(Method::GET, &[spec], false).await;
            assert_eq!(response.status(), StatusCode::PARTIAL_CONTENT);
            let headers = response.headers();
            assert_eq!(
                headers[header::CONTENT_RANGE],
                format!("bytes {selection}/6")
            );
            assert_eq!(headers[header::CONTENT_LENGTH], data.len().to_string());
            assert_eq!(headers[header::CONTENT_TYPE], "video/mp4");
            assert_eq!(headers[header::ACCEPT_RANGES], "bytes");
            assert_eq!(headers[header::CACHE_CONTROL], "no-store");
            assert_eq!(to_bytes(response.into_body(), 6).await.unwrap(), data);
        }
    }

    #[tokio::test]
    async fn full_file_fallback_and_head() {
        let cases: &[(&[&str], bool)] = &[
            (&[], false),
            (&["pages=1-2"], false),
            (&["bytes=0-1,3-4"], false),
            (&["bytes=0-1", "bytes=3-4"], false),
            (&["bytes=0-1"], true),
        ];
        for &(ranges, conditional) in cases {
            let response = request(Method::GET, ranges, conditional).await;
            assert_eq!(response.status(), StatusCode::OK);
            assert!(!response.headers().contains_key(header::CONTENT_RANGE));
            assert_eq!(response.headers()[header::CONTENT_LENGTH], "6");
            assert_eq!(to_bytes(response.into_body(), 6).await.unwrap(), "abcdef");
        }
        let head = request(Method::HEAD, &["bytes=1-2"], false).await;
        assert_eq!(head.status(), StatusCode::OK);
        assert_eq!(head.headers()[header::CONTENT_LENGTH], "6");
        assert!(to_bytes(head.into_body(), 0).await.unwrap().is_empty());
    }

    #[tokio::test]
    async fn unsatisfiable_or_invalid_single_range() {
        for spec in ["6-", "3-2", "-0", "-", "+1-3", "18446744073709551616-"] {
            let response = request(Method::GET, &[&format!("bytes={spec}")], false).await;
            assert_eq!(response.status(), StatusCode::RANGE_NOT_SATISFIABLE);
            assert_eq!(response.headers()[header::CONTENT_RANGE], "bytes */6");
            assert_eq!(response.headers()[header::CONTENT_LENGTH], "0");
            assert!(to_bytes(response.into_body(), 0).await.unwrap().is_empty());
        }
        let mut headers = HeaderMap::new();
        headers.insert(header::RANGE, "bytes=-1".parse().unwrap());
        let empty = serve(fixture(b""), "video/mp4", &Method::GET, &headers)
            .await
            .unwrap();
        assert_eq!(empty.status(), StatusCode::RANGE_NOT_SATISFIABLE);
        assert_eq!(empty.headers()[header::CONTENT_RANGE], "bytes */0");
    }

    #[tokio::test]
    async fn changes_after_headers_cannot_silently_change_body_length() {
        for new_len in [2, 20] {
            let file = fixture(b"abcd");
            let writer = file.try_clone().unwrap();
            let response = serve(file, "video/mp4", &Method::GET, &HeaderMap::new())
                .await
                .unwrap();
            writer.set_len(new_len).unwrap();
            let body = to_bytes(response.into_body(), 20).await;
            if new_len < 4 {
                assert!(body.is_err());
            } else {
                assert_eq!(body.unwrap(), "abcd");
            }
        }
    }

    #[tokio::test]
    async fn dropping_after_one_chunk_leaves_the_rest_unread() {
        let file = fixture(b"");
        file.set_len(10 * CHUNK as u64).unwrap();
        let mut cursor = file.try_clone().unwrap();
        let response = serve(file, "video/mp4", &Method::GET, &HeaderMap::new())
            .await
            .unwrap();
        let mut stream = response.into_body().into_data_stream();
        assert_eq!(cursor.stream_position().unwrap(), 0);
        let bytes = stream.next().await.unwrap().unwrap();
        assert!((1..=CHUNK).contains(&bytes.len()));
        drop(stream);
        assert_eq!(cursor.stream_position().unwrap(), bytes.len() as u64);
    }
}
