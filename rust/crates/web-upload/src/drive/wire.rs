//! Requests, replies and retry rules of `drive_upload.py`, with no I/O so every rule is testable.
use super::DriveError;
use crate::compatibility::{strip, text};
use std::time::Duration;

const FOLDER_MIME: &str = "application/vnd.google-apps.folder";
pub(super) const RETRIES: u32 = 5;

/// OAuth token and Drive v3 endpoints (tests point these at a local fake).
pub(super) struct Endpoints {
    pub token: String,
    pub files: String,
    pub upload: String,
}
impl Default for Endpoints {
    fn default() -> Self {
        Self {
            token: "https://oauth2.googleapis.com/token".into(),
            files: "https://www.googleapis.com/drive/v3/files".into(),
            upload: "https://www.googleapis.com/upload/drive/v3/files".into(),
        }
    }
}

pub(super) struct Config {
    pub client_id: String,
    pub client_secret: String,
    pub refresh_token: String,
}
/// The three credentials of google_drive.json; None unless all are non-blank strings.
pub(super) fn parse_config(bytes: &[u8]) -> Option<Config> {
    let data: serde_json::Value = serde_json::from_slice(bytes).ok()?;
    let field = |key: &str| {
        let value = strip(data.get(key)?.as_str()?);
        (!value.is_empty()).then(|| value.to_owned())
    };
    Some(Config {
        client_id: field("client_id")?,
        client_secret: field("client_secret")?,
        refresh_token: field("refresh_token")?,
    })
}

pub(super) struct Call {
    pub method: &'static str,
    pub url: String,
    pub headers: Vec<(&'static str, String)>,
    pub body: Vec<u8>,
}
fn params(pairs: &[(&str, &str)]) -> String {
    url::form_urlencoded::Serializer::new(String::new())
        .extend_pairs(pairs)
        .finish()
}
fn json_call(method: &'static str, url: String, body: &serde_json::Value) -> Call {
    Call {
        method,
        url,
        headers: vec![("Content-Type", "application/json".into())],
        body: body.to_string().into_bytes(),
    }
}

pub(super) fn token_call(endpoints: &Endpoints, config: &Config) -> Call {
    Call {
        method: "POST",
        url: endpoints.token.clone(),
        headers: vec![("Content-Type", "application/x-www-form-urlencoded".into())],
        body: params(&[
            ("client_id", config.client_id.as_str()),
            ("client_secret", config.client_secret.as_str()),
            ("refresh_token", config.refresh_token.as_str()),
            ("grant_type", "refresh_token"),
        ])
        .into_bytes(),
    }
}
pub(super) fn access_token(status: u16, body: &[u8]) -> Result<String, DriveError> {
    let body: serde_json::Value = serde_json::from_slice(body).unwrap_or_default();
    match body.get("access_token").and_then(|token| token.as_str()) {
        Some(token) if status == 200 && !token.is_empty() => Ok(token.to_owned()),
        _ => Err(DriveError::Token {
            status,
            error: body
                .get("error")
                .and_then(|error| error.as_str())
                .unwrap_or("")
                .to_owned(),
        }),
    }
}

fn quote(value: &str) -> String {
    value.replace('\\', "\\\\").replace('\'', "\\'")
}
/// files.list for one name below one parent (the caller takes the first match).
pub(super) fn find_call(endpoints: &Endpoints, name: &str, parent: &str, folder: bool) -> Call {
    let mut query = format!(
        "name = '{}' and '{}' in parents and trashed = false",
        quote(name),
        quote(parent)
    );
    if folder {
        query += &format!(" and mimeType = '{FOLDER_MIME}'");
    }
    let query = params(&[
        ("q", query.as_str()),
        ("fields", "files(id,size)"),
        ("spaces", "drive"),
    ]);
    Call {
        method: "GET",
        url: format!("{}?{query}", endpoints.files),
        headers: Vec::new(),
        body: Vec::new(),
    }
}
pub(super) struct Found {
    pub id: String,
    pub size: Option<u64>,
}
pub(super) fn first_file(body: &[u8]) -> Option<Found> {
    let body: serde_json::Value = serde_json::from_slice(body).ok()?;
    let file = body.get("files")?.get(0)?;
    Some(Found {
        id: file.get("id")?.as_str()?.to_owned(),
        // Drive sends the size as a decimal string; folders have none
        size: file.get("size").and_then(|size| match size.as_str() {
            Some(digits) => digits.parse().ok(),
            None => size.as_u64(),
        }),
    })
}

pub(super) fn folder_call(endpoints: &Endpoints, name: &str, parent: &str) -> Call {
    json_call(
        "POST",
        format!("{}?fields=id", endpoints.files),
        &serde_json::json!({"name": name, "mimeType": FOLDER_MIME, "parents": [parent]}),
    )
}
pub(super) fn created_id(body: &[u8]) -> Option<String> {
    let body: serde_json::Value = serde_json::from_slice(body).ok()?;
    Some(body.get("id")?.as_str()?.to_owned())
}

/// Starts a resumable session: a new file below `parent`, or new content for the `existing` file id.
pub(super) fn session_call(
    endpoints: &Endpoints,
    name: &str,
    parent: &str,
    existing: Option<&str>,
    size: u64,
) -> Call {
    let mut call = match existing {
        None => json_call(
            "POST",
            format!("{}?uploadType=resumable", endpoints.upload),
            &serde_json::json!({"name": name, "parents": [parent]}),
        ),
        Some(id) => json_call(
            "PATCH",
            format!("{}/{id}?uploadType=resumable", endpoints.upload),
            &serde_json::json!({}),
        ),
    };
    call.headers
        .push(("X-Upload-Content-Length", size.to_string()));
    call
}

/// Content-Range of one chunk; an empty chunk only asks where the server stands.
pub(super) fn content_range(offset: u64, length: usize, size: u64) -> String {
    if length == 0 {
        format!("bytes */{size}")
    } else {
        format!("bytes {offset}-{}/{size}", offset + length as u64 - 1)
    }
}
/// Next byte to send from a 308 reply's Range header ("bytes=0-N"); 0 when nothing was stored.
pub(super) fn range_end(header: Option<&str>) -> u64 {
    header
        .and_then(|value| value.strip_prefix("bytes="))
        .and_then(|value| value.rsplit_once('-'))
        .and_then(|(_, end)| end.parse::<u64>().ok())
        .map_or(0, |end| end + 1)
}

#[derive(Debug, PartialEq)]
pub(super) enum Step {
    Done,
    Refresh,
    Backoff,
    Fail,
}
/// What an API call does with a reply: refresh on 401 once, back off on 429/5xx while attempts remain.
pub(super) fn after_call(status: u16, attempt: u32, refreshed: bool) -> Step {
    if status == 200 {
        Step::Done
    } else if status == 401 && !refreshed {
        Step::Refresh
    } else if (status == 429 || status >= 500) && attempt < RETRIES {
        Step::Backoff
    } else {
        Step::Fail
    }
}

#[derive(Debug, PartialEq)]
pub(super) enum ChunkStep {
    Complete,
    Resume,
    Expired,
    Retry,
    Fail,
}
/// What a chunk PUT leads to; `status` is None on a connection error and `failures` counts this one.
pub(super) fn after_chunk(status: Option<u16>, failures: u32) -> ChunkStep {
    match status {
        Some(200 | 201) => ChunkStep::Complete,
        Some(308) => ChunkStep::Resume,
        Some(404 | 410) => ChunkStep::Expired,
        _ if failures > RETRIES => ChunkStep::Fail,
        Some(status) if status < 500 && status != 429 => ChunkStep::Fail,
        _ => ChunkStep::Retry,
    }
}
pub(super) fn backoff(base: Duration, exponent: u32) -> Duration {
    base * 2_u32.pow(exponent)
}

/// A reply body the way Python prints it (`str` of the parsed JSON, or None).
pub(super) fn body_text(body: &[u8]) -> String {
    serde_json::from_slice::<crate::Value>(body)
        .ok()
        .and_then(|value| text(&value).ok())
        .unwrap_or_else(|| "None".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_needs_all_three_values() {
        for incomplete in [
            "",
            "[]",
            r#"{"client_id": "c", "client_secret": "s"}"#,
            r#"{"client_id": "c", "client_secret": "s", "refresh_token": " "}"#,
            r#"{"client_id": "c", "client_secret": "s", "refresh_token": 1}"#,
        ] {
            assert!(parse_config(incomplete.as_bytes()).is_none());
        }
        let config =
            parse_config(br#"{"client_id": " c ", "client_secret": "s", "refresh_token": "r\n"}"#)
                .unwrap();
        assert_eq!(
            [config.client_id, config.client_secret, config.refresh_token],
            ["c", "s", "r"]
        );
    }

    #[test]
    fn token_request_and_reply() {
        let config =
            parse_config(br#"{"client_id": "c&d", "client_secret": "s", "refresh_token": "1//r"}"#)
                .unwrap();
        let call = token_call(&Endpoints::default(), &config);
        assert_eq!(
            (call.method, call.url.as_str()),
            ("POST", "https://oauth2.googleapis.com/token")
        );
        assert_eq!(
            String::from_utf8(call.body).unwrap(),
            "client_id=c%26d&client_secret=s&refresh_token=1%2F%2Fr&grant_type=refresh_token"
        );
        assert_eq!(access_token(200, br#"{"access_token": "t"}"#).unwrap(), "t");
        for (status, body, message) in [
            (
                400,
                r#"{"error": "invalid_grant"}"#,
                "Google token refresh failed (400 invalid_grant); issue a new refresh token",
            ),
            (
                200,
                "{}",
                "Google token refresh failed (200 ); issue a new refresh token",
            ),
            (
                502,
                "<html>",
                "Google token refresh failed (502 ); issue a new refresh token",
            ),
        ] {
            assert_eq!(
                access_token(status, body.as_bytes())
                    .unwrap_err()
                    .to_string(),
                message
            );
        }
    }

    #[test]
    fn file_and_folder_requests() {
        let endpoints = Endpoints::default();
        let call = find_call(&endpoints, "it's", "root", true);
        let (base, query) = call.url.split_once('?').unwrap();
        assert_eq!(
            (call.method, base),
            ("GET", "https://www.googleapis.com/drive/v3/files")
        );
        let pairs: Vec<(String, String)> = url::form_urlencoded::parse(query.as_bytes())
            .into_owned()
            .collect();
        let expected = [
            (
                "q",
                "name = 'it\\'s' and 'root' in parents and trashed = false \
                 and mimeType = 'application/vnd.google-apps.folder'",
            ),
            ("fields", "files(id,size)"),
            ("spaces", "drive"),
        ];
        assert_eq!(
            pairs,
            expected.map(|(key, value)| (key.to_owned(), value.to_owned()))
        );
        assert!(!find_call(&endpoints, "a", "b", false)
            .url
            .contains("mimeType"));
        assert_eq!(quote("a\\b'c"), "a\\\\b\\'c");

        let call = folder_call(&endpoints, "r1", "root");
        assert_eq!(
            (call.method, call.url.as_str()),
            (
                "POST",
                "https://www.googleapis.com/drive/v3/files?fields=id"
            )
        );
        assert_eq!(
            serde_json::from_slice::<serde_json::Value>(&call.body).unwrap(),
            serde_json::json!({
                "name": "r1",
                "mimeType": "application/vnd.google-apps.folder",
                "parents": ["root"],
            })
        );
        assert_eq!(created_id(br#"{"id": "f1"}"#).as_deref(), Some("f1"));
        assert!(created_id(b"{}").is_none());

        let found = first_file(br#"{"files": [{"id": "a", "size": "10"}, {"id": "b"}]}"#).unwrap();
        assert_eq!((found.id.as_str(), found.size), ("a", Some(10)));
        assert_eq!(
            first_file(br#"{"files": [{"id": "d"}]}"#).unwrap().size,
            None
        );
        assert!(first_file(br#"{"files": []}"#).is_none());
        assert!(first_file(b"").is_none());
    }

    #[test]
    fn session_request_creates_or_replaces() {
        let endpoints = Endpoints::default();
        let call = session_call(&endpoints, "rlog.zst", "seg", None, 10);
        assert_eq!(
            (call.method, call.url.as_str()),
            (
                "POST",
                "https://www.googleapis.com/upload/drive/v3/files?uploadType=resumable"
            )
        );
        assert_eq!(
            serde_json::from_slice::<serde_json::Value>(&call.body).unwrap(),
            serde_json::json!({"name": "rlog.zst", "parents": ["seg"]})
        );
        assert!(call
            .headers
            .contains(&("X-Upload-Content-Length", "10".to_owned())));

        let call = session_call(&endpoints, "rlog.zst", "seg", Some("f1"), 12);
        assert_eq!(
            (call.method, call.url.as_str()),
            (
                "PATCH",
                "https://www.googleapis.com/upload/drive/v3/files/f1?uploadType=resumable"
            )
        );
        assert_eq!(call.body, b"{}");
        assert!(call
            .headers
            .contains(&("X-Upload-Content-Length", "12".to_owned())));
    }

    #[test]
    fn chunk_ranges() {
        assert_eq!(content_range(0, 4, 10), "bytes 0-3/10");
        assert_eq!(content_range(8, 2, 10), "bytes 8-9/10");
        assert_eq!(content_range(10, 0, 10), "bytes */10");
        assert_eq!(content_range(0, 0, 0), "bytes */0");
        assert_eq!(range_end(Some("bytes=0-3")), 4);
        assert_eq!(range_end(Some("bytes=0-8388607")), 8_388_608);
        for nothing in [
            None,
            Some(""),
            Some("bytes=0"),
            Some("0-3"),
            Some("bytes=0-x"),
        ] {
            assert_eq!(range_end(nothing), 0);
        }
    }

    #[test]
    fn api_call_retry_rules() {
        assert_eq!(after_call(200, 0, false), Step::Done);
        assert_eq!(after_call(401, 0, false), Step::Refresh);
        assert_eq!(after_call(401, 1, true), Step::Fail);
        for status in [429, 500, 503] {
            assert_eq!(after_call(status, 0, false), Step::Backoff);
            assert_eq!(after_call(status, RETRIES - 1, true), Step::Backoff);
            assert_eq!(after_call(status, RETRIES, false), Step::Fail);
        }
        for status in [201, 308, 400, 403, 404] {
            assert_eq!(after_call(status, 0, false), Step::Fail);
        }
        let delays: Vec<u64> = (0..RETRIES)
            .map(|attempt| backoff(Duration::from_secs(1), attempt).as_secs())
            .collect();
        assert_eq!(delays, [1, 2, 4, 8, 16]);
    }

    #[test]
    fn chunk_retry_rules() {
        for status in [200, 201] {
            assert_eq!(after_chunk(Some(status), 1), ChunkStep::Complete);
        }
        assert_eq!(after_chunk(Some(308), RETRIES + 1), ChunkStep::Resume);
        for status in [404, 410] {
            assert_eq!(after_chunk(Some(status), 1), ChunkStep::Expired);
        }
        for status in [None, Some(429), Some(500), Some(503)] {
            assert_eq!(after_chunk(status, 1), ChunkStep::Retry);
            assert_eq!(after_chunk(status, RETRIES), ChunkStep::Retry);
            assert_eq!(after_chunk(status, RETRIES + 1), ChunkStep::Fail);
        }
        for status in [400, 401, 403] {
            assert_eq!(after_chunk(Some(status), 1), ChunkStep::Fail);
        }
    }

    #[test]
    fn error_body_reads_like_python() {
        assert_eq!(
            body_text(br#"{"error": {"code": 403, "message": "it's full", "ok": false}}"#),
            r#"{'error': {'code': 403, 'message': "it's full", 'ok': False}}"#
        );
        assert_eq!(body_text(b"<html>"), "None");
    }
}
