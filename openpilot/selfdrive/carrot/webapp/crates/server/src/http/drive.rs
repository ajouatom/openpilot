//! Only the SDP handshake crosses this route. Session ownership stays in carrot_webrtcd.
use super::{RequestId, failure, invalid_json};
#[cfg(unix)]
use axum::response::IntoResponse;
use axum::{
    Extension, Json, extract::rejection::JsonRejection, http::StatusCode, response::Response,
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
#[cfg(any(feature = "openapi", unix))]
use carrot_protocol::drive::DriveStreamAnswer;
use carrot_protocol::{ErrorCode, drive::DriveStreamOffer};

#[cfg(unix)]
mod upstream;
#[cfg(unix)]
pub use upstream::DriveRelay;
#[cfg(not(unix))]
#[derive(Clone)]
pub enum DriveRelay {}
#[cfg(not(unix))]
impl DriveRelay {
    pub(crate) fn port(&self) -> u16 {
        match *self {}
    }
}

pub(super) const DRIVE_STREAM: &str = "/api/v1/drive/stream";
pub(super) const MAX_SIGNAL: usize = 64 * 1024;

fn valid_identifier(value: &str) -> bool {
    // Reject values the daemon would truncate or normalize to another owner's key.
    (1..=128).contains(&value.len())
        && value.trim_matches('-') == value
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"._:-".contains(&b))
}

// Check the expected media sections before a malformed offer can replace a
// running session. The WebRTC endpoints still own ICE, codec and SDP parsing.
fn valid_sdp(sdp: &str, direction: &str) -> bool {
    let mut lines = sdp.lines();
    if lines.next() != Some("v=0") {
        return false;
    }
    let mut h264 = false;
    let (mut video, mut data, mut in_video, mut directed) = (false, false, false, false);
    for line in lines {
        // The Python endpoint also recognizes non-CRLF line separators.
        if line.contains(char::is_control) || line.contains(['\u{2028}', '\u{2029}']) {
            return false;
        }
        if let Some(media) = line.strip_prefix("m=") {
            let mut fields = media.split_ascii_whitespace();
            let kind = fields.next();
            let port = fields.next().and_then(|s| s.parse::<u16>().ok());
            if !matches!(port, Some(1..)) || fields.nth(1).is_none() {
                return false;
            }
            match kind {
                Some("video") if !video => {
                    video = true;
                    in_video = true;
                }
                Some("application") if !data => {
                    data = true;
                    in_video = false;
                }
                _ => return false,
            }
        } else if in_video {
            if let Some(map) = line.strip_prefix("a=rtpmap:") {
                h264 |= map
                    .split_ascii_whitespace()
                    .nth(1)
                    .is_some_and(|codec| codec.eq_ignore_ascii_case("H264/90000"));
            }
            match line {
                value if value == direction => directed = true,
                "a=recvonly" | "a=sendonly" | "a=sendrecv" | "a=inactive" => return false,
                _ => {}
            }
        }
    }
    video && data && directed && (direction != "a=recvonly" || h264)
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = DRIVE_STREAM, request_body = DriveStreamOffer, responses(
    (status = 200, description = "Road video answer for this attempt", body = DriveStreamAnswer),
    (status = 409, description = "Another device owns the stream", body = ApiError, content_type = "application/problem+json"),
    (status = 502, description = "Invalid service response", body = ApiError, content_type = "application/problem+json"),
    (status = 503, description = "Service unavailable", body = ApiError, content_type = "application/problem+json"),
    (status = 504, description = "Negotiation timed out", body = ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn create_drive_stream(
    Extension(id): Extension<RequestId>,
    Extension(relay): Extension<Option<DriveRelay>>,
    body: Result<Json<DriveStreamOffer>, JsonRejection>,
) -> Response {
    let offer = match body {
        Ok(Json(offer)) => offer,
        Err(error) => return invalid_json(id, error),
    };
    if !valid_identifier(&offer.device_id)
        || !valid_identifier(&offer.tab_id)
        || !valid_identifier(&offer.attempt_id)
        || !valid_sdp(&offer.sdp, "a=recvonly")
    {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    }
    #[cfg(unix)]
    if let Some(relay) = relay {
        return match relay.negotiate(offer).await {
            Ok(answer) => Json(answer).into_response(),
            Err(StatusCode::CONFLICT) => failure(id, StatusCode::CONFLICT, ErrorCode::Conflict),
            Err(status) => failure(id, status, ErrorCode::Unavailable),
        };
    }
    #[cfg(not(unix))]
    let _ = relay;
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}
