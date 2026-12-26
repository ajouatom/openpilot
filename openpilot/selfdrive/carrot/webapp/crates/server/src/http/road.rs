//! Carrot Vision and the driver camera over the web's own port. Several browsers can
//! watch, and each connection stands alone: it can end and return at any moment.
use super::{RequestId, failure};
use axum::{
    Extension,
    extract::ws::{WebSocketUpgrade, rejection::WebSocketUpgradeRejection},
    http::StatusCode,
    response::Response,
};
use carrot_protocol::ErrorCode;

#[cfg(target_os = "linux")]
pub use crate::road::RoadHub;
#[cfg(not(target_os = "linux"))]
#[derive(Clone)]
pub enum RoadHub {}

pub(super) const ROAD_VIDEO: &str = "/api/v1/drive/video";
pub(super) const DRIVER_CAMERA: &str = "/api/v1/system/driver-camera/video";

#[derive(Clone)]
pub(super) struct Cabin(pub Option<RoadHub>);

/// Text messages are RoadVideoEvent. The browser answers every message with an
/// empty one, which is how a slow or lost browser is noticed.
///
/// Binary messages start with their kind. Numbers are little endian.
/// 1: a new format, as the length of its media type, the type and the MP4 initialization.
/// 2: a scene, as `[u32 number][u8 facts][u32 length][values][MP4 fragment]`.
/// 3: values alone, as `[u32 number][u8 facts][values]`, without a camera or while the
/// link is too slow for every picture.
/// Fact 1 is a key picture and fact 2 the wide camera. Numbers only rise until the
/// camera starts again, and the video time is the number divided by 20.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = ROAD_VIDEO, responses(
    (status = 101, description = "Road video and its status"),
    (status = 503, description = "Too many viewers, or no video source", body = carrot_protocol::ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Upgrade refused", body = carrot_protocol::ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn road_video(
    Extension(id): Extension<RequestId>,
    Extension(hub): Extension<Option<RoadHub>>,
    ws: Result<WebSocketUpgrade, WebSocketUpgradeRejection>,
) -> Response {
    watch(id, hub, ws)
}

/// The driver camera while the car is off, in the same form as the road video. The
/// cameras run only while somebody watches, and the car cannot start driving until
/// they stop. Switching the car on ends the preview first.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = DRIVER_CAMERA, responses(
    (status = 101, description = "Driver camera video and its status"),
    (status = 503, description = "Too many viewers, or no video source", body = carrot_protocol::ApiError, content_type = "application/problem+json"),
    (status = "default", description = "Upgrade refused", body = carrot_protocol::ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn driver_camera(
    Extension(id): Extension<RequestId>,
    Extension(Cabin(hub)): Extension<Cabin>,
    ws: Result<WebSocketUpgrade, WebSocketUpgradeRejection>,
) -> Response {
    watch(id, hub, ws)
}

fn watch(
    id: RequestId,
    hub: Option<RoadHub>,
    ws: Result<WebSocketUpgrade, WebSocketUpgradeRejection>,
) -> Response {
    let Ok(ws) = ws else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    #[cfg(target_os = "linux")]
    if let Some(viewer) = hub.and_then(|hub| hub.join()) {
        return ws
            .read_buffer_size(1024)
            .max_message_size(64)
            .max_frame_size(64)
            .write_buffer_size(0)
            .on_upgrade(move |socket| live::serve(socket, viewer));
    }
    #[cfg(not(target_os = "linux"))]
    let _ = (hub, ws);
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg(target_os = "linux")]
mod live {
    use crate::road::Viewer;
    use axum::extract::ws::{Message, WebSocket};
    use carrot_protocol::drive::{RoadVideoEvent, RoadVideoStatus};
    use std::{collections::VecDeque, time::Duration};
    use tokio::time::{Instant, sleep_until, timeout};

    /// Messages on their way at most. More would only wait in a buffer of the
    /// network and make the picture old.
    const WINDOW: usize = 8;
    /// The browser takes a connection for lost after three missing ones.
    const BEAT: Duration = Duration::from_millis(500);
    /// A browser that answers nothing for this long is gone.
    const LOST: Duration = Duration::from_secs(5);

    pub(super) async fn serve(mut socket: WebSocket, mut viewer: Viewer) {
        // When each message without an answer was sent.
        let mut waiting = VecDeque::with_capacity(WINDOW);
        let mut heard = Instant::now();
        let mut beat = Instant::now();
        let mut told = None;
        loop {
            let status = viewer.status();
            let message = if told != Some(status) || Instant::now() >= beat {
                told = Some(status);
                Some(event(status))
            } else if waiting.len() < WINDOW {
                viewer
                    .next(waiting.len() <= WINDOW / 2)
                    .map(Message::Binary)
            } else {
                None
            };
            if let Some(message) = message {
                if !matches!(timeout(LOST, socket.send(message)).await, Ok(Ok(()))) {
                    return;
                }
                let now = Instant::now();
                waiting.push_back(now);
                beat = now + BEAT;
                continue;
            }
            tokio::select! {
                incoming = socket.recv() => match incoming {
                    Some(Ok(Message::Close(_)) | Err(_)) | None => return,
                    Some(Ok(_)) => {
                        heard = Instant::now();
                        if let Some(sent) = waiting.pop_front() {
                            viewer.answered(heard - sent);
                        }
                    }
                },
                () = viewer.changed(), if waiting.len() < WINDOW => (),
                () = sleep_until(beat) => (),
                () = sleep_until(heard + LOST) => return,
            }
        }
    }

    fn event(status: RoadVideoStatus) -> Message {
        let text = serde_json::to_string(&RoadVideoEvent { status }).expect("a plain value");
        Message::Text(text.into())
    }
}
