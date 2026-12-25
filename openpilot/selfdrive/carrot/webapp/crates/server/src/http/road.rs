//! Carrot Vision and the driver camera over the web's own port. Any number of browsers can watch, and
//! each connection stands alone: it can end and return at any moment.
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
#[cfg(not(target_os = "linux"))]
impl RoadHub {
    pub(crate) fn online(&self) -> bool {
        match *self {}
    }
}

pub(super) const ROAD_VIDEO: &str = "/api/v1/drive/video";
pub(super) const DRIVER_CAMERA: &str = "/api/v1/system/driver-camera/video";

#[derive(Clone)]
pub(super) struct Cabin(pub Option<RoadHub>);

/// Text messages are RoadVideoEvent. The browser answers every message with an
/// empty one, which is how a slow or lost browser is noticed.
///
/// Binary messages start with their kind: 1 is a new format, followed by the length
/// of its media type, the type and the MP4 initialization. 2 is a key picture and 3
/// a dependent one, followed by the camera frame ID in network order and one MP4
/// fragment. The video time is that frame ID divided by 20.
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
    use std::time::Duration;
    use tokio::time::{Instant, sleep_until, timeout};

    /// Messages on their way at most. More would only wait in a buffer of the
    /// network and make the picture old.
    const WINDOW: usize = 8;
    /// The browser takes a connection for lost after three missing ones.
    const BEAT: Duration = Duration::from_millis(500);
    /// A browser that answers nothing for this long is gone.
    const LOST: Duration = Duration::from_secs(5);

    pub(super) async fn serve(mut socket: WebSocket, mut viewer: Viewer) {
        let mut waiting = 0_usize;
        let mut heard = Instant::now();
        let mut beat = Instant::now();
        let mut told = None;
        loop {
            let status = viewer.status();
            let message = if told != Some(status) || Instant::now() >= beat {
                told = Some(status);
                Some(event(status))
            } else if waiting < WINDOW {
                viewer.next().map(Message::Binary)
            } else {
                None
            };
            if let Some(message) = message {
                if !matches!(timeout(LOST, socket.send(message)).await, Ok(Ok(()))) {
                    return;
                }
                waiting += 1;
                beat = Instant::now() + BEAT;
                continue;
            }
            tokio::select! {
                incoming = socket.recv() => match incoming {
                    Some(Ok(Message::Close(_)) | Err(_)) | None => return,
                    Some(Ok(_)) => {
                        heard = Instant::now();
                        waiting = waiting.saturating_sub(1);
                    }
                },
                () = viewer.changed(), if waiting < WINDOW => (),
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
