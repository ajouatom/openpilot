//! One bounded writer per browser. A slow socket never holds a producer lock.
use super::{BUILD_ID, RequestId, failure};
use crate::{
    jobs::{JobStore, JobUpdate},
    telemetry::{Telemetry, View},
};
use axum::{
    Extension,
    extract::{
        RawQuery,
        ws::{Message, WebSocket, WebSocketUpgrade, rejection::WebSocketUpgradeRejection},
    },
    http::StatusCode,
    response::Response,
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
use carrot_protocol::{
    ErrorCode, PROTOCOL_VERSION,
    stream::{StateTopic, StreamFrame},
};
use std::{sync::Arc, time::Duration};
use tokio::{
    sync::{Semaphore, broadcast},
    time::{Instant, Interval, MissedTickBehavior, interval_at, timeout},
};

#[cfg(test)]
mod tests;

pub(super) const STREAM: &str = "/api/v1/stream";
const CLIENTS: usize = 8;
const MAX_TEXT: usize = 32 * 1024;
const WRITE_LIMIT: Duration = Duration::from_millis(750);
const PERIOD: Duration = Duration::from_millis(50);
pub(super) const HEARTBEAT: Duration = Duration::from_secs(15);
const TOPICS: [(&str, StateTopic); 14] = [
    ("carState", StateTopic::CarState),
    ("controlsState", StateTopic::ControlsState),
    ("deviceState", StateTopic::DeviceState),
    ("obdData", StateTopic::ObdData),
    ("roadCameraState", StateTopic::RoadCameraState),
    ("liveCalibration", StateTopic::LiveCalibration),
    ("uiDebug", StateTopic::UiDebug),
    ("selfdriveState", StateTopic::SelfdriveState),
    ("carrotMan", StateTopic::CarrotMan),
    ("modelV2", StateTopic::ModelV2),
    ("radarState", StateTopic::RadarState),
    ("carControl", StateTopic::CarControl),
    ("longitudinalPlan", StateTopic::LongitudinalPlan),
    ("accelerometer", StateTopic::Accelerometer),
];

#[derive(Clone)]
pub(super) struct Streams {
    epoch: Option<String>,
    pub(super) telemetry: Telemetry,
    clients: Arc<Semaphore>,
}

impl Streams {
    pub(super) fn new(telemetry: Telemetry) -> Self {
        Self {
            epoch: getrandom::u64().ok().map(|id| format!("{id:016x}")),
            telemetry,
            clients: Arc::new(Semaphore::new(CLIENTS)),
        }
    }
}

struct Subscription {
    states: Vec<StateTopic>,
    jobs: bool,
}

impl Subscription {
    fn parse(query: Option<&str>) -> Option<Self> {
        let Some(raw) = query else {
            return Some(Self {
                states: TOPICS.map(|(_, t)| t).into(),
                jobs: true,
            });
        };
        if raw.len() > 256 {
            return None;
        }
        let list = raw
            .strip_prefix("topics=")?
            .replace("%2C", ",")
            .replace("%2c", ",");
        let mut sub = Self {
            states: vec![],
            jobs: false,
        };
        for name in list.split(',') {
            if name == "jobs" {
                sub.jobs = true;
                continue;
            }
            let (_, topic) = TOPICS.iter().find(|(key, _)| *key == name)?;
            if !sub.states.contains(topic) {
                sub.states.push(*topic);
            }
        }
        Some(sub)
    }
}

/// Subscribe once per connection. The hello lists available sources. A snapshot
/// follows hello or gap. The browser reopens the socket to change topics.
#[cfg_attr(feature = "openapi", utoipa::path(get, path = STREAM,
    params(("topics" = Option<String>, Query, description = "Comma-separated carState, controlsState, deviceState, obdData, roadCameraState, liveCalibration, uiDebug, selfdriveState, carrotMan, modelV2, radarState, carControl, longitudinalPlan, accelerometer, jobs. Omit for all.")),
    responses(
        (status = 101, description = "WebSocket upgraded. Server sends JSON StreamFrame messages."),
        (status = "default", description = "Upgrade refused", body = ApiError, content_type = "application/problem+json")
    )
))]
pub(super) async fn stream(
    Extension(id): Extension<RequestId>,
    Extension(hub): Extension<Streams>,
    Extension(jobs): Extension<JobStore>,
    RawQuery(query): RawQuery,
    ws: Result<WebSocketUpgrade, WebSocketUpgradeRejection>,
) -> Response {
    let (Ok(ws), Some(sub)) = (ws, Subscription::parse(query.as_deref())) else {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    };
    let (Some(epoch), Ok(permit)) = (hub.epoch, hub.clients.try_acquire_owned()) else {
        return failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable);
    };
    ws.read_buffer_size(4096)
        .max_frame_size(1024)
        .max_message_size(1024)
        .write_buffer_size(0)
        .max_write_buffer_size(MAX_TEXT + 1024)
        .on_upgrade(move |socket| async move {
            let _permit = permit;
            let _ = serve(socket, epoch, sub, hub.telemetry, jobs).await;
        })
}

/// Finds a phone that left the network, which never closes its socket.
pub(super) struct Liveness {
    beat: Interval,
    last_pong: Instant,
}

impl Liveness {
    pub(super) fn new() -> Self {
        let mut beat = interval_at(Instant::now() + HEARTBEAT, HEARTBEAT);
        beat.set_missed_tick_behavior(MissedTickBehavior::Skip);
        Self {
            beat,
            last_pong: Instant::now(),
        }
    }

    pub(super) fn pong(&mut self) {
        self.last_pong = Instant::now();
    }

    pub(super) async fn due(&mut self) {
        self.beat.tick().await;
    }

    /// Call when due. An error means that the peer is gone.
    pub(super) async fn ping(&self, socket: &mut WebSocket) -> Result<(), ()> {
        if self.last_pong.elapsed() >= HEARTBEAT * 3 {
            return Err(());
        }
        write(socket, Message::Ping(Default::default())).await
    }
}

pub(super) async fn write(socket: &mut WebSocket, message: Message) -> Result<(), ()> {
    timeout(WRITE_LIMIT, socket.send(message))
        .await
        .map_err(|_| ())?
        .map_err(|_| ())
}

async fn send(socket: &mut WebSocket, frame: StreamFrame) -> Result<(), ()> {
    let json = serde_json::to_string(&frame).map_err(|_| ())?;
    if json.len() > MAX_TEXT {
        return Err(());
    }
    write(socket, Message::Text(json.into())).await
}

async fn next_job(
    rx: &mut Option<broadcast::Receiver<JobUpdate>>,
) -> Result<JobUpdate, broadcast::error::RecvError> {
    match rx {
        Some(rx) => rx.recv().await,
        None => std::future::pending().await,
    }
}

async fn serve(
    mut socket: WebSocket,
    epoch: String,
    sub: Subscription,
    telemetry: Telemetry,
    jobs: JobStore,
) -> Result<(), ()> {
    let topics = telemetry.topics();
    let poll_states = sub.states.iter().any(|topic| topics.contains(topic));
    let mut supported_features = vec!["jobs".into()];
    supported_features.extend(
        TOPICS
            .iter()
            .filter(|(_, t)| topics.contains(t))
            .map(|(name, _)| (*name).to_owned()),
    );
    send(
        &mut socket,
        StreamFrame::Hello {
            protocol_version: PROTOCOL_VERSION,
            server_build_id: BUILD_ID.into(),
            stream_epoch: epoch.clone(),
            supported_features,
        },
    )
    .await?;

    let mut tick = interval_at(Instant::now() + PERIOD, PERIOD);
    tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut liveness = Liveness::new();
    let mut view = View::default();
    loop {
        // Capture the ledger and its receiver atomically, also after Lagged.
        let (mut cursor, snapshot, mut events) = if sub.jobs {
            let store = jobs.clone();
            let (initial, rx) = tokio::task::spawn_blocking(move || store.subscribe())
                .await
                .map_err(|_| ())?
                .map_err(|_| ())?;
            (initial.cursor, Some((*initial.payload).clone()), Some(rx))
        } else {
            (0, None, None)
        };
        let mut seq = 0;
        let states = telemetry
            .snapshot(&sub.states, &mut view, true)
            .unwrap_or_default();
        send(
            &mut socket,
            StreamFrame::Snapshot {
                stream_epoch: epoch.clone(),
                seq,
                states,
                cursor,
                jobs: snapshot,
            },
        )
        .await?;
        loop {
            let force = tokio::select! {
                received = socket.recv() => {
                    match received {
                        Some(Ok(Message::Pong(_))) => liveness.pong(),
                        Some(Ok(Message::Ping(_))) => {} // Axum answers control frames.
                        _ => return Ok(()),
                    }
                    continue;
                }
                job = next_job(&mut events) => {
                    match job {
                        Ok(update) => {
                            cursor = update.cursor;
                            send(&mut socket, StreamFrame::Event {
                                stream_epoch: epoch.clone(),
                                topic: "jobs".into(),
                                event_id: format!("{epoch}:{cursor}"),
                                cursor,
                                payload: (*update.payload).clone(),
                            }).await?;
                        }
                        Err(broadcast::error::RecvError::Lagged(_)) => {
                            send(&mut socket, StreamFrame::Gap {
                                stream_epoch: epoch.clone(),
                                cursor,
                            }).await?;
                            break;
                        }
                        Err(broadcast::error::RecvError::Closed) => return Err(()),
                    }
                    continue;
                }
                _ = liveness.due() => {
                    liveness.ping(&mut socket).await?;
                    true
                }
                _ = tick.tick(), if poll_states => false,
            };
            if let Some(states) = telemetry.snapshot(&sub.states, &mut view, force) {
                seq += 1;
                send(
                    &mut socket,
                    StreamFrame::State {
                        stream_epoch: epoch.clone(),
                        seq,
                        states,
                    },
                )
                .await?;
            }
        }
    }
}
