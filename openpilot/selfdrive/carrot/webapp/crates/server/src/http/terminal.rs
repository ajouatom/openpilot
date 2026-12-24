//! The host explicitly supplies the PTY program. A browser can attach to
//! the shared session, but cannot choose a process, cwd, or environment.
use super::{Access, Policy, RequestId, SettingsSource, failure};
use axum::{
    Extension, Router,
    extract::{
        RawQuery,
        ws::{WebSocketUpgrade, rejection::WebSocketUpgradeRejection},
    },
    http::StatusCode,
    response::Response,
    routing::get,
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
use carrot_protocol::ErrorCode;
use carrot_protocol::terminal::TerminalStatus;

pub(super) const TERMINAL_STATUS: &str = "/api/v1/terminal/status";
pub(super) const TERMINAL_STREAM: &str = "/api/v1/terminal/stream";

#[cfg(target_os = "linux")]
pub(super) use linux::TerminalHost;

pub(super) fn legacy_routes(access: &Access) -> Router {
    Router::new().route(
        "/api/terminal_pty/status",
        access.guard(Policy::Read, get(legacy_status)),
    )
}

async fn snapshot<T: serde::Serialize>(
    id: RequestId,
    source: SettingsSource,
    encode: impl FnOnce(TerminalStatus) -> T,
) -> Response {
    #[cfg(target_os = "linux")]
    if let Some(host) = source.terminal {
        let status = host.terminal.status().await;
        let status = TerminalStatus {
            session: "login-shell".into(),
            alive: status.alive,
            pid: status.pid,
            // Every subscriber is a local tab eligible to take over on detach.
            // Support guests only read metadata and never subscribe to the PTY.
            primary: status.clients > 0,
            clients: status.clients,
            cols: status.cols,
            rows: status.rows,
            history_bytes: status.history_bytes,
        };
        return super::settings::respond(id, Ok(encode(status)));
    }
    #[cfg(not(target_os = "linux"))]
    let _ = (source, encode);
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[derive(serde::Serialize)]
struct LegacyStatus {
    ok: bool,
    #[serde(flatten)]
    status: TerminalStatus,
}

async fn legacy_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    snapshot(id, source, |status| LegacyStatus { ok: true, status }).await
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=TERMINAL_STATUS, responses(
    (status=200, description="Local PTY process, connections, dimensions and history length without transcript",body=TerminalStatus),
    (status="default", description="Request failed", body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn terminal_status(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
) -> Response {
    snapshot(id, source, std::convert::identity).await
}

#[cfg_attr(feature="openapi", utoipa::path(get, path=TERMINAL_STREAM, responses(
    (status=101, description="WebSocket: send TerminalControl.attach first. Text frames are TerminalControl or TerminalEvent. Binary frames carry PTY bytes. Close to detach."),
    (status="default", description="Upgrade refused", body=ApiError,content_type="application/problem+json")
)))]
pub(super) async fn terminal_stream(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    RawQuery(query): RawQuery,
    ws: Result<WebSocketUpgrade, WebSocketUpgradeRejection>,
) -> Response {
    #[cfg(target_os = "linux")]
    if let Some(host) = source.terminal {
        let (Ok(ws), None) = (ws, query) else {
            return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
        };
        return host.upgrade(id, ws);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = (source, query, ws);
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

#[cfg(all(test, target_os = "linux"))]
mod tests;

#[cfg(target_os = "linux")]
mod linux {
    use super::*;
    use crate::{
        http::stream::{Liveness, write},
        terminal::{Event, Terminal},
    };
    use axum::extract::ws::{Message, WebSocket};
    use carrot_protocol::terminal::{TerminalControl as Control, TerminalEvent as Frame};
    use std::{sync::Arc, time::Duration};
    use tokio::{sync::Semaphore, time::timeout};

    const CHUNK: usize = 16 * 1024;
    pub(super) const CLIENTS: usize = 8;

    #[derive(Clone)]
    pub(in crate::http) struct TerminalHost {
        pub(super) terminal: Terminal,
        pub(in crate::http) support: crate::http::support::Support,
        clients: Arc<Semaphore>,
    }

    impl TerminalHost {
        pub(in crate::http) fn new(terminal: Terminal) -> Self {
            Self {
                support: crate::http::support::Support::new(terminal.clone()),
                terminal,
                clients: Arc::new(Semaphore::new(CLIENTS)),
            }
        }

        pub(in crate::http) async fn shutdown(&self) -> std::io::Result<()> {
            self.clients.close();
            self.support.shutdown().await;
            self.terminal.shutdown().await
        }

        pub(super) fn upgrade(self, id: RequestId, ws: WebSocketUpgrade) -> Response {
            let Ok(permit) = self.clients.try_acquire_owned() else {
                return failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable);
            };
            ws.read_buffer_size(4096)
                .max_frame_size(CHUNK)
                .max_message_size(CHUNK)
                .write_buffer_size(0)
                .max_write_buffer_size(CHUNK + 1024)
                .on_upgrade(move |mut socket| async move {
                    let _permit = permit;
                    if serve(&mut socket, self.terminal).await.is_ok() {
                        let _ = write(&mut socket, Message::Close(None)).await;
                    }
                })
        }
    }

    fn control(message: Message) -> Result<Control, ()> {
        let Message::Text(text) = message else {
            return Err(());
        };
        serde_json::from_str(&text).map_err(|_| ())
    }

    async fn send(socket: &mut WebSocket, frame: Frame) -> Result<(), ()> {
        let text = serde_json::to_string(&frame).map_err(|_| ())?;
        write(socket, Message::Text(text.into())).await
    }

    async fn serve(socket: &mut WebSocket, terminal: Terminal) -> Result<(), ()> {
        let Some(Ok(first)) = timeout(Duration::from_secs(5), socket.recv())
            .await
            .map_err(|_| ())?
        else {
            return Err(());
        };
        let Control::Attach { cols, rows } = control(first)? else {
            return Err(());
        };
        let mut tab = terminal.attach(cols, rows).await.map_err(|_| ())?;
        send(
            socket,
            Frame::Ready {
                cols: tab.status.cols,
                rows: tab.status.rows,
                path: tab.path.take().map(|path| path.to_string()),
            },
        )
        .await?;
        for chunk in std::mem::take(&mut tab.history).chunks(CHUNK) {
            write(socket, Message::Binary(chunk.to_vec().into())).await?;
        }
        let mut liveness = Liveness::new();
        loop {
            tokio::select! {
                input = socket.recv() => match input {
                    Some(Ok(Message::Binary(bytes))) => tab.input(bytes.to_vec()).await.map_err(|_|())?,
                    Some(Ok(msg @ Message::Text(_))) => match control(msg)? {
                        Control::Resize{cols,rows} => tab.resize(cols,rows).await.map_err(|_|())?,
                        Control::End{} => { tab.end().await.map_err(|_|())?; break; }
                        Control::Attach{..} => return Err(()),
                    },
                    Some(Ok(Message::Pong(_))) => liveness.pong(),
                    Some(Ok(Message::Ping(_))) => (),
                    _ => return Ok(()),
                },
                result = tab.read() => match result.map_err(|_|())? {
                    Some(Event::Output(bytes)) => write(socket,Message::Binary(bytes.to_vec().into())).await?,
                    Some(Event::Resize{cols,rows}) => send(socket,Frame::Resize{cols,rows}).await?,
                    Some(Event::Path(path)) => send(socket,Frame::Path{path:path.to_string()}).await?,
                    None => break,
                },
                _ = liveness.due() => liveness.ping(socket).await?,
            }
        }
        send(socket, Frame::Exit {}).await
    }
}
