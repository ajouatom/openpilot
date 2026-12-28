//! Features this web does not have itself, answered by the installed Rust server on
//! loopback. Only the listed addresses pass. Host and Origin pass unchanged: that server
//! checks them again and binds the voice assistant's grants to them.
use super::{Access, Policy, method_not_allowed};
use axum::{
    Extension, Json, Router,
    body::{Body, to_bytes},
    extract::Request,
    http::{HeaderMap, HeaderName, HeaderValue, Method, StatusCode, header},
    response::{IntoResponse, Response},
    routing::{get, post},
};
use futures_util::stream::poll_fn;
use hyper_util::rt::TokioIo;
use serde_json::json;
use std::{
    io::{self, Read},
    net::Ipv4Addr,
    sync::Arc,
    time::Duration,
};
use tokio::{
    io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader, copy_bidirectional},
    net::TcpStream,
    sync::{Semaphore, mpsc, oneshot},
    time::timeout,
};

#[cfg(test)]
mod tests;

const READS: &[&str] = &[
    "/api/virtual-shift",
    "/api/bluetooth",
    "/api/dashcam/download-preview",
    "/api/dashcam/download-range",
    "/api/dashcam/upload/drive",
    "/api/dashcam/upload/job",
    // The rest of /api/tools runs commands.
    "/api/tools/storage",
    "/api/calibration_status",
    "/api/navigation/noo",
    "/api/egpu/model",
];
const WRITES: &[&str] = &[
    "/api/virtual-shift/enable",
    "/api/virtual-shift/sound",
    "/api/virtual-shift/output",
    "/api/virtual-shift/range",
    "/api/virtual-shift/feel",
    "/api/virtual-shift/gears",
    "/api/virtual-shift/tone",
    "/api/virtual-shift/preview",
    "/api/virtual-shift/stop",
    "/api/virtual-shift/search",
    "/api/virtual-shift/search-end",
    "/api/bluetooth/scan",
    "/api/bluetooth/pair",
    "/api/bluetooth/answer",
    "/api/bluetooth/cancel",
    "/api/bluetooth/connect",
    "/api/bluetooth/car-select",
    "/api/bluetooth/car-forget",
    "/api/obd/clear",
    "/api/dashcam/upload/summary",
    "/api/dashcam/upload/start",
    "/api/dashcam/upload/cancel",
    "/api/egpu/model/library",
    "/api/assistant/settings/enable",
    "/api/assistant/settings/disable",
    "/api/assistant/settings/execute",
    "/api/assistant/drive/enable",
    "/api/assistant/drive/disable",
    "/api/assistant/drive/speeds",
    "/api/assistant/drive/execute",
    "/api/assistant/tools/enable",
    "/api/assistant/tools/disable",
    "/api/assistant/tools/execute",
    "/api/assistant/connection/proof",
    "/api/assistant/connection/move",
];
const ENGINE_SOUND: &str = "/ws/engine_sound";

const MAX_REQUEST: usize = 64 * 1024;
const MAX_HEAD: u64 = 8 * 1024;
const CHUNK: usize = 64 * 1024;
const CONNECT: Duration = Duration::from_secs(1);
const ANSWER: Duration = Duration::from_secs(60);
/// Each request holds a thread until its last byte.
const SLOTS: usize = 16;
/// These describe one connection, not the message.
const HOP: [HeaderName; 5] = [
    header::CONNECTION,
    header::TRANSFER_ENCODING,
    header::EXPECT,
    header::TE,
    header::UPGRADE,
];

#[derive(Clone)]
struct Backend {
    port: Option<u16>,
    slots: Arc<Semaphore>,
}

pub(super) fn routes(access: &Access, port: Option<u16>) -> Router {
    let mut router = Router::new().route(
        ENGINE_SOUND,
        access
            .guard(Policy::Stream, get(tunnel))
            .head(method_not_allowed),
    );
    for path in READS {
        // Axum otherwise answers HEAD with GET, which would pack a whole download.
        let read = access.guard(Policy::Read, get(forward));
        router = router.route(path, read.head(method_not_allowed));
    }
    for path in WRITES {
        router = router.route(path, access.guard(Policy::Maintenance, post(forward)));
    }
    router.layer(Extension(Backend {
        port,
        slots: Arc::new(Semaphore::new(SLOTS)),
    }))
}

fn problem(status: StatusCode, code: &str) -> Response {
    (status, Json(json!({"ok": false, "error": code}))).into_response()
}

fn unavailable() -> Response {
    problem(StatusCode::SERVICE_UNAVAILABLE, "legacy_unavailable")
}

async fn forward(Extension(backend): Extension<Backend>, request: Request) -> Response {
    let Some(port) = backend.port else {
        return unavailable();
    };
    let (parts, body) = request.into_parts();
    let Ok(body) = to_bytes(body, MAX_REQUEST).await else {
        return StatusCode::PAYLOAD_TOO_LARGE.into_response();
    };
    // Only now: a phone that left in the middle of a request must not keep a slot.
    let Ok(slot) = backend.slots.try_acquire_owned() else {
        return unavailable();
    };
    let (reply, receive) = oneshot::channel();
    tokio::task::spawn_blocking(move || {
        let _slot = slot;
        let answer = match exchange(port, Request::from_parts(parts, body.to_vec())) {
            Ok(answer) => answer,
            Err(ureq::Error::Timeout(ureq::Timeout::RecvResponse)) => {
                let _ = reply.send(problem(StatusCode::GATEWAY_TIMEOUT, "legacy_timeout"));
                return;
            }
            Err(_) => {
                let _ = reply.send(unavailable());
                return;
            }
        };
        let (mut parts, body) = answer.into_parts();
        for name in HOP {
            parts.headers.remove(name);
        }
        // One queued chunk. Dropping the body also wakes a blocked sender.
        let (tx, mut rx) = mpsc::channel(1);
        let stream = Body::from_stream(poll_fn(move |cx| rx.poll_recv(cx)));
        if reply.send(Response::from_parts(parts, stream)).is_err() {
            return;
        }
        let mut body = body.into_reader();
        let mut chunk = vec![0; CHUNK];
        loop {
            let next = match body.read(&mut chunk) {
                Ok(0) => return,
                Ok(count) => Ok(chunk[..count].to_vec()),
                Err(error) => Err(error),
            };
            let failed = next.is_err();
            if tx.blocking_send(next).is_err() || failed {
                return;
            }
        }
    });
    receive.await.unwrap_or_else(|_| unavailable())
}

fn exchange(
    port: u16,
    mut request: axum::http::Request<Vec<u8>>,
) -> Result<axum::http::Response<ureq::Body>, ureq::Error> {
    let path = request
        .uri()
        .path_and_query()
        .map_or("/", |uri| uri.as_str());
    *request.uri_mut() = format!("http://127.0.0.1:{port}{path}")
        .parse()
        .map_err(ureq::http::Error::from)?;
    for name in HOP {
        request.headers_mut().remove(name);
    }
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .proxy(None)
        .max_redirects(0)
        .http_status_as_error(false)
        .timeout_connect(Some(CONNECT))
        .timeout_recv_response(Some(ANSWER))
        .build()
        .into();
    if request.method() == Method::GET {
        request.headers_mut().remove(header::CONTENT_LENGTH);
        agent.run(request.map(|_| ()))
    } else {
        agent.run(request)
    }
}

async fn tunnel(Extension(backend): Extension<Backend>, mut request: Request) -> Response {
    let Some(port) = backend.port else {
        return unavailable();
    };
    let browser = hyper::upgrade::on(&mut request);
    let Ok(Ok((response, mut server))) = timeout(CONNECT, open(port, request.headers())).await
    else {
        return unavailable();
    };
    tokio::spawn(async move {
        if let Ok(browser) = browser.await {
            let _ = copy_bidirectional(&mut TokioIo::new(browser), &mut server).await;
        }
    });
    response
}

/// Repeat the browser's own handshake, so its key and the answer to it stay a pair.
async fn open(port: u16, headers: &HeaderMap) -> io::Result<(Response, BufReader<TcpStream>)> {
    let stream = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).await?;
    stream.set_nodelay(true)?;
    let mut server = BufReader::new(stream);
    let mut head = format!("GET {ENGINE_SOUND} HTTP/1.1\r\n").into_bytes();
    for (name, value) in headers {
        head.extend([name.as_str().as_bytes(), b": ", value.as_bytes(), b"\r\n"].concat());
    }
    head.extend(b"\r\n");
    server.write_all(&head).await?;
    let mut lines = (&mut server).take(MAX_HEAD).lines();
    let status = lines.next_line().await?.unwrap_or_default();
    if !status.starts_with("HTTP/1.1 101 ") {
        return Err(io::Error::other("the installed server refused the socket"));
    }
    let mut response = StatusCode::SWITCHING_PROTOCOLS.into_response();
    while let Some(line) = lines.next_line().await? {
        let Some((name, value)) = line.split_once(':') else {
            return Ok((response, server));
        };
        response.headers_mut().append(
            HeaderName::try_from(name).map_err(io::Error::other)?,
            HeaderValue::try_from(value.trim()).map_err(io::Error::other)?,
        );
    }
    Err(io::ErrorKind::UnexpectedEof.into())
}
