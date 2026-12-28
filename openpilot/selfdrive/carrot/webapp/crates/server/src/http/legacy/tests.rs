use super::*;
use crate::{
    http::{HostSources, SettingsRoot, router_with_sources},
    jobs::JobStore,
};
use axum::{
    body::Bytes,
    extract::{
        State,
        ws::{Message, WebSocketUpgrade},
    },
};
use futures_util::{SinkExt, StreamExt};
use std::sync::atomic::{AtomicUsize, Ordering};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::client::IntoClientRequest;
use tower::ServiceExt;

const HOST: &str = "192.168.0.10:7000";
const ORIGIN: &str = "http://192.168.0.10:7000";
const MIB: usize = 1024 * 1024;

fn web(access: Access, legacy: Option<u16>) -> Router {
    router_with_sources(
        access,
        JobStore::memory(),
        None,
        SettingsRoot::read_only(std::env::temp_dir(), "d".into()),
        Default::default(),
        HostSources {
            legacy,
            ..Default::default()
        },
    )
}

async fn send(web: &Router, method: &str, uri: &str, origin: &str, body: Vec<u8>) -> Response {
    let request = Request::builder()
        .method(method)
        .uri(uri)
        .header(header::HOST, HOST)
        .header(header::ORIGIN, origin)
        .header(header::AUTHORIZATION, "Bearer grant")
        .header(header::COOKIE, "session=private")
        .header(header::CONTENT_TYPE, "application/json")
        .body(Body::from(body))
        .unwrap();
    web.clone().oneshot(request).await.unwrap()
}

/// The installed server: `/ws` echoes, the range download is long, the rest reports its request.
async fn installed(sent: Arc<AtomicUsize>) -> u16 {
    async fn report(headers: HeaderMap, request: Request) -> Response {
        let uri = request.uri().to_string();
        let method = request.method().to_string();
        let body = to_bytes(request.into_body(), MIB).await.unwrap();
        let header = |name| {
            headers
                .get(name)
                .and_then(|v: &HeaderValue| v.to_str().ok())
        };
        let seen = json!({
            "uri": uri, "method": method, "body": String::from_utf8_lossy(&body),
            "host": header("host"), "origin": header("origin"),
            "authorization": header("authorization"), "cookie": header("cookie"),
        });
        (StatusCode::CONFLICT, Json(seen)).into_response()
    }
    async fn archive(State(sent): State<Arc<AtomicUsize>>) -> Response {
        let chunks = futures_util::stream::iter(0..100).map(move |_| {
            sent.fetch_add(MIB, Ordering::Relaxed);
            Ok::<_, io::Error>(Bytes::from(vec![7; MIB]))
        });
        (
            [(header::CONTENT_LENGTH, 100 * MIB)],
            Body::from_stream(chunks),
        )
            .into_response()
    }
    async fn echo(headers: HeaderMap, upgrade: WebSocketUpgrade) -> Response {
        let host = headers[header::HOST].to_str().unwrap().to_owned();
        upgrade.on_upgrade(async move |mut socket| {
            // Often in the same packet as the handshake.
            socket.send(Message::Text(host.into())).await.unwrap();
            while let Some(Ok(message)) = socket.next().await {
                if socket.send(message).await.is_err() {
                    break;
                }
            }
        })
    }
    let app = Router::new()
        .route("/api/dashcam/download-range", get(archive))
        .route(ENGINE_SOUND, get(echo))
        .fallback(report)
        .with_state(sent);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    tokio::spawn(async move { axum::serve(listener, app).await });
    port
}

#[tokio::test]
async fn only_listed_addresses_of_the_own_page_reach_the_installed_server() {
    let port = installed(Default::default()).await;
    let web = web(Access::new(HOST.parse().unwrap()), Some(port));
    for (method, path, origin, size, expected) in [
        ("POST", "/api/tools", ORIGIN, 2, 404),
        ("GET", "/api/tools/jobs", ORIGIN, 0, 404),
        ("POST", "/api/poweroff", ORIGIN, 2, 404),
        ("POST", "/api/virtual-shift/other", ORIGIN, 2, 404),
        ("POST", "/api/bluetooth/config", ORIGIN, 2, 404),
        ("POST", "/api/assistant/drive/other", ORIGIN, 2, 404),
        ("GET", "/api/tools/storage/", ORIGIN, 0, 404),
        ("GET", "/api/tools/storage/../jobs", ORIGIN, 0, 404),
        ("GET", "/api/bluetooth%2f..%2ftools%2fjobs", ORIGIN, 0, 404),
        ("GET", "/api/%62luetooth", ORIGIN, 0, 404),
        ("GET", "/api//bluetooth", ORIGIN, 0, 404),
        ("GET", "/api/obd/clear", ORIGIN, 0, 405),
        ("HEAD", "/api/dashcam/download-range", ORIGIN, 0, 405),
        ("POST", "/api/obd/clear", "http://other.invalid", 2, 403),
        ("GET", "/api/bluetooth", "http://other.invalid", 0, 403),
        ("GET", ENGINE_SOUND, "http://other.invalid", 0, 403),
        ("POST", "/api/obd/clear", ORIGIN, MAX_REQUEST + 1, 413),
        // The installed server's own answer.
        ("POST", "/api/obd/clear", ORIGIN, MAX_REQUEST, 409),
        ("GET", "/api/tools/storage", ORIGIN, 0, 409),
    ] {
        let response = send(&web, method, path, origin, vec![b' '; size]).await;
        assert_eq!(response.status().as_u16(), expected, "{method} {path}");
    }
}

#[tokio::test]
async fn requests_pass_unchanged_and_only_the_assistant_keeps_its_token() {
    let port = installed(Default::default()).await;
    let web = web(Access::new(HOST.parse().unwrap()), Some(port));
    for (method, uri, body, token) in [
        ("GET", "/api/dashcam/upload/job?id=a%20b", "", None),
        ("POST", "/api/virtual-shift/enable", r#"{"on":true}"#, None),
        (
            "POST",
            "/api/assistant/drive/execute",
            "{}",
            Some("Bearer grant"),
        ),
    ] {
        let response = send(&web, method, uri, ORIGIN, body.into()).await;
        let bytes = to_bytes(response.into_body(), MIB).await.unwrap();
        assert_eq!(
            serde_json::from_slice::<serde_json::Value>(&bytes).unwrap(),
            json!({"uri": uri, "method": method, "body": body, "host": HOST, "origin": ORIGIN,
                "authorization": token, "cookie": null})
        );
    }
}

#[tokio::test]
async fn requests_that_never_finish_arriving_leave_room_for_others() {
    let port = installed(Default::default()).await;
    let web = web(Access::new(HOST.parse().unwrap()), Some(port));
    let unfinished = (0..SLOTS).map(|_| {
        let request = Request::post("/api/virtual-shift/stop")
            .header(header::HOST, HOST)
            .header(header::ORIGIN, ORIGIN)
            .body(Body::from_stream(futures_util::stream::pending::<
                io::Result<Bytes>,
            >()))
            .unwrap();
        tokio::spawn(web.clone().oneshot(request))
    });
    let unfinished: Vec<_> = unfinished.collect();
    tokio::task::yield_now().await;
    let response = send(&web, "GET", "/api/bluetooth", ORIGIN, vec![]).await;
    assert_eq!(response.status(), 409);
    assert!(unfinished.iter().all(|request| !request.is_finished()));
}

#[tokio::test]
async fn a_long_download_is_never_held_in_memory() {
    let sent = Arc::new(AtomicUsize::new(0));
    let port = installed(sent.clone()).await;
    let web = web(Access::new(HOST.parse().unwrap()), Some(port));
    let response = send(&web, "GET", "/api/dashcam/download-range", ORIGIN, vec![]).await;
    assert_eq!(response.status(), 200);
    assert_eq!(
        response.headers()[header::CONTENT_LENGTH],
        (100 * MIB).to_string()
    );
    let mut body = response.into_body().into_data_stream();
    let mut read = body.next().await.unwrap().unwrap().len();
    // Nobody reads, so only the socket buffers may fill.
    tokio::time::sleep(Duration::from_millis(300)).await;
    let waiting = sent.load(Ordering::Relaxed);
    assert!(waiting < 20 * MIB, "{waiting}");
    while let Some(chunk) = body.next().await {
        read += chunk.unwrap().len();
    }
    assert_eq!(read, 100 * MIB);
}

#[tokio::test]
async fn a_server_that_is_off_is_reported_and_recovers() {
    // Bound but not listening for HTTP is a different failure. This port is closed.
    let port = {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        listener.local_addr().unwrap().port()
    };
    for legacy in [None, Some(port)] {
        let web = web(Access::new(HOST.parse().unwrap()), legacy);
        for (method, path) in [
            ("GET", "/api/virtual-shift"),
            ("POST", "/api/obd/clear"),
            ("GET", ENGINE_SOUND),
        ] {
            let response = send(&web, method, path, ORIGIN, vec![]).await;
            assert_eq!(response.status(), 503, "{path}");
            let bytes = to_bytes(response.into_body(), MIB).await.unwrap();
            assert_eq!(&bytes[..], br#"{"error":"legacy_unavailable","ok":false}"#);
        }
    }
}

#[tokio::test]
async fn the_engine_sound_socket_carries_both_directions() {
    let port = installed(Default::default()).await;
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let web = web(Access::new(addr), Some(port));
    tokio::spawn(async move { axum::serve(listener, web).await });
    let mut request = format!("ws://{addr}{ENGINE_SOUND}")
        .into_client_request()
        .unwrap();
    let origin = format!("http://{addr}").parse().unwrap();
    request.headers_mut().insert("origin", origin);
    let (mut socket, _) = tokio_tungstenite::connect_async(request).await.unwrap();
    use tokio_tungstenite::tungstenite::Message;
    let first = socket.next().await.unwrap().unwrap();
    assert_eq!(first, Message::Text(addr.to_string().into()));
    for size in [1, 200, 70_000] {
        let sound = Message::Binary(vec![size as u8; size].into());
        socket.send(sound.clone()).await.unwrap();
        assert_eq!(socket.next().await.unwrap().unwrap(), sound);
    }
    socket.close(None).await.unwrap();
    while let Some(Ok(_)) = socket.next().await {}
}
