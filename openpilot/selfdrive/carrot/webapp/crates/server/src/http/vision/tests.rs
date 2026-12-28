use super::*;
use axum::{body::Body, http, middleware};
use tower::ServiceExt;

const HOST: &str = "127.0.0.1:7000";
const ORIGIN: &str = "http://127.0.0.1:7000";

fn app(relay: Option<VisionRelay>) -> Router {
    routes(&Access::new(HOST.parse().unwrap()), relay)
        .layer(middleware::from_fn(super::super::response_headers))
}

async fn send(
    router: &Router,
    method: &str,
    uri: &str,
    origin: &str,
    mime: &str,
    body: impl Into<Body>,
) -> Response {
    let request = http::Request::builder()
        .method(method)
        .uri(uri)
        .header(header::HOST, HOST)
        .header(header::ORIGIN, origin)
        .header(header::AUTHORIZATION, "Bearer private")
        .header(header::COOKIE, "session=private")
        .header(header::CONTENT_TYPE, mime)
        .body(body.into())
        .unwrap();
    let response = router.clone().oneshot(request).await.unwrap();
    assert_eq!(response.headers()[header::CACHE_CONTROL], "no-store");
    response
}

async fn check_error(response: Response, status: u16, code: &str) {
    assert_eq!(response.status(), status);
    let bytes = to_bytes(response.into_body(), 1024).await.unwrap();
    assert_eq!(
        serde_json::from_slice::<serde_json::Value>(&bytes).unwrap(),
        json!({"error": code, "code": code})
    );
}

#[tokio::test]
async fn rejects_invalid_calls_before_attempting_any_connection() {
    let router = app(None);
    for (method, path, origin, mime, len, expected) in [
        ("GET", "/xiaoge/api/terminal", ORIGIN, "", 0, 404),
        ("POST", STATUS, ORIGIN, "", 0, 405),
        ("HEAD", SNAPSHOT, ORIGIN, "", 0, 405),
        ("DELETE", SETTINGS, ORIGIN, "", 0, 405),
        ("POST", CONFIG, ORIGIN, "text/plain", 2, 415),
        (
            "POST",
            CONFIG,
            "http://other.invalid",
            "application/json",
            2,
            403,
        ),
        ("DELETE", CONFIG, "null", "", 0, 403),
        (
            "POST",
            CONFIG,
            ORIGIN,
            "application/json",
            MAX_REQUEST + 1,
            413,
        ),
        (
            "GET",
            "/xiaoge/api/snapshot?stream=roadx",
            ORIGIN,
            "",
            0,
            400,
        ),
    ] {
        let response = send(&router, method, path, origin, mime, vec![b' '; len]).await;
        assert_eq!(response.status(), expected, "{method} {path}");
    }
    check_error(
        send(&router, "GET", STATUS, ORIGIN, "", "").await,
        503,
        "vision_unavailable",
    )
    .await;
}

#[cfg(unix)]
mod loopback {
    use super::*;
    use std::time::Duration;
    use tokio::net::TcpListener;

    async fn service(server: Router) -> VisionRelay {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let relay = VisionRelay::loopback(listener.local_addr().unwrap().port());
        tokio::spawn(async move { axum::serve(listener, server).await.unwrap() });
        relay
    }

    async fn upstream(req: Request) -> Response {
        for key in [header::AUTHORIZATION, header::COOKIE, header::ORIGIN] {
            assert!(!req.headers().contains_key(key));
        }
        match (req.method().as_str(), req.uri().to_string().as_str()) {
            ("GET", "/api/status") => Json(json!({"ready": true})).into_response(),
            ("GET", "/api/snapshot?stream=road") => (
                [
                    (header::CONTENT_TYPE, "image/jpeg"),
                    (header::SET_COOKIE, "private=1"),
                    (header::CACHE_CONTROL, "public"),
                ],
                b"jpeg-bytes".as_slice(),
            )
                .into_response(),
            ("GET", "/api/snapshot?stream=wide") => (
                StatusCode::SERVICE_UNAVAILABLE,
                Json(json!({"error":"no wide camera frame available"})),
            )
                .into_response(),
            ("GET", "/api/config") => Json(json!({})).into_response(),
            ("POST", "/api/config") => {
                assert_eq!(req.headers()[header::CONTENT_TYPE], "application/json");
                to_bytes(req.into_body(), MAX_REQUEST)
                    .await
                    .unwrap()
                    .into_response()
            }
            ("DELETE", "/api/config") => Json(json!({"success": true})).into_response(),
            ("POST", "/api/settings") => (
                StatusCode::BAD_REQUEST,
                Json(json!({"error":"invalid threshold"})),
            )
                .into_response(),
            _ => StatusCode::NOT_FOUND.into_response(),
        }
    }

    #[tokio::test]
    async fn six_operations_keep_only_the_expected_path_body_and_response_headers() {
        let router = app(Some(service(Router::new().fallback(upstream)).await));
        for (method, path, expected, body) in [
            (
                "GET",
                "/xiaoge/api/status?url=http://other.invalid",
                200,
                r#"{"ready":true}"#,
            ),
            (
                "GET",
                "/xiaoge/api/snapshot?stream=r%6fad&t=123",
                200,
                "jpeg-bytes",
            ),
            (
                "GET",
                SNAPSHOT,
                503,
                r#"{"error":"no wide camera frame available"}"#,
            ),
            ("GET", CONFIG, 200, "{}"),
            ("DELETE", CONFIG, 200, r#"{"success":true}"#),
            ("POST", SETTINGS, 400, r#"{"error":"invalid threshold"}"#),
        ] {
            let response = send(&router, method, path, ORIGIN, "application/json", "{}").await;
            assert_eq!(response.status(), expected, "{method} {path}");
            assert!(!response.headers().contains_key(header::SET_COOKIE));
            let mime = if body == "jpeg-bytes" {
                "image/jpeg"
            } else {
                "application/json"
            };
            assert_eq!(response.headers()[header::CONTENT_TYPE], mime);
            assert_eq!(to_bytes(response.into_body(), 1024).await.unwrap(), body);
        }
        let mut body = br#"{"poly_left": [[1, 2]]}"#.to_vec();
        body.resize(MAX_REQUEST, b' ');
        let response = send(
            &router,
            "POST",
            CONFIG,
            ORIGIN,
            "application/json; charset=utf-8",
            body.clone(),
        )
        .await;
        assert_eq!(response.status(), 200);
        assert_eq!(
            to_bytes(response.into_body(), MAX_REQUEST).await.unwrap(),
            body
        );
    }

    #[tokio::test]
    async fn cancelling_requests_does_not_bypass_the_inflight_limit() {
        let (started, mut accepted) = tokio::sync::mpsc::channel(4);
        let server = Router::new().route(
            "/api/status",
            get(move || {
                let started = started.clone();
                async move {
                    let (release, wait) = tokio::sync::oneshot::channel();
                    started.send(release).await.unwrap();
                    let _ = wait.await;
                    Json(json!({}))
                }
            }),
        );
        let router = app(Some(service(server).await));
        let mut pending = Vec::new();
        for _ in 0..4 {
            let client = router.clone();
            let task =
                tokio::spawn(async move { send(&client, "GET", STATUS, ORIGIN, "", "").await });
            pending.push(
                tokio::time::timeout(Duration::from_secs(2), accepted.recv())
                    .await
                    .unwrap()
                    .unwrap(),
            );
            task.abort();
            assert!(task.await.unwrap_err().is_cancelled());
        }
        check_error(
            send(&router, "GET", STATUS, ORIGIN, "", "").await,
            503,
            "vision_unavailable",
        )
        .await;
        for release in pending {
            let _ = release.send(());
        }
    }

    #[tokio::test]
    async fn truncated_snapshot_is_never_served_as_a_complete_frame() {
        let server = Router::new().route(
            "/api/snapshot",
            get(|| async {
                let partial = Ok::<_, std::io::Error>(Bytes::from_static(b"partial"));
                (
                    [
                        (header::CONTENT_TYPE, "image/jpeg"),
                        (header::CONTENT_LENGTH, "1024"),
                    ],
                    Body::from_stream(futures_util::stream::iter([partial])),
                )
            }),
        );
        let router = app(Some(service(server).await));
        let response = send(&router, "GET", SNAPSHOT, ORIGIN, "", "").await;
        assert!(matches!(
            response.status(),
            StatusCode::BAD_GATEWAY | StatusCode::SERVICE_UNAVAILABLE
        ));
        assert_eq!(response.headers()[header::CONTENT_TYPE], "application/json");
    }

    #[tokio::test]
    async fn redirects_oversize_and_timeout_are_distinct_from_missing_service() {
        let server = Router::new()
            .route(
                "/api/status",
                get(|| async { std::future::pending::<()>().await }),
            )
            .route(
                "/api/config",
                get(|| async { axum::response::Redirect::temporary("/api/status") }),
            )
            .route(
                "/api/snapshot",
                get(|| async {
                    Body::from_stream(futures_util::stream::iter(
                        (0..65).map(|_| Ok::<_, std::io::Error>(vec![0; 64 * 1024])),
                    ))
                }),
            );
        let mut relay = service(server).await;
        let router = app(Some(relay.clone()));
        for path in [CONFIG, SNAPSHOT] {
            check_error(
                send(&router, "GET", path, ORIGIN, "", "").await,
                502,
                "vision_bad_response",
            )
            .await;
        }
        relay.timeout = Duration::from_millis(100);
        check_error(
            send(&app(Some(relay)), "GET", STATUS, ORIGIN, "", "").await,
            504,
            "vision_timeout",
        )
        .await;

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let closed = VisionRelay::loopback(listener.local_addr().unwrap().port());
        drop(listener);
        check_error(
            send(&app(Some(closed)), "GET", STATUS, ORIGIN, "", "").await,
            503,
            "vision_unavailable",
        )
        .await;
    }
}
