use super::*;
use crate::http::{CAPABILITIES, DRIVE_STREAM};
use serde_json::json;

const SDP: &str = "v=0\r\nm=video 9 UDP/TLS/RTP/SAVPF 96\r\na=rtpmap:96 H264/90000\r\na=recvonly\r\nm=application 9 UDP/DTLS/SCTP webrtc-datachannel\r\n";

fn offer(attempt: &str) -> Value {
    json!({
        "sdp": SDP,
        "device_id": "device-1",
        "tab_id": "tab-2",
        "attempt_id": attempt,
        "takeover": false,
    })
}

fn post_offer(body: Value) -> Request {
    let mut req = request(Method::POST, DRIVE_STREAM);
    req.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/json"),
    );
    *req.body_mut() = Body::from(body.to_string());
    req
}

async fn supports_drive(app: &Router) -> bool {
    let body = send(app, request(Method::GET, CAPABILITIES), StatusCode::OK).await;
    body["supported_features"]
        .as_array()
        .unwrap()
        .contains(&json!("create_drive_stream"))
}

#[tokio::test]
async fn isolated_host_checks_origin_and_offer_without_contacting_a_camera() {
    let app = router(access());
    assert!(!supports_drive(&app).await);
    let mut req = post_offer(offer("attempt"));
    req.headers_mut().remove(header::ORIGIN);
    send(&app, req, StatusCode::FORBIDDEN).await;
    for (field, value) in [
        ("cameras", json!(["driver"])),
        ("bridge_services_out", json!(["carState"])),
        ("url", json!("http://example.invalid/")),
        ("takeover", json!("true")),
        ("device_id", json!("device with spaces")),
        ("tab_id", json!("")),
        ("attempt_id", json!("x".repeat(129))),
        ("sdp", json!(SDP.replace("H264", "VP8"))),
        ("sdp", json!(SDP.replace("recvonly", "sendrecv"))),
        ("sdp", json!(format!("{SDP}m=audio 9 RTP/AVP 0\r\n"))),
        ("sdp", json!(SDP.replace("m=application", "m=video"))),
    ] {
        let mut body = offer("attempt");
        body[field] = value;
        send(&app, post_offer(body), StatusCode::BAD_REQUEST).await;
    }
    let mut oversized = offer("attempt");
    oversized["sdp"] = json!(" ".repeat(64 * 1024));
    send(&app, post_offer(oversized), StatusCode::PAYLOAD_TOO_LARGE).await;
    send(
        &app,
        post_offer(offer("attempt")),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
}

#[cfg(unix)]
#[tokio::test]
async fn road_only_relay_bounds_and_correlates_the_daemon_response() {
    use crate::{
        http::{DriveRelay, HostSources, SettingsRoot, router_with_sources},
        jobs::JobStore,
    };
    use axum::{Json, routing::post};
    async fn negotiate(headers: HeaderMap, Json(body): Json<Value>) -> (StatusCode, Json<Value>) {
        assert!(!headers.contains_key(header::ORIGIN));
        let attempt = body["attempt_id"].as_str().unwrap();
        assert_eq!(
            body,
            json!({
                "sdp": SDP, "cameras": ["road"], "carrot_state": true,
                "bridge_services_in": [], "bridge_services_out": [],
                "client_id": "device-1", "device_id": "device-1",
                "tab_id": "tab-2", "attempt_id": attempt, "takeover": attempt == "handoff",
            })
        );
        let mut answer = json!({"sdp": SDP.replace("recvonly", "sendonly"), "type": "answer", "internal": "hidden"});
        match attempt {
            "busy" => return (StatusCode::CONFLICT, Json(answer)),
            "timeout" => return (StatusCode::GATEWAY_TIMEOUT, Json(answer)),
            "stale" => answer["attempt_id"] = json!("previous"),
            "invalid" => answer["type"] = json!("offer"),
            "inactive" => answer["sdp"] = json!(SDP.replace("recvonly", "inactive")),
            "oversized" => answer["internal"] = json!("a".repeat(64 * 1024)),
            _ => {}
        }
        (StatusCode::OK, Json(answer))
    }
    let upstream = Router::new().route("/stream", post(negotiate));
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    tokio::spawn(async move { axum::serve(listener, upstream).await.unwrap() });
    let app = router_with_sources(
        access(),
        JobStore::memory(),
        None,
        SettingsRoot::read_only(Default::default(), "d".into()),
        Default::default(),
        HostSources {
            drive: Some(DriveRelay::loopback(port)),
            ..Default::default()
        },
    );
    assert!(supports_drive(&app).await);
    for (attempt, status) in [
        ("busy", StatusCode::CONFLICT),
        ("timeout", StatusCode::GATEWAY_TIMEOUT),
        ("stale", StatusCode::BAD_GATEWAY),
        ("invalid", StatusCode::BAD_GATEWAY),
        ("inactive", StatusCode::BAD_GATEWAY),
        ("oversized", StatusCode::BAD_GATEWAY),
    ] {
        let error = send(&app, post_offer(offer(attempt)), status).await;
        assert!(!error.to_string().contains("hidden"));
    }
    let mut handoff = offer("handoff");
    handoff["takeover"] = json!(true);
    let answer = send(&app, post_offer(handoff), StatusCode::OK).await;
    assert_eq!(
        answer,
        json!({"sdp": SDP.replace("recvonly", "sendonly"), "type": "answer", "attempt_id": "handoff"})
    );
}
