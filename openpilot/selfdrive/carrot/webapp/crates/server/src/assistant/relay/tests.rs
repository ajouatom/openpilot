use super::*;
use std::io::Read;
use ureq::{
    Body, SendBody,
    http::{Request, Response},
    middleware::MiddlewareNext,
};

const ORIGIN: &str = "http://localhost:7000";

fn disconnect() -> AssistantRequest {
    AssistantRequest::Disconnect {
        browser_token: "a".repeat(43),
        credentials: Default::default(),
    }
}

fn inspect() -> AssistantRequest {
    AssistantRequest::Inspect {
        browser_token: "a".repeat(43),
    }
}

fn fixture(status: u16) -> AssistantRelay {
    let agent = Agent::config_builder()
        .http_status_as_error(false)
        .middleware(move |request: Request<SendBody>, _: MiddlewareNext| {
            assert_eq!(request.method(), "POST");
            assert_eq!(
                request.uri().authority().unwrap().as_str(),
                "127.0.0.1:1234"
            );
            assert_eq!(request.headers()["Origin"], ORIGIN);
            match request.uri().path() {
                "/bridge/create" => assert!(!request.headers().contains_key("Authorization")),
                "/bridge/inspect" | "/bridge/disconnect" => {
                    assert!(request.headers()["Authorization"].is_sensitive());
                }
                _ => panic!("unexpected bridge operation"),
            }
            Ok(Response::builder()
                .status(status)
                .body(Body::builder().data(r#"{"disconnected":true}"#))?)
        })
        .build()
        .into();
    AssistantRelay { agent, port: 1234 }
}

#[test]
fn only_an_authenticated_401_counts_as_an_expired_connection() {
    let relay = fixture(401);
    assert!(matches!(
        relay.request(ORIGIN, disconnect()),
        Ok(AssistantReply::Disconnected)
    ));
    assert!(matches!(
        relay.request(ORIGIN, inspect()),
        Ok(AssistantReply::Expired)
    ));
    assert!(matches!(
        relay.request(ORIGIN, AssistantRequest::Create),
        Err(ErrorCode::Unavailable)
    ));
    let invalid = AssistantRequest::Inspect {
        browser_token: format!("{}!", "a".repeat(42)),
    };
    assert!(matches!(
        relay.request(ORIGIN, invalid),
        Err(ErrorCode::InvalidRequest)
    ));
    for status in [302, 403, 429, 500] {
        assert!(fixture(status).request(ORIGIN, disconnect()).is_err());
    }
}

#[test]
fn malformed_or_inconsistent_successes_do_not_issue_credentials_or_confirm_state() {
    let code = AssistantRequest::Code {
        browser_token: "a".repeat(43),
    };
    assert!(
        decode(
            code,
            br#"{"account_code":"abcdef0123456789abcd","expires_at":1}"#
        )
        .is_none()
    );
    assert!(
        decode(
            AssistantRequest::Create,
            br#"{"browser_token":"short","expires_at":1}"#
        )
        .is_none()
    );
    assert!(decode(disconnect(), br#"{"disconnected":false}"#).is_none());
    assert!(decode(disconnect(), b"[true]").is_none());
    for body in [
        r#"{"label":"x","connected":false,"account_linked":true,"expires_at":null}"#,
        r#"{"label":"x","connected":true,"account_linked":false,"expires_at":1}"#,
        r#"{"label":"x","connected":false,"account_linked":false,"expires_at":null}"#,
        r#"{"label":"x","connected":true,"account_linked":true}"#,
        r#"{"label":"x\n","connected":true,"account_linked":true,"expires_at":null}"#,
    ] {
        assert!(decode(inspect(), body.as_bytes()).is_none());
    }
    let screen = br#"{"label":"x","connected":true,"account_linked":false,"expires_at":null,"command":{"status":"queued"}}"#;
    assert!(
        matches!(decode(inspect(), screen), Some(AssistantReply::Screen { label }) if label == "x")
    );
}

fn id(letter: &str) -> String {
    letter.repeat(43)
}

#[test]
fn waiting_requests_are_typed_and_driving_is_refused_before_a_browser_sees_it() {
    let sent = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let log = sent.clone();
    let agent = Agent::config_builder()
        .http_status_as_error(false)
        .middleware(move |request: Request<SendBody>, _: MiddlewareNext| {
            let operation = request.uri().path().rsplit('/').next().unwrap().to_owned();
            let mut body = String::new();
            request
                .into_body()
                .into_reader()
                .read_to_string(&mut body)?;
            log.lock().unwrap().push((
                operation.clone(),
                serde_json::from_str::<Value>(&body).unwrap(),
            ));
            let reply = json!({
                "connected": true, "account_linked": true, "label": "x", "expires_at": null,
                "command": { "id": id("a"), "name": "X", "status": "opened", "expires_at": 9 },
                "settings_command": { "id": id("b"), "operation": "prepare", "name": "Y",
                    "mode": "delta", "value": 5, "expires_at": 9 },
                "tools_command": { "id": id("c"), "operation": "run_shell", "expires_at": 9 },
                "drive_command": { "id": id("d"), "action": "lane_left", "operation": "execute" },
                "speed_read": { "id": id("e") },
            });
            Ok(Response::builder()
                .status(if operation == "poll" { 200 } else { 400 })
                .body(
                    Body::builder()
                        .mime_type("application/json")
                        .data(reply.to_string()),
                )?)
        })
        .build()
        .into();
    let relay = AssistantRelay { agent, port: 1234 };
    let reply = relay
        .request(
            ORIGIN,
            AssistantRequest::Poll {
                browser_token: id("t"),
            },
        )
        .unwrap();
    assert_eq!(
        json!(reply),
        json!({
            "status": "commands", "drive_refused": true,
            "settings": { "id": id("b"), "operation": "prepare", "name": "Y", "mode": "delta",
                "value": 5.0, "expires_at": 9 },
        })
    );
    let sent = sent.lock().unwrap();
    let operations: Vec<_> = sent
        .iter()
        .map(|(operation, _)| operation.as_str())
        .collect();
    assert_eq!(operations, ["poll", "drive_ack", "speed_read_ack"]);
    assert_eq!(sent[1].1["result"]["status"], "rejected");
    assert_eq!(sent[2].1["result"]["status"], "unavailable");
}

#[test]
fn acknowledgements_carry_only_the_typed_result() {
    let encode = |receipt: Value| {
        let receipt = serde_json::from_value(receipt).ok()?;
        acknowledgement(&id("a"), &receipt).ok()
    };
    let failed = |channel: &str, outcome: Value| {
        let (_, body) = encode(json!({ "channel": channel, "outcome": outcome })).unwrap();
        assert_eq!(body["result"]["status"], "failed");
        body["result"]["error"].as_str().unwrap().to_owned()
    };
    let blocked = json!({ "status": "blocked", "reason": "no_proposal" });
    assert_eq!(failed("settings", blocked), "no_proposal");
    assert_eq!(
        failed("tools", json!({ "status": "denied" })),
        "device_permission"
    );
    assert_eq!(
        failed("tools", json!({ "status": "unverified" })),
        "unverified"
    );
    let read =
        json!({ "status": "read", "name": "X", "current": 1, "min": 0, "max": 2, "step": 1 });
    let mut extra = read.clone();
    extra["secret"] = json!("kept here");
    let (operation, body) = encode(json!({
        "channel": "settings", "outcome": { "status": "result", "result": extra },
    }))
    .unwrap();
    assert_eq!((operation, &body["result"]), ("settings_ack", &read));
    let opened = encode(json!({ "channel": "screen", "opened": false })).unwrap();
    assert_eq!(opened.1["status"], "unavailable");
    assert!(encode(json!({ "channel": "drive", "opened": true })).is_none());
    assert!(acknowledgement("short", &AssistantReceipt::Screen { opened: true }).is_err());
}
