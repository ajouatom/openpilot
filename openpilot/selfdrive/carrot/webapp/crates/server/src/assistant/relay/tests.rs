use super::*;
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
