use super::*;
use serde_json::json;
use ureq::{http::Request, middleware::MiddlewareNext};

#[test]
fn only_absolute_receiver_urls_with_no_credentials_or_query() {
    for base in [
        "https://vault.example/receiver/v2",
        "http://127.0.0.1:1234",
        "https://vault.example/path%20prefix",
        "http://[::1]:8080/prefix",
    ] {
        assert_eq!(normalize(&format!(" {base}/// ")).as_deref(), Some(base));
    }
    for base in [
        "",
        "/receiver",
        "file://vault",
        "https://",
        "http://:123",
        "http://vault:65536",
        "http://vault:bad",
        "http://vault:0",
        "https://vault#fragment",
        "https://vault/p?q=1",
        "https://user@vault",
        "https://user:pass@vault",
        "https://vault\\other",
        "https://vault/../api",
        "https://vault/prefix%zz",
        "https://vault/prefix%0",
    ] {
        assert!(normalize(base).is_none(), "{base}");
    }
}

#[test]
fn static_authorization_never_requests_an_automatic_session() {
    let mut client = Client::new(
        "https://vault.invalid/prefix",
        Some("fixture"),
        json!({"deviceId":"12345678","serial":"12345678"}),
    )
    .unwrap();
    assert_eq!(client.device, "12345678");
    client.agent = Agent::config_builder()
        .middleware(|request: Request<SendBody>, _: MiddlewareNext| {
            assert_eq!(request.uri().path(), "/prefix/api/v1/health");
            let auth = &request.headers()[header::AUTHORIZATION];
            assert_eq!(auth, "Bearer fixture");
            assert!(auth.is_sensitive());
            Ok(Response::new(Body::builder().data(r#"{"ok":true}"#)))
        })
        .build()
        .into();
    client.test().unwrap();
    client.start().unwrap();
}

#[test]
fn tmux_uses_managed_auth_and_requires_a_matching_single_file_receipt() {
    let mut client = Client::new(
        "https://vault.invalid/prefix",
        Some("fixture"),
        json!({"deviceId":"web-fixture"}),
    )
    .unwrap();
    client.agent = Agent::config_builder()
        .middleware(|request: Request<SendBody>, _: MiddlewareNext| {
            assert_eq!(request.method(), "POST");
            assert_eq!(request.uri().path(), "/prefix/api/v1/tmux/upload");
            assert!(request.headers()[header::AUTHORIZATION].is_sensitive());
            Ok(Response::new(
                Body::builder().data(r#"{"ok":true,"size":5,"files":1}"#),
            ))
        })
        .build()
        .into();
    client.send_tmux(b"test\n").unwrap();

    for (status, data) in [
        (202, r#"{"ok":true,"size":5,"files":1}"#),
        (200, r#"{"ok":true}"#),
        (200, r#"{"ok":false,"size":5,"files":1}"#),
        (200, r#"{"ok":true,"size":4,"files":1}"#),
        (200, r#"{"ok":true,"size":5,"files":2}"#),
    ] {
        let response = Response::builder()
            .status(status)
            .body(Body::builder().data(data))
            .unwrap();
        assert_eq!(tmux_receipt(response, 5), Err(Error::Receipt));
    }
}

#[test]
fn receipt_requires_bounded_typed_json_and_successful_status() {
    for data in [
        "not-json",
        "{}",
        r#"{"ok":false}"#,
        r#"{"ok":"true"}"#,
        r#"{"ok":true,"size":-1}"#,
        r#"{"ok":true,"size":"5"}"#,
        r#"{"ok":true,"size":5,"size":6}"#,
        &format!(r#"{{"ok":true,"extra":"{}"}}"#, "x".repeat(16 * 1024)),
    ] {
        let response = Response::new(Body::builder().data(data));
        assert!(matches!(receipt(response), Err(Error::Receipt)));
    }
    let response = Response::builder()
        .status(307)
        .body(Body::builder().data(r#"{"ok":true}"#))
        .unwrap();
    assert!(matches!(receipt(response), Err(Error::Transport)));
}

#[test]
fn progress_can_stop_before_releasing_a_chunk() {
    let mut chunks = Vec::new();
    let mut reader = UploadReader {
        source: b"abcdef".as_slice(),
        progress: |count: u64| {
            chunks.push(count);
            count < 4
        },
        sent: 0,
        failure: None,
    };
    assert_eq!(reader.read(&mut [0; 2]).unwrap(), 2);
    assert!(reader.read(&mut [0; 2]).is_err());
    assert_eq!(reader.failure, Some(Error::Canceled));
    assert_eq!(chunks, [2, 4]);
}
