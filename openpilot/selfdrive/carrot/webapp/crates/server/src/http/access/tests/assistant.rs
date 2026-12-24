use super::*;
use crate::{
    http::{CAPABILITIES, HostSources, SettingsRoot, router_with_sources},
    jobs::JobStore,
    telemetry::Telemetry,
};
use serde_json::json;
use sha2::{Digest, Sha256};
use std::fs;

const OLD: &str = "http://10.225.84.19:7000";
const NEXT: &str = "http://192.168.0.178:7000";
const PROOF: &str = "/api/assistant/connection/proof";
const MOVE: &str = "/api/assistant/connection/move";

fn android(path: &str, body: impl ToString) -> Request {
    Request::builder()
        .method(Method::POST)
        .uri(path)
        .header(header::HOST, &NEXT[7..])
        .header(header::ORIGIN, NEXT)
        .header(header::CONTENT_TYPE, "application/json")
        .body(Body::from(body.to_string()))
        .unwrap()
}

#[tokio::test]
async fn installed_app_can_restore_only_existing_grants_on_the_verified_device() {
    // In-process router only. No socket is opened on either test address.
    let root = std::env::temp_dir().join(format!("cw-assistant-{}", getrandom::u64().unwrap()));
    fs::create_dir_all(root.join("state")).unwrap();
    let app = |enabled| {
        router_with_sources(
            Access::new(NEXT[7..].parse().unwrap()),
            JobStore::memory(),
            Some(root.clone()),
            SettingsRoot::read_only(root.clone(), "d".into()),
            Telemetry::default(),
            HostSources {
                restore_assistant: enabled,
                ..Default::default()
            },
        )
    };
    let token = "a".repeat(43);
    let owner = format!("{:x}", Sha256::digest(token.as_bytes()));
    let identity = format!("{:x}", Sha256::digest(owner.as_bytes()));
    let file = root.join("state/assistant_grants.json");
    fs::write(
        &file,
        json!({"version":1,"grants":{&owner:OLD}}).to_string(),
    )
    .unwrap();
    let challenge =
        json!({"previous_origin":OLD,"nonce":"n".repeat(43),"identifiers":{"settings":identity}});
    let transfer = json!({"previous_origin":OLD,"credentials":{"settings":token}});
    send(
        &app(false),
        android(MOVE, &transfer),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    let app = app(true);
    let caps = Request::builder()
        .uri(CAPABILITIES)
        .header(header::HOST, &NEXT[7..])
        .body(Body::empty())
        .unwrap();
    let info = send(&app, caps, StatusCode::OK).await;
    let features = info["supported_features"].as_array().unwrap();
    assert!(
        features.contains(&json!("assistant_proof")) && features.contains(&json!("assistant_move"))
    );
    assert!(!features.contains(&json!("assistant_connection")));

    send(
        &app,
        android(MOVE, json!([OLD,{"settings":token}])),
        StatusCode::BAD_REQUEST,
    )
    .await;
    let mut foreign = android(MOVE, &transfer);
    foreign
        .headers_mut()
        .insert(header::ORIGIN, HeaderValue::from_static(OLD));
    send(&app, foreign, StatusCode::FORBIDDEN).await;
    let mut wrong_type = android(MOVE, &transfer);
    wrong_type.headers_mut().remove(header::CONTENT_TYPE);
    send(&app, wrong_type, StatusCode::UNSUPPORTED_MEDIA_TYPE).await;
    send(
        &app,
        android(PROOF, " ".repeat(4097)),
        StatusCode::PAYLOAD_TOO_LARGE,
    )
    .await;
    let duplicate = format!(
        r#"{{"previous_origin":"{OLD}","credentials":{{"settings":"bad","settings":"{token}"}}}}"#
    );
    send(&app, android(MOVE, duplicate), StatusCode::BAD_REQUEST).await;
    let reply = send(&app, android(PROOF, &challenge), StatusCode::OK).await;
    assert_eq!(
        reply,
        json!({"ok":true,"proofs":{"settings":"264dade8666d5ded33e96a4260559b1519824b4768e6a1ac230321fc4c62e682"}})
    );
    let binding = || {
        serde_json::from_slice::<Value>(&fs::read(&file).unwrap()).unwrap()["grants"][&owner]
            .clone()
    };
    assert_eq!(binding(), OLD);
    let moved = send(&app, android(MOVE, &transfer), StatusCode::OK).await;
    assert_eq!(moved, json!({"ok":true,"moved":["settings"]}));
    assert_eq!(binding(), NEXT);
    assert_eq!(
        send(
            &app,
            android(crate::http::ASSISTANT_PROOF, &challenge),
            StatusCode::OK
        )
        .await,
        reply
    );
    assert_eq!(
        send(
            &app,
            android(crate::http::ASSISTANT_MOVE, &transfer),
            StatusCode::OK
        )
        .await,
        moved
    );
    fs::remove_dir_all(root).unwrap();
}
