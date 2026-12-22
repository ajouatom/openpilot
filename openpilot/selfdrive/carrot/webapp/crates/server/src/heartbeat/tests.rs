use super::*;
use axum::{
    Json, Router,
    response::{IntoResponse, Redirect},
    routing::post,
};
use serde_json::{Value, json};
use std::{fs, path::PathBuf, sync::Arc};

#[test]
fn registration_requires_a_trusted_destination_and_host_credentials() {
    for url in [
        "/relative",
        "http://localhost/heartbeat",
        "http://192.0.2.10/heartbeat",
        "http://127.0.0.1.example.invalid/heartbeat",
        "https://user:secret@example.invalid/heartbeat",
        "https://example.invalid:0/heartbeat",
        "https://example.invalid/heartbeat?token=private",
        "https://example.invalid/heartbeat#fragment",
    ] {
        assert!(Heartbeat::new(url.into(), "fixture".into(), 7000).is_err());
    }
    let url = "https://example.invalid/heartbeat";
    assert!(Heartbeat::new(url.into(), "fixture".into(), 7000).is_ok());
    assert!(Heartbeat::new(url.into(), "".into(), 7000).is_err());
    assert!(Heartbeat::new(url.into(), "fixture".into(), 0).is_err());
}

struct Trial(PathBuf);

impl Drop for Trial {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[tokio::test]
async fn registration_refreshes_params_and_only_publishes_bounded_outcomes() {
    let requests = Arc::new(Mutex::new(Vec::new()));
    let received = requests.clone();
    let app = Router::new().route(
        "/heartbeat",
        post(move |Json(body): Json<Value>| async move {
            let mut requests = received.lock().unwrap();
            requests.push(body);
            match requests.len() {
                2 => Redirect::temporary("/heartbeat").into_response(),
                3 => "x".repeat(RESPONSE_LIMIT as usize + 1).into_response(),
                _ => "private receiver message".into_response(),
            }
        }),
    );
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let endpoint = format!("http://{}/heartbeat", listener.local_addr().unwrap());
    let server = tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
    tokio::task::spawn_blocking(move || {
        let root = std::env::temp_dir().join(format!("cw-hb-{}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        let trial = Trial(root);
        let dir = trial.0.join("d");
        fs::create_dir(&dir).unwrap();
        let params = Params::open(&trial.0, "d").unwrap();
        let heartbeat = Heartbeat::new(endpoint, "fixture-token".into(), 7012).unwrap();
        assert_eq!(heartbeat.status().ok, None);
        assert_eq!(heartbeat.status().checked_at, None);
        fs::write(dir.join("GithubUsername"), "fixture-user").unwrap();
        fs::write(dir.join("Version"), "fixture-version").unwrap();
        fs::write(dir.join("IsOnroad"), "1").unwrap();
        heartbeat.tick(&params, Some("192.0.2.1".into()));
        let status = heartbeat.status();
        assert_eq!(status.ok, Some(true));
        let body = requests.lock().unwrap()[0].clone();
        let ts = body["ts"].as_u64().unwrap();
        assert!(ts > 0 && ts <= status.checked_at.unwrap());
        assert_eq!(
            body,
            json!({
                "github_id": "fixture-user", "token": "fixture-token", "local_ip": "192.0.2.1",
                "port": 7012, "version": "fixture-version", "is_onroad": true, "ts": ts,
            })
        );
        assert_eq!(
            serde_json::to_value(status)
                .unwrap()
                .as_object()
                .unwrap()
                .len(),
            2
        );

        fs::remove_file(dir.join("GithubUsername")).unwrap();
        fs::remove_file(dir.join("Version")).unwrap();
        fs::write(dir.join("IsOnroad"), "0").unwrap();
        for expected in [false, false, true] {
            heartbeat.tick(&params, None);
            assert_eq!(heartbeat.status().ok, Some(expected));
        }
        fs::write(dir.join("IsOnroad"), "malformed").unwrap();
        heartbeat.tick(&params, None);
        assert_eq!(heartbeat.status().ok, Some(false));
        let requests = requests.lock().unwrap();
        assert_eq!(requests.len(), 4);
        assert_eq!(requests[3]["is_onroad"], false);
        assert_eq!(requests[3]["local_ip"], "0.0.0.0");
        assert_eq!(requests[3].get("version"), Some(&Value::Null));
        assert_eq!(requests[3].get("github_id"), Some(&Value::Null));
    })
    .await
    .unwrap();
    server.abort();
}
