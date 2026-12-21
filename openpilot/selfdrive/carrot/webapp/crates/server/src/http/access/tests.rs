use super::*;
use crate::http::router;
use axum::{
    Router,
    body::{Body, to_bytes},
    http::header,
};
use serde_json::Value;
use tower::ServiceExt;

const HOST: &str = "127.0.0.1:31337";
const ORIGIN: &str = "http://127.0.0.1:31337";
const OTHER: &str = "http://127.0.0.1:31338";

#[cfg(unix)]
#[tokio::test]
async fn snapshot_only_returns_readable_values_for_the_current_vehicle() {
    use crate::{
        http::{SETTINGS, router_with_services},
        jobs::JobStore,
    };
    use std::fs;
    let root = std::env::temp_dir().join(format!("cw-catalog-{}", getrandom::u64().unwrap()));
    let dir = root.join("d");
    fs::create_dir_all(&dir).unwrap();
    for (name, value) in [
        ("CarName", "KIA EXAMPLE"),
        ("IsMetric", "0"),
        ("LongTuningKf", "1"),
        ("CruiseGapLevels", "0"),
        ("AutoTurnControlSpeedTurn", "80"),
        ("AutoTurnControl", "malformed"),
        ("SoundLanguageSetting", "auto"),
        ("SoundVolumeAdjust", "0"),
        ("UnlistedKey", "42"),
        ("CenterToFrontRatio", "30"),
    ] {
        fs::write(dir.join(name), value).unwrap();
    }
    let app = router_with_services(
        access(),
        JobStore::memory(),
        None,
        Some((root.clone(), "d".into())),
        Default::default(),
    );
    let read = || request(Method::GET, SETTINGS);
    let data = send(&app, read(), StatusCode::OK).await;
    assert_eq!(data["vehicle_brand"], "hyundai");
    assert!(data["items"].get("LongTuningKf").is_none());
    assert_eq!(data["is_metric"], false);
    assert_eq!(
        data["values"],
        serde_json::json!({
            "AutoTurnControlSpeedTurn":80,"CruiseGapLevels":3,"SoundLanguageSetting":"auto","SoundVolumeAdjust":0
        })
    );
    let gaps = &data["items"]["CruiseGapLevels"];
    assert_eq!(gaps["options"]["ko"].as_array().unwrap().len(), 2);
    assert_eq!(gaps["max"], 3);
    assert_eq!(gaps["default"], 3);
    fs::write(dir.join("LongitudinalPersonalityMax"), "4").unwrap();
    fs::write(dir.join("IsMetric"), "bad").unwrap();
    fs::write(dir.join("AutoTurnControlSpeedTurn"), "999").unwrap();
    let next = send(&app, read(), StatusCode::OK).await;
    assert!(next["is_metric"].is_null());
    assert!(next["values"].get("AutoTurnControlSpeedTurn").is_none());
    assert_eq!(next["values"]["CruiseGapLevels"], 4);
    assert_eq!(fs::read(dir.join("CruiseGapLevels")).unwrap(), b"0");
    fs::remove_dir_all(&root).unwrap();
    send(&app, read(), StatusCode::SERVICE_UNAVAILABLE).await;
    assert!(!root.exists());
}

#[cfg(unix)]
#[tokio::test]
async fn local_preferences_read_and_patch_without_login() {
    use crate::{
        http::{WEB_SETTINGS, router_with_services},
        jobs::JobStore,
    };
    use std::fs;
    let dir = std::env::temp_dir().join(format!("cw-http-{}", getrandom::u64().unwrap()));
    fs::create_dir(&dir).unwrap();
    let unknown = access();
    let read = || request(Method::GET, WEB_SETTINGS);
    let patch = |body: &str| {
        let mut req = request(Method::PATCH, WEB_SETTINGS);
        req.headers_mut().insert(
            header::CONTENT_TYPE,
            HeaderValue::from_static("application/json"),
        );
        *req.body_mut() = Body::from(body.to_owned());
        req
    };
    let valid = r#"{"web_language":"ko","web_sound_volume":"0.35"}"#;
    send(
        &router(unknown.clone()),
        read(),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    let app = |access| {
        router_with_services(
            access,
            JobStore::memory(),
            Some(dir.clone()),
            None,
            Default::default(),
        )
    };
    send(&app(unknown.clone()), patch(valid), StatusCode::FORBIDDEN).await;
    let parked = app(unknown.with_vehicle_state(|| VehicleState::Parked));
    let fresh = send(&parked, read(), StatusCode::OK).await;
    assert_eq!(fresh["web_language"], "");
    for invalid in [
        r#"{}"#,
        r#"{"web_language":null}"#,
        r#"{"web_sound_volume":"1.50"}"#,
        r#"{"web_language":"en","web_language":"zh"}"#,
        r#"{"web_language":"ko","web_upload_url":"hidden"}"#,
    ] {
        send(&parked, patch(invalid), StatusCode::BAD_REQUEST).await;
    }
    send(
        &parked,
        patch(&" ".repeat(4097)),
        StatusCode::PAYLOAD_TOO_LARGE,
    )
    .await;
    assert!(!dir.join("state").exists());
    fs::create_dir(dir.join("state")).unwrap();
    fs::write(
        dir.join("state/web_settings.json"),
        r#"{"web_upload_url":"hidden","replay_hud_visible":true}"#,
    )
    .unwrap();
    let saved = send(&parked, patch(valid), StatusCode::OK).await;
    assert_eq!(saved.as_object().unwrap().len(), 6);
    assert_eq!(saved["web_language"], "ko");
    assert_eq!(saved["web_sound_volume"], "0.35");
    assert_eq!(saved["replay_hud_visible"], true);
    assert!(!saved.to_string().contains("hidden"));
    assert_eq!(send(&parked, read(), StatusCode::OK).await, saved);
    fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn jobs_share_results_and_separate_cancellation_from_history_removal() {
    use crate::{
        http::router_with_jobs,
        jobs::{JobStore, Submission},
    };
    use carrot_protocol::jobs::JobKind;
    let state = access().with_vehicle_state(|| VehicleState::Parked);
    let store = JobStore::memory();
    let app = router_with_jobs(state, store.clone());
    let job = store
        .submit(Submission {
            request_id: 42,
            key: 71,
            kind: JobKind::Diagnostics,
            total: 3,
            cancelable: true,
        })
        .unwrap()
        .job;
    let key = &job.job_id;
    let path = format!("/api/v1/jobs/{key}");
    let cancel = format!("{path}/cancel");
    let snapshot = || request(Method::GET, "/api/v1/jobs");
    let clear = || request(Method::DELETE, "/api/v1/jobs/finished");
    let lookup = || request(Method::GET, &path);
    let stop = || request(Method::POST, &cancel);
    send(&app, lookup(), StatusCode::OK).await;
    store.progress(key, 1, 0).unwrap();
    send(&app, clear(), StatusCode::NO_CONTENT).await;
    let pending = send(&app, stop(), StatusCode::ACCEPTED).await;
    assert_eq!(pending["status"], "cancel_requested");
    assert_eq!(pending["succeeded"], 1);
    assert_eq!(pending["request_id"], "42");
    store.refuse_cancel(key).unwrap();
    assert_eq!(
        send(&app, stop(), StatusCode::CONFLICT).await["code"],
        "NOT_CANCELABLE"
    );
    store.finish(key, 2, 1).unwrap();
    let result = send(&app, lookup(), StatusCode::OK).await;
    assert_eq!(result["status"], "partial_failure");
    assert_eq!(
        send(&app, snapshot(), StatusCode::OK).await["jobs"][0],
        result
    );
    send(&app, clear(), StatusCode::NO_CONTENT).await;
    send(&app, lookup(), StatusCode::NOT_FOUND).await;
    assert_eq!(
        send(&app, snapshot(), StatusCode::OK).await["jobs"],
        serde_json::json!([])
    );
}

fn access() -> Access {
    Access::new(HOST.parse().unwrap())
}

fn request(method: Method, path: &str) -> Request {
    Request::builder()
        .method(method)
        .uri(path)
        .header("Host", HOST)
        .header("Origin", ORIGIN)
        .header("Sec-Fetch-Site", "same-origin")
        .body(Body::empty())
        .unwrap()
}

async fn send(app: &Router, req: Request, expected: StatusCode) -> Value {
    let response = app.clone().oneshot(req).await.unwrap();
    assert_eq!(response.status(), expected);
    let headers = response.headers();
    assert_eq!(headers[header::CACHE_CONTROL], "no-store");
    for header in [
        "access-control-allow-origin",
        "set-cookie",
        "authorization",
        "www-authenticate",
    ] {
        assert!(!headers.contains_key(header));
    }
    let bytes = to_bytes(response.into_body(), 1024 * 1024).await.unwrap();
    if expected == StatusCode::NO_CONTENT {
        assert!(bytes.is_empty());
        return Value::Null;
    }
    let body: Value = serde_json::from_slice(&bytes).unwrap();
    if expected.is_client_error() {
        assert_eq!(body["status"], expected.as_u16());
        assert_eq!(body.as_object().unwrap().len(), 5);
    }
    body
}

#[tokio::test]
async fn direct_navigation_accepts_the_default_http_port() {
    let app = router(Access::new("127.0.0.1:80".parse().unwrap()));
    for path in [crate::http::HEALTH, crate::http::JOBS] {
        let req = Request::builder()
            .uri(path)
            .header("Host", "127.0.0.1")
            .header("Sec-Fetch-Site", "none")
            .body(Body::empty())
            .unwrap();
        send(&app, req, StatusCode::OK).await;
    }
}

#[tokio::test]
async fn local_writes_check_origin_host_and_duplicate_headers() {
    let app = router(access().with_vehicle_state(|| VehicleState::Parked));
    let clear = || request(Method::DELETE, crate::http::FINISHED_JOBS);
    for (name, bad) in [
        ("host", "other.invalid"),
        ("origin", OTHER),
        ("origin", "null"),
        ("sec-fetch-site", "cross-site"),
        ("sec-fetch-site", "same-site"),
    ] {
        let mut req = clear();
        req.headers_mut()
            .insert(name, HeaderValue::from_static(bad));
        send(&app, req, StatusCode::FORBIDDEN).await;
    }
    for name in ["host", "origin"] {
        let mut req = clear();
        req.headers_mut().remove(name);
        send(&app, req, StatusCode::FORBIDDEN).await;
    }
    for name in ["host", "origin", "sec-fetch-site"] {
        let mut req = clear();
        req.headers_mut()
            .append(name, HeaderValue::from_static("duplicate"));
        send(&app, req, StatusCode::FORBIDDEN).await;
    }
    send(&app, clear(), StatusCode::NO_CONTENT).await;
}

#[tokio::test]
async fn maintenance_checks_vehicle_state_on_every_request() {
    use std::sync::atomic::{AtomicBool, Ordering};
    let parked = Arc::new(AtomicBool::new(false));
    let flag = parked.clone();
    let app = router(access().with_vehicle_state(move || {
        if flag.load(Ordering::Relaxed) {
            VehicleState::Parked
        } else {
            VehicleState::Moving
        }
    }));
    let clear = || request(Method::DELETE, crate::http::FINISHED_JOBS);
    send(&app, clear(), StatusCode::FORBIDDEN).await;
    parked.store(true, Ordering::Relaxed);
    send(&app, clear(), StatusCode::NO_CONTENT).await;
    send(&router(access()), clear(), StatusCode::FORBIDDEN).await;
}
