use super::*;
use crate::http::{SESSION, response_headers, router};
use axum::{
    Router,
    body::{Body, to_bytes},
    routing::post,
};
use serde_json::Value;
use tower::ServiceExt;

const HOST: &str = "127.0.0.1:31337";
const ORIGIN: &str = "http://127.0.0.1:31337";
const OTHER: &str = "http://127.0.0.1:31338";

#[cfg(unix)]
#[tokio::test]
async fn preferences_require_trusted_storage_and_only_allow_parked_admin_patches() {
    use crate::{
        http::{WEB_SETTINGS, router_with_services},
        jobs::JobStore,
    };
    use std::fs;
    let dir = std::env::temp_dir().join(format!("cw-http-{}", getrandom::u64().unwrap()));
    fs::create_dir(&dir).unwrap();
    let unknown = access();
    let reader = unknown.grant(Role::Reader, MAX_LIFETIME).unwrap();
    let admin = unknown.grant(Role::Admin, MAX_LIFETIME).unwrap();
    let read = || request(Method::GET, WEB_SETTINGS, Some(&reader));
    let patch = |user: &Credentials, body: &str| {
        let mut req = request(Method::PATCH, WEB_SETTINGS, Some(user));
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
    let app = |access| router_with_services(access, JobStore::memory(), Some(dir.clone()));
    send(
        &app(unknown.clone()),
        patch(&admin, valid),
        StatusCode::FORBIDDEN,
    )
    .await;
    let parked = app(unknown.with_vehicle_state(|| VehicleState::Parked));
    send(
        &parked,
        request(Method::GET, WEB_SETTINGS, None),
        StatusCode::UNAUTHORIZED,
    )
    .await;
    let fresh = send(&parked, read(), StatusCode::OK).await;
    assert_eq!(fresh["web_language"], "");
    send(&parked, patch(&reader, valid), StatusCode::FORBIDDEN).await;
    let mut missing = patch(&admin, valid);
    missing.headers_mut().remove(CSRF);
    send(&parked, missing, StatusCode::FORBIDDEN).await;
    for invalid in [
        r#"{}"#,
        r#"{"web_language":null}"#,
        r#"{"web_sound_volume":"1.50"}"#,
        r#"{"web_language":"en","web_language":"zh"}"#,
        r#"{"web_language":"ko","web_upload_url":"hidden"}"#,
    ] {
        send(&parked, patch(&admin, invalid), StatusCode::BAD_REQUEST).await;
    }
    send(
        &parked,
        patch(&admin, &" ".repeat(4097)),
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
    let saved = send(&parked, patch(&admin, valid), StatusCode::OK).await;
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
    let read = state.grant(Role::Reader, MAX_LIFETIME).unwrap();
    let admin = state.grant(Role::Admin, MAX_LIFETIME).unwrap();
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
    let snapshot = || request(Method::GET, "/api/v1/jobs", Some(&read));
    let clear = || request(Method::DELETE, "/api/v1/jobs/finished", Some(&admin));
    let lookup = || request(Method::GET, &path, Some(&read));
    let stop = || request(Method::POST, &cancel, Some(&admin));
    send(
        &app,
        request(Method::GET, &path, None),
        StatusCode::UNAUTHORIZED,
    )
    .await;
    send(
        &app,
        request(Method::POST, &cancel, Some(&read)),
        StatusCode::FORBIDDEN,
    )
    .await;
    let mut missing = stop();
    missing.headers_mut().remove(CSRF);
    send(&app, missing, StatusCode::FORBIDDEN).await;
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

fn request(method: Method, path: &str, credentials: Option<&Credentials>) -> Request {
    let mut req = Request::builder()
        .method(method)
        .uri(path)
        .header("Host", HOST)
        .header("Origin", ORIGIN)
        .header("Sec-Fetch-Site", "same-origin");
    if let Some(credentials) = credentials {
        req = req
            .header("Authorization", &credentials.authorization)
            .header(CSRF, &credentials.csrf);
    }
    req.body(Body::empty()).unwrap()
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
        CSRF,
    ] {
        assert!(!headers.contains_key(header));
    }
    let bytes = to_bytes(response.into_body(), 2048).await.unwrap();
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
async fn sessions_are_private_expiring_and_individually_revocable() {
    let state = access();
    let app = router(state.clone());
    let reader = state.grant(Role::Reader, MAX_LIFETIME).unwrap();
    let admin = state.grant(Role::Admin, MAX_LIFETIME).unwrap();
    let read = || request(Method::GET, SESSION, Some(&reader));
    let revoke = || request(Method::DELETE, SESSION, Some(&reader));
    let body = send(&app, read(), StatusCode::OK).await;
    assert_eq!(body["role"], "reader");
    assert!(body["expires_in_seconds"].as_u64().unwrap() > 0);
    assert_eq!(body.as_object().unwrap().len(), 2);
    assert!(reader.authorization.is_sensitive() && reader.csrf.is_sensitive());
    let mut ambient = request(Method::GET, SESSION, None);
    ambient
        .headers_mut()
        .insert(header::COOKIE, reader.authorization.clone());
    send(&app, ambient, StatusCode::UNAUTHORIZED).await;
    send(&router(access()), read(), StatusCode::UNAUTHORIZED).await;
    let mut wrong = revoke();
    wrong.headers_mut().insert(CSRF, admin.csrf.clone());
    send(&app, wrong, StatusCode::FORBIDDEN).await;
    send(&app, revoke(), StatusCode::NO_CONTENT).await;
    send(&app, read(), StatusCode::UNAUTHORIZED).await;
    let read_admin = || request(Method::GET, SESSION, Some(&admin));
    send(&app, read_admin(), StatusCode::OK).await;
    state.entries.lock().unwrap()[0].expires = Instant::now();
    send(&app, read_admin(), StatusCode::UNAUTHORIZED).await;
}

#[tokio::test]
async fn default_http_port_and_direct_navigation_allow_only_public_reads() {
    let state = Access::new("127.0.0.1:80".parse().unwrap());
    let grant = state.grant(Role::Reader, MAX_LIFETIME).unwrap();
    let app = router(state);
    let direct = |path| {
        Request::builder()
            .uri(path)
            .header("Host", "127.0.0.1")
            .header("Sec-Fetch-Site", "none")
            .header("Authorization", &grant.authorization)
            .body(Body::empty())
            .unwrap()
    };
    send(&app, direct(crate::http::HEALTH), StatusCode::OK).await;
    send(&app, direct(SESSION), StatusCode::FORBIDDEN).await;
    let mut logout = request(Method::DELETE, SESSION, Some(&grant));
    logout
        .headers_mut()
        .insert(header::HOST, HeaderValue::from_static("127.0.0.1"));
    logout
        .headers_mut()
        .insert(header::ORIGIN, HeaderValue::from_static("http://127.0.0.1"));
    send(&app, logout, StatusCode::NO_CONTENT).await;
}

#[tokio::test]
async fn origins_hosts_and_ambiguous_headers_fail_without_revocation() {
    let state = access();
    let app = router(state.clone());
    let grant = state.grant(Role::Reader, MAX_LIFETIME).unwrap();
    let revoke = || request(Method::DELETE, SESSION, Some(&grant));
    for (name, bad) in [
        ("host", "other.invalid"),
        ("origin", OTHER),
        ("origin", "null"),
        ("sec-fetch-site", "cross-site"),
        ("sec-fetch-site", "same-site"),
    ] {
        let mut req = revoke();
        req.headers_mut()
            .insert(name, HeaderValue::from_static(bad));
        send(&app, req, StatusCode::FORBIDDEN).await;
    }
    for name in ["host", "origin", CSRF] {
        let mut req = revoke();
        req.headers_mut().remove(name);
        send(&app, req, StatusCode::FORBIDDEN).await;
    }
    for name in ["host", "origin", "sec-fetch-site", "authorization", CSRF] {
        let mut req = revoke();
        req.headers_mut()
            .append(name, HeaderValue::from_static("duplicate"));
        send(&app, req, StatusCode::FORBIDDEN).await;
    }
    send(&app, revoke(), StatusCode::NO_CONTENT).await;
}

#[tokio::test]
async fn maintenance_requires_a_parked_vehicle_and_admin_on_every_request() {
    use std::sync::atomic::{AtomicBool, Ordering};
    let parked = Arc::new(AtomicBool::new(false));
    let flag = parked.clone();
    let state = access().with_vehicle_state(move || {
        if flag.load(Ordering::Relaxed) {
            VehicleState::Parked
        } else {
            VehicleState::Moving
        }
    });
    let reader = state.grant(Role::Reader, MAX_LIFETIME).unwrap();
    let admin = state.grant(Role::Admin, MAX_LIFETIME).unwrap();
    let route = |access: &Access| {
        Router::new()
            .route(
                "/test",
                access.guard(
                    Policy::Maintenance,
                    post(|headers: HeaderMap| async move {
                        for name in ["cookie", "authorization", CSRF, "proxy-authorization"] {
                            assert!(!headers.contains_key(name));
                        }
                        StatusCode::NO_CONTENT
                    }),
                ),
            )
            .layer(middleware::from_fn(response_headers))
    };
    let app = route(&state);
    let run = || request(Method::POST, "/test", Some(&admin));
    send(
        &app,
        request(Method::POST, "/test", None),
        StatusCode::UNAUTHORIZED,
    )
    .await;
    send(&app, run(), StatusCode::FORBIDDEN).await;
    parked.store(true, Ordering::Relaxed);
    send(
        &app,
        request(Method::POST, "/test", Some(&reader)),
        StatusCode::FORBIDDEN,
    )
    .await;
    let mut authorized = run();
    authorized
        .headers_mut()
        .insert(header::COOKIE, HeaderValue::from_static("ignored"));
    send(&app, authorized, StatusCode::NO_CONTENT).await;
    parked.store(false, Ordering::Relaxed);
    send(&app, run(), StatusCode::FORBIDDEN).await;
    let unknown = access();
    let session = unknown.grant(Role::Admin, MAX_LIFETIME).unwrap();
    send(
        &route(&unknown),
        request(Method::POST, "/test", Some(&session)),
        StatusCode::FORBIDDEN,
    )
    .await;
}
