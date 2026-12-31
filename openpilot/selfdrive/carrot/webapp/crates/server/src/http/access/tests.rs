use super::*;
use crate::http::router;
use axum::{
    Router,
    body::{Body, to_bytes},
    http::header,
};
use serde_json::Value;
use tower::ServiceExt;

#[cfg(unix)]
mod assistant;
#[cfg(unix)]
mod audit;
#[cfg(unix)]
mod popular;
#[cfg(unix)]
mod profiles;
#[cfg(target_os = "linux")]
mod research;
#[cfg(unix)]
mod stock;
#[cfg(unix)]
mod system;
#[cfg(unix)]
mod update;
#[cfg(unix)]
mod upload;
#[cfg(unix)]
mod vehicle;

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
        Some(crate::http::SettingsRoot::read_only(
            root.clone(),
            "d".into(),
        )),
        Default::default(),
    );
    let read = || request(Method::GET, SETTINGS);
    let data = send(&app, read(), StatusCode::OK).await;
    assert_eq!(data["vehicle_brand"], "hyundai");
    // Not used on this car: only the search has it, with the stored value.
    assert_eq!(data["items"]["LongTuningKf"]["search_only"], true);
    assert_eq!(data["is_metric"], false);
    assert_eq!(
        data["values"],
        serde_json::json!({
            "AutoTurnControlSpeedTurn":80,"CenterToFrontRatio":31,"CruiseGapLevels":3,"LongTuningKf":1,"SoundLanguageSetting":"auto","SoundVolumeAdjust":0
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
    // Saved before the range became narrower.
    let speed = &next["items"]["AutoTurnControlSpeedTurn"];
    assert!(speed["max"].as_i64().unwrap() < 999);
    assert_eq!(next["values"]["AutoTurnControlSpeedTurn"], speed["max"]);
    assert_eq!(next["values"]["CruiseGapLevels"], 4);
    assert_eq!(fs::read(dir.join("CruiseGapLevels")).unwrap(), b"0");
    fs::remove_dir_all(&root).unwrap();
    send(&app, read(), StatusCode::SERVICE_UNAVAILABLE).await;
    assert!(!root.exists());
}

#[cfg(unix)]
#[tokio::test]
async fn local_preferences_read_and_patch_without_login() {
    use crate::{http::WEB_SETTINGS, jobs::JobStore};
    use std::fs;
    let dir = std::env::temp_dir().join(format!("cw-http-{}", getrandom::u64().unwrap()));
    fs::create_dir(&dir).unwrap();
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
    send(&router(access()), read(), StatusCode::SERVICE_UNAVAILABLE).await;
    let app = crate::http::router_with_sources(
        access(),
        JobStore::memory(),
        Some(dir.clone()),
        crate::http::SettingsRoot::read_only(dir.clone(), "d".into()),
        Default::default(),
        crate::http::HostSources {
            write_preferences: true,
            ..Default::default()
        },
    );
    let fresh = send(&app, read(), StatusCode::OK).await;
    assert_eq!(fresh["web_language"], "");
    assert_eq!(fresh["drive_hud_visible"], true);
    assert_eq!(fresh["carrot_navi_vertical_mode"], "area_1");
    for invalid in [
        r#"{}"#,
        r#"{"web_language":null}"#,
        r#"{"web_sound_volume":"1.50"}"#,
        r#"{"web_language":"en","web_language":"zh"}"#,
        r#"{"web_language":"ko","web_upload_url":"hidden"}"#,
        r#"{"drive_hud_visible":null}"#,
        r#"{"carrot_navi_vertical_split_ratio":"0.52"}"#,
        r#"{"carrot_navi_horizontal_area_1":"mapbox"}"#,
        r#"{"carrot_navi_vertical_mode":"invalid"}"#,
    ] {
        send(&app, patch(invalid), StatusCode::BAD_REQUEST).await;
    }
    send(
        &app,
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
    let saved = send(&app, patch(valid), StatusCode::OK).await;
    assert_eq!(saved.as_object().unwrap().len(), 18);
    assert_eq!(saved["web_language"], "ko");
    assert_eq!(saved["web_sound_volume"], "0.35");
    assert_eq!(saved["replay_hud_visible"], true);
    assert_eq!(saved["carrot_navi_vertical_mode"], "split");
    assert!(!saved.to_string().contains("hidden"));
    assert_eq!(send(&app, read(), StatusCode::OK).await, saved);
    let layout = r#"{"drive_hud_visible":false,"carrot_navi_vertical_area_1":"navigation",
        "carrot_navi_vertical_area_2":"vision","carrot_navi_vertical_split_ratio":"0.35"}"#;
    let updated = send(&app, patch(layout), StatusCode::OK).await;
    assert_eq!(updated["drive_hud_visible"], false);
    assert_eq!(updated["replay_hud_visible"], true);
    assert_eq!(updated["carrot_navi_vertical_area_1"], "navigation");
    assert_eq!(updated["carrot_navi_vertical_area_2"], "vision");
    assert_eq!(updated["carrot_navi_vertical_split_ratio"], "0.35");
    assert_eq!(updated["carrot_navi_split_ratio"], "0.70");
    assert_eq!(send(&app, read(), StatusCode::OK).await, updated);
    fs::remove_dir_all(dir).unwrap();
}

#[tokio::test]
async fn jobs_share_results_and_separate_cancellation_from_history_removal() {
    use crate::{
        http::router_with_jobs,
        jobs::{JobStore, Submission},
    };
    use carrot_protocol::jobs::JobKind;
    let store = JobStore::memory();
    let app = router_with_jobs(access(), store.clone());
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
    let post_notice = |body: &str| {
        let mut req = request(Method::POST, "/api/v1/jobs/notice");
        req.headers_mut()
            .insert(header::CONTENT_TYPE, "application/json".parse().unwrap());
        *req.body_mut() = Body::from(body.to_string());
        req
    };
    for body in [
        r#"{"action":"settings_copied","count":0}"#,
        r#"{"action":"settings_copied","count":1,"values":{"example":1}}"#,
        r#"{"action":"unknown","count":1}"#,
    ] {
        send(&app, post_notice(body), StatusCode::BAD_REQUEST).await;
    }
    let notice = serde_json::json!({"action":"settings_copied","count":3});
    let saved = send(&app, post_notice(&notice.to_string()), StatusCode::OK).await;
    assert_eq!(saved["notice"], notice);
    let short = send(
        &app,
        request(Method::GET, "/api/v1/jobs?limit=1"),
        StatusCode::OK,
    )
    .await;
    assert_eq!(short["jobs"], serde_json::json!([saved]));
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

#[cfg(unix)]
#[tokio::test]
async fn brightness_trial_checks_the_version_and_restores_the_original_from_a_fresh_read() {
    use crate::{
        http::{CAPABILITIES, SETTING_VALUE, SETTINGS, SettingsRoot, router_with_services},
        jobs::JobStore,
    };
    use carrot_platform::BRIGHTNESS_KEY as KEY;
    use serde_json::json;
    use std::fs;
    let root = std::env::temp_dir().join(format!("cw-trial-{}", getrandom::u64().unwrap()));
    let dir = root.join("d");
    fs::create_dir_all(&dir).unwrap();
    let file = dir.join(KEY);
    fs::write(&file, "37").unwrap();
    fs::write(dir.join("IsMetric"), "1").unwrap();
    let server = |trial| {
        let source = if trial {
            SettingsRoot::read_only(root.clone(), "d".into())
                .with_brightness()
                .with_history()
        } else {
            SettingsRoot::read_only(root.clone(), "d".into())
        };
        router_with_services(
            access(),
            JobStore::memory(),
            None,
            Some(source),
            Default::default(),
        )
    };
    let read = || request(Method::GET, SETTINGS);
    let features = || request(Method::GET, CAPABILITIES);
    let write = |body: Value| {
        let mut req = request(Method::PATCH, SETTING_VALUE);
        req.headers_mut().insert(
            header::CONTENT_TYPE,
            HeaderValue::from_static("application/json"),
        );
        *req.body_mut() = Body::from(body.to_string());
        req
    };
    let trial = server(true);
    let initial = send(&trial, read(), StatusCode::OK).await;
    assert_eq!(initial["versions"].as_object().unwrap().len(), 1);
    let version = &initial["versions"][KEY];
    let original = &initial["values"][KEY];
    assert_eq!(original, 37);
    let patch = |value: Value| json!({"name":KEY,"value":value,"expected_version":version});
    let available = |data: &Value| {
        data["supported_features"]
            .as_array()
            .unwrap()
            .contains(&json!("update_setting"))
    };
    assert!(available(&send(&trial, features(), StatusCode::OK).await));
    let readonly = server(false);
    assert!(!available(
        &send(&readonly, features(), StatusCode::OK).await
    ));
    assert!(
        send(&readonly, read(), StatusCode::OK)
            .await
            .get("versions")
            .is_none()
    );
    send(
        &readonly,
        write(patch(json!(0))),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    for body in [
        patch(json!(-1)),
        patch(json!(101)),
        patch(json!(4.5)),
        patch(json!("80")),
        json!({"name":"IsMetric","value":0,"expected_version":version}),
        json!({"name":KEY,"value":0}),
        json!({"name":KEY,"value":0,"expected_version":version,"extra":true}),
    ] {
        send(&trial, write(body), StatusCode::BAD_REQUEST).await;
    }
    assert_eq!(fs::read_to_string(&file).unwrap(), "37");
    assert!(!root.join(".lock").exists());
    // A native writer holding .lock must not be bypassed.
    let lock = fs::File::create(root.join(".lock")).unwrap();
    lock.lock().unwrap();
    send(
        &trial,
        write(patch(json!(0))),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    drop(lock);
    let saved = send(&trial, write(patch(json!(0))), StatusCode::OK).await;
    assert_eq!(saved["value"], 0);
    assert_ne!(saved["version"], *version);
    send(&trial, write(patch(json!(80))), StatusCode::CONFLICT).await;
    let after = send(&trial, read(), StatusCode::OK).await;
    assert_eq!(after["values"][KEY], 0);
    assert_eq!(after["versions"][KEY], saved["version"]);
    let restore = json!({"name":KEY,"value":original,"expected_version":after["versions"][KEY]});
    send(&trial, write(restore), StatusCode::OK).await;
    let restored = send(&trial, read(), StatusCode::OK).await;
    assert_eq!(restored["values"], initial["values"]);
    assert_ne!(restored["versions"][KEY], *version);
    assert_eq!(fs::read_to_string(file).unwrap(), "37");
    assert_eq!(fs::read_to_string(dir.join("IsMetric")).unwrap(), "1");
    fs::remove_dir_all(root).unwrap();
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
    let (parts, body) = response.into_parts();
    let headers = &parts.headers;
    let id = headers["x-request-id"].to_str().unwrap();
    assert!(!id.is_empty());
    assert_eq!(headers[header::CACHE_CONTROL], "no-store");
    for header in [
        "access-control-allow-origin",
        "set-cookie",
        "authorization",
        "www-authenticate",
    ] {
        assert!(!headers.contains_key(header));
    }
    let bytes = to_bytes(body, 1024 * 1024).await.unwrap();
    if expected == StatusCode::NO_CONTENT {
        assert!(bytes.is_empty());
        return Value::Null;
    }
    let body: Value = serde_json::from_slice(&bytes).unwrap();
    if expected.is_client_error() || expected.is_server_error() {
        assert_eq!(headers[header::CONTENT_TYPE], "application/problem+json");
        assert_eq!(body["status"], expected.as_u16());
        assert_eq!(body["request_id"], id);
        if expected.is_client_error() {
            assert_eq!(body.as_object().unwrap().len(), 5);
        }
    } else {
        assert_eq!(headers[header::CONTENT_TYPE], "application/json");
    }
    body
}

#[tokio::test]
async fn malformed_path_parameters_return_problems_before_domain_access() {
    let app = router(access());
    for (method, path) in [
        (Method::GET, "/api/v1/device/guide/%FF"),
        (Method::GET, "/api/v1/settings/profiles/%C3%28"),
        (Method::GET, "/api/v1/jobs/%ZZ"),
        (Method::POST, "/api/v1/jobs/%1/cancel"),
    ] {
        let problem = send(&app, request(method, path), StatusCode::BAD_REQUEST).await;
        assert_eq!(problem["code"], "INVALID_REQUEST");
    }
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
    let app = router(access());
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
async fn maintenance_does_not_require_vehicle_telemetry() {
    let clear = || request(Method::DELETE, crate::http::FINISHED_JOBS);
    send(&router(access()), clear(), StatusCode::NO_CONTENT).await;
}

#[tokio::test]
async fn only_the_cavdy_socket_client_may_omit_origin_on_the_legacy_navigation_paths() {
    // Same header set as Cavdy's PlainWebSocket. No navigation source is attached,
    // so a request that passes the guard answers 503 instead of upgrading.
    let cavdy = |path: &str| {
        Request::builder()
            .uri(path)
            .header("Host", HOST)
            .header("Upgrade", "websocket")
            .header("Connection", "Upgrade")
            .header("Sec-WebSocket-Key", "dGhlIHNhbXBsZSBub25jZQ==")
            .header("Sec-WebSocket-Version", "13")
            .body(Body::empty())
            .unwrap()
    };
    let app = router(access());
    let state = "/ws/carrot_navi/state?client_id=cavdy-navdy&takeover=1";
    let media = "/ws/carrot_navi/media?client_id=cavdy-navdy&map=1&profile=cavdy_hud";
    for path in [state, media] {
        send(&app, cavdy(path), StatusCode::SERVICE_UNAVAILABLE).await;
    }
    for path in [
        "/ws/carrot_navi/state",
        "/ws/carrot_navi/state?client_id=other&takeover=1",
        "/ws/carrot_navi/state?client_id=cavdy-navdy&client_id=other",
        "/ws/carrot_navi/state?client_id=other&client_id=cavdy-navdy",
        "/api/v1/navi/state?client_id=cavdy-navdy&takeover=1",
        "/api/v1/navi/media?client_id=cavdy-navdy&map=1",
        "/api/v1/stream?client_id=cavdy-navdy",
    ] {
        send(&app, cavdy(path), StatusCode::FORBIDDEN).await;
    }
    for (name, value) in [
        ("origin", OTHER),
        ("origin", "null"),
        ("sec-fetch-site", "cross-site"),
        ("sec-fetch-site", "none"),
        ("sec-fetch-mode", "websocket"),
        ("cookie", "a=b"),
        ("host", "other.invalid"),
        ("upgrade", "h2c"),
    ] {
        let mut req = cavdy(state);
        req.headers_mut()
            .insert(name, HeaderValue::from_static(value));
        send(&app, req, StatusCode::FORBIDDEN).await;
    }
    let mut same = cavdy(state);
    same.headers_mut()
        .insert("origin", HeaderValue::from_static(ORIGIN));
    send(&app, same, StatusCode::SERVICE_UNAVAILABLE).await;
}

#[tokio::test]
async fn car_data_opens_to_programs_and_to_this_page_but_not_to_other_pages() {
    let ask = |path: &str, headers: &[(&'static str, &'static str)]| {
        let mut request = Request::builder().uri(path).header("Host", HOST);
        for (name, value) in headers {
            request = request.header(*name, *value);
        }
        request.body(Body::empty()).unwrap()
    };
    // No car data is attached, so a request that passes the guard answers 503.
    let app = router(access());
    let upgrade = ("Upgrade", "websocket");
    for path in [
        "/ws/compact_state?services=carState",
        "/ws/raw/carState",
        "/ws/raw_multiplex?services=carState",
        "/ws/camera/road",
        "/api/v1/data?services=carState",
    ] {
        for (status, headers) in [
            (StatusCode::SERVICE_UNAVAILABLE, vec![upgrade]),
            (
                StatusCode::SERVICE_UNAVAILABLE,
                vec![upgrade, ("Origin", ORIGIN)],
            ),
            (StatusCode::FORBIDDEN, vec![]),
            (StatusCode::FORBIDDEN, vec![upgrade, ("Origin", OTHER)]),
            (StatusCode::FORBIDDEN, vec![upgrade, ("Origin", "null")]),
            (StatusCode::FORBIDDEN, vec![upgrade, ("Cookie", "a=b")]),
            (
                StatusCode::FORBIDDEN,
                vec![upgrade, ("Sec-Fetch-Mode", "websocket")],
            ),
        ] {
            send(&app, ask(path, &headers), status).await;
        }
    }
    let list = "/api/v1/data/services";
    send(&app, ask(list, &[]), StatusCode::SERVICE_UNAVAILABLE).await;
    send(&app, ask(list, &[("Origin", OTHER)]), StatusCode::FORBIDDEN).await;
}
