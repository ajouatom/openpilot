use super::*;
use crate::{
    http::{
        SETTING_VALUE, SETTINGS, SETTINGS_AUDIT, SETTINGS_BASELINE, SETTINGS_FAVORITES,
        SETTINGS_HISTORY, SettingsRoot, router_with_services,
    },
    jobs::JobStore,
};
use carrot_platform::BRIGHTNESS_KEY as KEY;
use serde_json::json;
use std::{fs, path::Path};

fn host(root: &Path, trial: bool) -> Router {
    let params = if trial {
        SettingsRoot::read_only(root.into(), "d".into())
            .with_brightness()
            .with_history()
    } else {
        SettingsRoot::read_only(root.into(), "d".into())
    };
    router_with_services(
        access(),
        JobStore::memory(),
        Some(root.into()),
        Some(params),
        Default::default(),
    )
}

fn change(path: &str, body: Value) -> Request {
    let mut req = request(
        if path == SETTINGS_BASELINE {
            Method::POST
        } else {
            Method::PATCH
        },
        path,
    );
    req.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/json"),
    );
    *req.body_mut() = Body::from(body.to_string());
    req
}

fn save(data: &Value) -> Request {
    change(
        SETTINGS_BASELINE,
        json!({"expected_revision":data["revision"]}),
    )
}

fn audit() -> Request {
    request(Method::GET, SETTINGS_AUDIT)
}

fn history(query: &str) -> Request {
    request(Method::GET, &format!("{SETTINGS_HISTORY}{query}"))
}

#[tokio::test]
async fn compare_actual_differences_and_keep_history_after_reverting() {
    let root = std::env::temp_dir().join(format!("cw-audit-{}", getrandom::u64().unwrap()));
    let dir = root.join("d");
    fs::create_dir_all(&dir).unwrap();
    fs::write(dir.join(KEY), "37").unwrap();
    let app = host(&root, true);
    let unknown = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(unknown["comparison"], "unavailable");
    assert_eq!(unknown["can_save"], false);
    fs::write(dir.join("CarName"), "KIA EXAMPLE").unwrap();
    let first = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(first["comparison"], "missing");
    assert_eq!(first["count"], 1);
    assert_eq!(first["fingerprint"], "17b03108");
    assert!(!root.join("state").exists());
    let reference = send(&app, save(&first), StatusCode::OK).await;
    assert_eq!(reference["comparison"], "same");
    send(&app, save(&first), StatusCode::CONFLICT).await;
    let initial = send(&app, request(Method::GET, SETTINGS), StatusCode::OK).await;
    let patch = change(
        SETTING_VALUE,
        json!({"name":KEY,"value":42,"expected_version":initial["versions"][KEY]}),
    );
    send(&app, patch, StatusCode::OK).await;
    send(&app, save(&reference), StatusCode::CONFLICT).await;
    let changed = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(changed["comparison"], "different");
    assert_eq!(changed["differences"][0]["prev"], 37);
    assert_eq!(changed["differences"][0]["next"], 42);
    let recorded = send(&app, history(""), StatusCode::OK).await;
    assert_eq!(recorded["changes"][0]["source"], "web_ui");
    fs::write(dir.join(KEY), "37").unwrap();
    let restored = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(restored["comparison"], "same");
    assert_eq!(restored["differences"], json!([]));
    let all = send(&app, history(""), StatusCode::OK).await;
    assert_eq!(all["total"], 2);
    assert_eq!(all["changes"][0]["source"], "device");
    assert_eq!(all["sources"], json!(["device", "web_ui"]));
    assert_eq!(
        all["check"],
        json!({"checked":2,"broken_at":null,"reason":null})
    );
    assert_eq!(all["recorded"], true);
    assert_eq!(
        send(&host(&root, false), history(""), StatusCode::OK).await,
        all
    );
    let one = history(&format!("?name={KEY}&source=web_ui&limit=1"));
    let one = send(&app, one, StatusCode::OK).await;
    assert_eq!(one["changes"], json!([all["changes"][1]]));
    for query in [
        "?limit=0",
        "?limit=501",
        "?limit=1&limit=2",
        "?source=invented",
        "?name=",
        "?name=a%20b",
        "?path=x",
        "?name",
    ] {
        send(&app, history(query), StatusCode::BAD_REQUEST).await;
    }
    fs::write(dir.join("SoundVolumeAdjust"), "20").unwrap();
    let expanded = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(expanded["comparison"], "incompatible");
    assert_eq!(expanded["differences"], json!([]));
    fs::remove_file(dir.join("SoundVolumeAdjust")).unwrap();
    fs::write(dir.join("CarName"), "KIA OTHER").unwrap();
    let switched = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(switched["comparison"], "incompatible");
    let other = send(&app, history(""), StatusCode::OK).await;
    assert_eq!(other["changes"], json!([]));
    assert_eq!(other["check"]["checked"], 2);
    send(&app, save(&restored), StatusCode::CONFLICT).await;
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn preserve_hidden_favorites_legacy_data_and_corrupt_files() {
    let root = std::env::temp_dir().join(format!("cw-s03-{}", getrandom::u64().unwrap()));
    let dir = root.join("d");
    let state = root.join("state");
    fs::create_dir_all(&dir).unwrap();
    fs::create_dir(&state).unwrap();
    fs::write(dir.join(KEY), "37").unwrap();
    fs::write(dir.join("CarName"), "KIA EXAMPLE").unwrap();
    let base = state.join("fingerprint_baseline.json");
    let legacy = r#"{"fingerprint":"abc12345","ts":123,"note":"old"}"#;
    fs::write(&base, legacy).unwrap();
    let readonly = host(&root, false);
    let app = host(&root, true);
    let old = send(&readonly, audit(), StatusCode::OK).await;
    assert_eq!(old["comparison"], "incompatible");
    assert_eq!(old["can_save"], false);
    send(&readonly, save(&old), StatusCode::SERVICE_UNAVAILABLE).await;
    assert_eq!(fs::read_to_string(&base).unwrap(), legacy);
    send(&app, save(&old), StatusCode::OK).await;
    assert!(fs::read_to_string(&base).unwrap().contains("old"));
    let f = state.join("setting_favorites.json");
    fs::write(&f, r#"{"favorites":["LongTuningKf","Future"]}"#).unwrap();
    let star =
        |name: &str, on: bool| change(SETTINGS_FAVORITES, json!({"name":name,"favorite":on}));
    send(&app, star("LongTuningKf", true), StatusCode::BAD_REQUEST).await;
    send(&readonly, star(KEY, true), StatusCode::SERVICE_UNAVAILABLE).await;
    let saved = send(&app, star(KEY, true), StatusCode::OK).await;
    assert_eq!(saved["favorites"], json!([KEY]));
    let after = send(
        &host(&root, true),
        request(Method::GET, SETTINGS),
        StatusCode::OK,
    )
    .await;
    assert_eq!(after["favorites"], saved["favorites"]);
    assert_eq!(after["can_customize"], true);
    assert_eq!(
        send(&app, star(KEY, false), StatusCode::OK).await["favorites"],
        json!([])
    );
    assert!(fs::read_to_string(&f).unwrap().contains("LongTuningKf"));
    fs::write(&base, "broken").unwrap();
    fs::write(&f, "broken").unwrap();
    fs::write(state.join("param_changes.jsonl"), "broken").unwrap();
    let damaged = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(damaged["comparison"], "unavailable");
    let broken = send(&app, history(""), StatusCode::OK).await;
    assert_eq!(
        broken["check"],
        json!({"checked":0,"broken_at":1,"reason":"unreadable"})
    );
    send(&app, save(&damaged), StatusCode::SERVICE_UNAVAILABLE).await;
    send(&app, star(KEY, true), StatusCode::SERVICE_UNAVAILABLE).await;
    assert_eq!(fs::read_to_string(base).unwrap(), "broken");
    assert_eq!(fs::read_to_string(f).unwrap(), "broken");
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn undo_is_a_recorded_versioned_write_and_a_damaged_log_recovers_once() {
    let root = std::env::temp_dir().join(format!("cw-undo-{}", getrandom::u64().unwrap()));
    let dir = root.join("d");
    let state = root.join("state");
    fs::create_dir_all(&dir).unwrap();
    fs::create_dir(&state).unwrap();
    fs::write(dir.join(KEY), "37").unwrap();
    fs::write(dir.join("CarName"), "KIA EXAMPLE").unwrap();
    let log = state.join("param_changes.jsonl");
    fs::write(&log, "broken").unwrap();
    let app = host(&root, true);
    let first = send(&app, request(Method::GET, SETTINGS), StatusCode::OK).await;
    assert!(first.get("history_restarted").is_none());
    assert_eq!(fs::read_to_string(&log).unwrap(), "broken");
    let edit = |value: i64, version: &Value, source: Value| {
        let mut body = json!({"name":KEY,"value":value,"expected_version":version});
        if !source.is_null() {
            body["source"] = source;
        }
        change(SETTING_VALUE, body)
    };
    let version = &first["versions"][KEY];
    let saved = send(&app, edit(42, version, Value::Null), StatusCode::OK).await;
    assert_eq!(saved["history_failed"], false);
    let kept = state.join("param_changes.damaged-1.jsonl");
    assert_eq!(fs::read_to_string(&kept).unwrap(), "broken");
    let after = send(&app, request(Method::GET, SETTINGS), StatusCode::OK).await;
    assert!(after["history_restarted"].as_u64().unwrap() > 1_700_000_000);
    // The version shown before the edit cannot undo it.
    send(&app, edit(37, version, json!("undo")), StatusCode::CONFLICT).await;
    let bad = edit(37, &saved["version"], json!("device"));
    send(&app, bad, StatusCode::BAD_REQUEST).await;
    let undone = edit(37, &saved["version"], json!("undo"));
    let undone = send(&app, undone, StatusCode::OK).await;
    assert_eq!(undone["value"], 37);
    let recorded = send(&app, history("?limit=2"), StatusCode::OK).await;
    assert_eq!(recorded["changes"][0]["source"], "undo");
    assert_eq!(recorded["changes"][0]["prev"], 42);
    assert_eq!(recorded["changes"][1]["source"], "web_ui");
    assert_eq!(recorded["restarts"].as_array().unwrap().len(), 1);
    assert_eq!(recorded["restarts"][0]["check"]["broken_at"], 1);
    assert_eq!(recorded["check"]["reason"], Value::Null);
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn settings_are_compressed_for_browsers_that_accept_it() {
    use std::io::Read;
    let root = std::env::temp_dir().join(format!("cw-gzip-{}", getrandom::u64().unwrap()));
    fs::create_dir_all(root.join("d")).unwrap();
    fs::write(root.join("d").join(KEY), "37").unwrap();
    let app = host(&root, false);
    let plain = send(&app, request(Method::GET, SETTINGS), StatusCode::OK).await;
    for (accept, coded) in [("gzip, deflate", true), ("gzip;q=0", false), ("br", false)] {
        let mut req = request(Method::GET, SETTINGS);
        req.headers_mut()
            .insert(header::ACCEPT_ENCODING, HeaderValue::from_static(accept));
        let response = app.clone().oneshot(req).await.unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        let headers = response.headers();
        assert_eq!(headers[header::CONTENT_TYPE], "application/json");
        assert_eq!(headers[header::VARY], "accept-encoding");
        assert_eq!(headers[header::CACHE_CONTROL], "no-store");
        assert_eq!(headers.contains_key(header::CONTENT_ENCODING), coded);
        let body = to_bytes(response.into_body(), 1024 * 1024).await.unwrap();
        let mut text = Vec::new();
        if coded {
            let mut decoder = flate2::read::GzDecoder::new(&body[..]);
            decoder.read_to_end(&mut text).unwrap();
            assert!(body.len() * 2 < text.len());
        } else {
            text = body.to_vec();
        }
        assert_eq!(serde_json::from_slice::<Value>(&text).unwrap(), plain);
    }
    fs::remove_dir_all(root).unwrap();
}
