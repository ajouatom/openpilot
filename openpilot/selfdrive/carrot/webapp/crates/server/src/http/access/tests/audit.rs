use super::*;
use crate::{
    http::{
        SETTING_VALUE, SETTINGS, SETTINGS_AUDIT, SETTINGS_BASELINE, SETTINGS_FAVORITES,
        SettingsRoot, router_with_services,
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
    assert_eq!(changed["history"][0]["source"], "web_ui");
    fs::write(dir.join(KEY), "37").unwrap();
    let restored = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(restored["comparison"], "same");
    assert_eq!(restored["differences"], json!([]));
    assert_eq!(restored["history"].as_array().unwrap().len(), 2);
    assert_eq!(restored["history"][0]["source"], "device");
    assert_eq!(
        send(&host(&root, false), audit(), StatusCode::OK).await["history"],
        restored["history"]
    );
    fs::write(dir.join("SoundVolumeAdjust"), "20").unwrap();
    let expanded = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(expanded["comparison"], "incompatible");
    assert_eq!(expanded["differences"], json!([]));
    fs::remove_file(dir.join("SoundVolumeAdjust")).unwrap();
    fs::write(dir.join("CarName"), "KIA OTHER").unwrap();
    let switched = send(&app, audit(), StatusCode::OK).await;
    assert_eq!(switched["comparison"], "incompatible");
    assert_eq!(switched["history"], json!([]));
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
    assert_eq!(damaged["history_available"], false);
    send(&app, save(&damaged), StatusCode::SERVICE_UNAVAILABLE).await;
    send(&app, star(KEY, true), StatusCode::SERVICE_UNAVAILABLE).await;
    assert_eq!(fs::read_to_string(base).unwrap(), "broken");
    assert_eq!(fs::read_to_string(f).unwrap(), "broken");
    fs::remove_dir_all(root).unwrap();
}
