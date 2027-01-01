use super::*;
use crate::{
    http::{PROFILE_APPLY, PROFILE_DETAIL, PROFILES, SETTINGS, SettingsRoot, router_with_services},
    jobs::JobStore,
};
use carrot_platform::BRIGHTNESS_KEY as LIGHT;
use serde_json::json;
use std::{
    fs,
    path::{Path, PathBuf},
};

const VOLUME: &str = "SoundVolumeAdjust";
const LEGACY: &str = "0123456789abcdef0123456789abcdef";

fn fixture() -> PathBuf {
    let root = std::env::temp_dir().join(format!("cw-profiles-{}", getrandom::u64().unwrap()));
    let dir = root.join("d");
    fs::create_dir_all(&dir).unwrap();
    for (key, value) in [
        ("IsOffroad", "1"),
        ("IsOnroad", "0"),
        ("CarName", "KIA EXAMPLE"),
        (LIGHT, "37"),
        (VOLUME, "20"),
        ("NNFF", "0"),
        ("LongTuningKf", "100"),
        ("ModelVSignalDecel", "0"),
    ] {
        fs::write(dir.join(key), value).unwrap();
    }
    root
}

fn host(root: &Path, params: SettingsRoot) -> Router {
    router_with_services(
        access(),
        JobStore::memory(),
        Some(root.into()),
        Some(params),
        Default::default(),
    )
}

fn trial(root: &Path) -> SettingsRoot {
    SettingsRoot::read_only(root.into(), "d".into())
        .with_brightness()
        .with_history()
        .with_profiles()
}

async fn index(app: &Router) -> Value {
    send(app, request(Method::GET, PROFILES), StatusCode::OK).await
}

/// The name beside the settings title comes with the values it describes.
async fn current(app: &Router) -> Value {
    send(app, request(Method::GET, SETTINGS), StatusCode::OK).await["profile"].clone()
}

async fn preview(app: &Router, id: &str) -> Value {
    let path = PROFILE_DETAIL.replace("{id}", id);
    send(app, request(Method::GET, &path), StatusCode::OK).await
}

fn post(path: &str, base: &Value, mut body: Value) -> Request {
    body["expected_revision"] = base["revision"].clone();
    let mut req = request(Method::POST, path);
    req.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/json"),
    );
    *req.body_mut() = Body::from(body.to_string());
    req
}

fn apply(detail: &Value, keys: &[&str]) -> Request {
    post(
        PROFILE_APPLY,
        detail,
        json!({"id":detail["id"],"keys":keys}),
    )
}

#[tokio::test]
async fn edit_only_changes_the_profile_until_selected_values_are_applied() {
    let root = fixture();
    let app = host(&root, trial(&root));
    let first = index(&app).await;
    assert_eq!(first["can_manage"], true);
    assert_eq!(first["profiles"][0]["id"], "__default");
    assert_eq!(first["profiles"][0]["active"], true);
    assert_eq!(
        current(&app).await,
        json!({"id":"__default","name":"","matches":false})
    );
    let delete_default = post(
        PROFILES,
        &first,
        json!({"action":"delete","id":"__default"}),
    );
    send(&app, delete_default, StatusCode::BAD_REQUEST).await;
    let create = || post(PROFILES, &first, json!({"action":"create","name":"Day"}));
    let saved = send(&app, create(), StatusCode::OK).await;
    assert!(saved["profiles"][1].get("git").is_none());
    send(&app, create(), StatusCode::CONFLICT).await;
    let id = saved["profiles"][1]["id"].as_str().unwrap();
    assert_eq!(saved["profiles"][0]["active"], false);
    assert_eq!(saved["profiles"][1]["active"], true);
    assert_eq!(
        current(&app).await,
        json!({"id":id,"name":"Day","matches":true})
    );
    let original = preview(&app, id).await;
    assert_eq!(original["values"], json!({(LIGHT):37,(VOLUME):20}));
    let edit = |values: Value| {
        post(
            PROFILES,
            &saved,
            json!({"action":"edit","id":id,"values":values}),
        )
    };
    for invalid in [
        json!({"NNFF":1}),
        json!({(LIGHT):101}),
        json!({"LongTuningKf":90}),
    ] {
        send(&app, edit(invalid), StatusCode::BAD_REQUEST).await;
    }
    let dimmed = send(&app, edit(json!({(LIGHT):42})), StatusCode::OK).await;
    let volume = post(
        PROFILES,
        &dimmed,
        json!({"action":"edit","id":id,"values":{(VOLUME):30}}),
    );
    send(&app, volume, StatusCode::OK).await;
    let changed = preview(&app, id).await;
    assert_eq!(changed["current"][LIGHT], 37);
    assert_eq!(changed["current"][VOLUME], 20);
    assert_eq!(changed["values"], json!({(LIGHT):42,(VOLUME):30}));
    for keys in [&[][..], &[LIGHT, LIGHT], &[LIGHT, "NNFF"]] {
        send(&app, apply(&changed, keys), StatusCode::BAD_REQUEST).await;
    }
    let result = send(&app, apply(&changed, &[LIGHT]), StatusCode::OK).await;
    assert_eq!(
        result,
        json!({"applied":[LIGHT],"failed":[],"incomplete":false})
    );
    send(&app, apply(&changed, &[VOLUME]), StatusCode::CONFLICT).await;
    let after = preview(&app, id).await;
    assert_eq!(after["current"][LIGHT], 42);
    assert_eq!(after["current"][VOLUME], 20);
    send(&app, apply(&after, &[LIGHT]), StatusCode::BAD_REQUEST).await;
    assert_eq!(current(&app).await["matches"], false);
    let replace = post(PROFILES, &after, json!({"action":"overwrite","id":id}));
    let updated = send(&app, replace, StatusCode::OK).await;
    assert_eq!(preview(&app, id).await["values"][VOLUME], 20);
    let delete = post(PROFILES, &updated, json!({"action":"delete","id":id}));
    let empty = send(&app, delete, StatusCode::OK).await;
    assert_eq!(current(&app).await["id"], "__default");
    assert_eq!(empty["profiles"].as_array().unwrap().len(), 1);
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn creation_captures_the_public_git_snapshot_only_once() {
    let root = fixture();
    let commit = "0123456789abcdef0123456789abcdef01234567";
    fs::write(root.join("d/GitBranch"), "feature/야간").unwrap();
    fs::write(root.join("d/GitCommit"), commit).unwrap();
    fs::write(
        root.join("d/GitRemote"),
        "https://user:private@github.com/demo/project.git?token=private",
    )
    .unwrap();
    let app = host(&root, trial(&root));
    let first = index(&app).await;
    let create = post(PROFILES, &first, json!({"action":"create","name":"Day"}));
    let saved = send(&app, create, StatusCode::OK).await;
    let git = json!({"branch":"feature/야간","commit":commit,"repository":"https://github.com/demo/project"});
    assert!(saved["profiles"][0].get("git").is_none());
    assert_eq!(saved["profiles"][1]["git"], git);
    assert!(!saved.to_string().contains("private"));
    let file = root.join("state/setting_profiles.json");
    let raw = fs::read_to_string(&file).unwrap();
    assert!(!raw.contains("private"));
    let stored: Value = serde_json::from_str(&raw).unwrap();
    let meta = &stored["profiles"][0]["meta"];
    assert_eq!(meta["branch"], "feature/야간");
    assert_eq!(meta["commit"], commit);
    assert_eq!(meta["commit_short"], "0123456");
    assert_eq!(meta["remote"], "https://github.com/demo/project");
    assert_eq!(
        meta["commit_url"],
        format!("https://github.com/demo/project/commit/{commit}")
    );

    fs::write(root.join("d/GitBranch"), "other").unwrap();
    fs::write(root.join("d/GitCommit"), "not-a-commit").unwrap();
    fs::write(
        root.join("d/GitRemote"),
        "https://github.com@example.invalid/demo/project",
    )
    .unwrap();
    let reopened = host(&root, trial(&root));
    let after = index(&reopened).await;
    assert_eq!(after["profiles"][1]["git"], git);
    let id = &after["profiles"][1]["id"];
    let overwrite = post(PROFILES, &after, json!({"action":"overwrite","id":id}));
    let replaced = send(&reopened, overwrite, StatusCode::OK).await;
    assert_eq!(replaced["profiles"][1]["git"], git);
    let create = post(
        PROFILES,
        &replaced,
        json!({"action":"create","name":"Local"}),
    );
    let local = send(&reopened, create, StatusCode::OK).await;
    assert_eq!(local["profiles"][2]["git"], json!({"branch":"other"}));
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn default_application_requires_a_profile_trial_and_current_vehicle() {
    let root = fixture();
    for params in [
        SettingsRoot::read_only(root.clone(), "d".into()),
        SettingsRoot::read_only(root.clone(), "d".into())
            .with_brightness()
            .with_history(),
    ] {
        let app = host(&root, params);
        let data = index(&app).await;
        assert_eq!(data["can_manage"], false);
        let create = post(PROFILES, &data, json!({"action":"create","name":"Day"}));
        send(&app, create, StatusCode::SERVICE_UNAVAILABLE).await;
        let default = preview(&app, "__default").await;
        send(
            &app,
            apply(&default, &[LIGHT]),
            StatusCode::SERVICE_UNAVAILABLE,
        )
        .await;
    }
    let app = host(&root, trial(&root));
    let default = preview(&app, "__default").await;
    fs::write(root.join("d/CarName"), "KIA OTHER").unwrap();
    send(&app, apply(&default, &[LIGHT]), StatusCode::CONFLICT).await;
    let fresh = preview(&app, "__default").await;
    send(&app, apply(&fresh, &[LIGHT]), StatusCode::OK).await;
    assert_eq!(fs::read(root.join("d").join(LIGHT)).unwrap(), b"100");
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn the_default_profile_follows_the_rules_of_the_reset() {
    let root = fixture();
    let param = |name: &str| root.join("d").join(name);
    for (key, value) in [("UseWideCamera", "0"), ("HardwareC3xLite", "1")] {
        fs::write(param(key), value).unwrap();
    }
    let app = host(&root, trial(&root));
    let create = json!({"action":"create","name":"Day"});
    let saved = send(
        &app,
        post(PROFILES, &index(&app).await, create),
        StatusCode::OK,
    )
    .await;
    let id = saved["profiles"][1]["id"].as_str().unwrap();
    // A camera or a buzzer the driver set up for this device stays.
    let default = preview(&app, "__default").await;
    assert_eq!(default["values"][LIGHT], 100);
    for key in ["UseWideCamera", "HardwareC3xLite"] {
        assert!(default["values"].get(key).is_none(), "{key}");
    }
    fs::write(param("IsOnroad"), "1").unwrap();
    send(&app, apply(&default, &[LIGHT]), StatusCode::CONFLICT).await;
    assert_eq!(fs::read(param(LIGHT)).unwrap(), b"37");
    // The driver's own profiles are still for the road.
    fs::write(param(LIGHT), "50").unwrap();
    let day = preview(&app, id).await;
    send(&app, apply(&day, &[LIGHT]), StatusCode::OK).await;
    assert_eq!(fs::read(param(LIGHT)).unwrap(), b"37");
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn a_damaged_history_is_set_aside_and_the_profile_write_is_recorded() {
    let root = fixture();
    let app = host(&root, trial(&root));
    let history = root.join("state/param_changes.jsonl");
    fs::create_dir_all(history.parent().unwrap()).unwrap();
    fs::write(&history, "broken").unwrap();
    let detail = preview(&app, "__default").await;
    let result = send(&app, apply(&detail, &[LIGHT]), StatusCode::OK).await;
    assert_ne!(result["history_failed"], true);
    assert_eq!(result["applied"], json!([LIGHT]));
    assert_eq!(result["incomplete"], false);
    assert_eq!(fs::read(root.join("d").join(LIGHT)).unwrap(), b"100");
    let kept = history.with_file_name("param_changes.damaged-1.jsonl");
    assert_eq!(fs::read(kept).unwrap(), b"broken");
    let log = fs::read_to_string(history).unwrap();
    let last: serde_json::Value = serde_json::from_str(log.lines().last().unwrap()).unwrap();
    assert_eq!(
        (&last["name"], &last["source"]),
        (&json!(LIGHT), &json!("profile"))
    );
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn reopen_legacy_profile_and_apply_selected_values() {
    let root = fixture();
    fs::create_dir(root.join("state")).unwrap();
    let file = root.join("state/setting_profiles.json");
    let legacy = json!({"extra":true,"profiles":[{
        "id":LEGACY,"name":"Old","created_at":"2026-07-20T00:00:00+00:00",
        "meta":{"branch":"old","commit":"abc1234","commit_url":"https://github.com/demo/legacy/commit/abc1234"},
        "values":{(LIGHT):42,(VOLUME):30,"NNFF":1,"LongTuningKf":90,"ModelVSignalDecel":1}
    }]});
    fs::write(&file, legacy.to_string()).unwrap();
    let app = host(&root, trial(&root));
    assert_eq!(
        index(&app).await["profiles"][1]["git"],
        json!({"branch":"old","commit":"abc1234","repository":"https://github.com/demo/legacy"})
    );
    let old = preview(&app, LEGACY).await;
    assert_eq!(old["values"], json!({(LIGHT):42,(VOLUME):30}));
    let rename = post(
        PROFILES,
        &old,
        json!({"action":"rename","id":LEGACY,"name":"Night"}),
    );
    send(&app, rename, StatusCode::OK).await;
    let saved: Value = serde_json::from_slice(&fs::read(file).unwrap()).unwrap();
    assert_eq!(saved["extra"], true);
    assert_eq!(saved["profiles"][0]["meta"], legacy["profiles"][0]["meta"]);
    assert_eq!(
        saved["profiles"][0]["values"],
        legacy["profiles"][0]["values"]
    );

    let reopened = host(&root, trial(&root));
    let detail = preview(&reopened, LEGACY).await;
    assert_eq!(detail["name"], "Night");
    let both = apply(&detail, &[VOLUME, LIGHT]);
    let result = send(&reopened, both, StatusCode::OK).await;
    assert_eq!(
        result,
        json!({"applied":[VOLUME,LIGHT],"failed":[],"incomplete":false})
    );
    let after = preview(&app, LEGACY).await;
    assert_eq!(after["current"][VOLUME], 30);
    assert_eq!(after["current"][LIGHT], 42);
    assert_ne!(after["revision"], detail["revision"]);
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn large_profile_edits_use_the_profile_request_limit() {
    let root = fixture();
    let app = host(&root, trial(&root));
    let snapshot = send(
        &app,
        request(Method::GET, crate::http::SETTINGS),
        StatusCode::OK,
    )
    .await;
    for (name, item) in snapshot["items"].as_object().unwrap() {
        let value = &item["default"];
        fs::write(
            root.join("d").join(name),
            value
                .as_str()
                .map(str::to_owned)
                .unwrap_or_else(|| value.to_string()),
        )
        .unwrap();
    }
    let first = index(&app).await;
    let saved = send(
        &app,
        post(PROFILES, &first, json!({"action":"create","name":"All"})),
        StatusCode::OK,
    )
    .await;
    let id = saved["profiles"][1]["id"].as_str().unwrap();
    let data = preview(&app, id).await;
    let mut values = data["values"].clone();
    assert!(values.to_string().len() > 4096);
    for excluded in [
        "NNFF",
        "DriverMonitoringEnabled",
        "ModelVSignalDecel",
        "LongTuningKf",
    ] {
        assert!(values.get(excluded).is_none());
    }
    for (name, value) in values.as_object_mut().unwrap() {
        let max = &snapshot["items"][name]["max"];
        if max.is_i64() && value.is_i64() {
            *value = max.clone();
        }
    }
    values["SoundLanguageSetting"] = json!("ko");
    let patch = post(
        PROFILES,
        &data,
        json!({"action":"edit","id":id,"values":values}),
    );
    send(&app, patch, StatusCode::OK).await;
    let edited = preview(&app, id).await;
    assert_eq!(edited["values"]["SoundLanguageSetting"], "ko");
    assert_eq!(
        fs::read(root.join("d/SoundLanguageSetting")).unwrap(),
        b"auto"
    );
    let keys: Vec<_> = edited["values"]
        .as_object()
        .unwrap()
        .keys()
        .filter(|name| edited["current"][*name] != edited["values"][*name])
        .map(String::as_str)
        .collect();
    assert!(keys.len() > 100);
    let result = send(&app, apply(&edited, &keys), StatusCode::OK).await;
    assert_eq!(result["applied"], json!(keys));
    assert_eq!(result["incomplete"], false);
    assert_eq!(preview(&app, id).await["current"], edited["values"]);
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn only_a_complete_apply_changes_the_current_profile() {
    let root = fixture();
    let app = host(&root, trial(&root));
    let first = index(&app).await;
    let create = post(PROFILES, &first, json!({"action":"create","name":"Day"}));
    let saved = send(&app, create, StatusCode::OK).await;
    let id = saved["profiles"][1]["id"].as_str().unwrap();
    let defaults = preview(&app, "__default").await;
    let part = send(&app, apply(&defaults, &[LIGHT]), StatusCode::OK).await;
    assert_eq!(part["applied"], json!([LIGHT]));
    assert_eq!(
        current(&app).await,
        json!({"id":id,"name":"Day","matches":false})
    );
    let rest = preview(&app, "__default").await;
    send(&app, apply(&rest, &[VOLUME]), StatusCode::OK).await;
    assert_eq!(
        current(&app).await,
        json!({"id":"__default","name":"","matches":true})
    );
    let day = preview(&app, id).await;
    send(&app, apply(&day, &[LIGHT, VOLUME]), StatusCode::OK).await;
    let after = index(&app).await;
    assert_eq!(after["profiles"][1]["active"], true);
    assert_eq!(after["profiles"][1]["matches"], true);
    // The same values under another name: nothing to write, only the current profile changes.
    let copy = post(PROFILES, &after, json!({"action":"create","name":"Copy"}));
    let copied = send(&app, copy, StatusCode::OK).await;
    let copy_id = copied["profiles"]
        .as_array()
        .unwrap()
        .iter()
        .find(|row| row["name"] == "Copy")
        .unwrap()["id"]
        .as_str()
        .unwrap();
    assert_eq!(current(&app).await["name"], "Copy");
    let day = preview(&app, id).await;
    let none = send(&app, apply(&day, &[]), StatusCode::OK).await;
    assert_eq!(none, json!({"applied":[],"failed":[],"incomplete":false}));
    assert_eq!(
        current(&app).await,
        json!({"id":id,"name":"Day","matches":true})
    );
    // An empty request never hides a real difference.
    let changed = preview(&app, "__default").await;
    send(&app, apply(&changed, &[]), StatusCode::BAD_REQUEST).await;
    let same = preview(&app, copy_id).await;
    send(&app, apply(&same, &[LIGHT]), StatusCode::BAD_REQUEST).await;
    let store = root.join("state/setting_profiles.json");

    // A setting that came later is not part of the profile, so it cannot be a difference.
    let mut older: Value = serde_json::from_slice(&fs::read(&store).unwrap()).unwrap();
    for row in older["profiles"].as_array_mut().unwrap() {
        row["values"].as_object_mut().unwrap().remove(VOLUME);
    }
    fs::write(&store, older.to_string()).unwrap();
    assert_eq!(current(&app).await["matches"], true);

    fs::write(&store, "broken").unwrap();
    assert_eq!(current(&app).await, Value::Null);
    fs::remove_dir_all(root).unwrap();
}
