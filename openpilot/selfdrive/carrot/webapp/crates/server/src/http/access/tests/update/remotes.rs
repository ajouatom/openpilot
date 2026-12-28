use super::*;
use crate::http::UPDATE_REMOTES;
use rustix::fs::{FlockOperation, flock};

const URL: &str = "https://git.example.invalid/team/repo.git";

fn save(list: &Value, name: &str, url: &str) -> Request {
    json_request(
        Method::POST,
        UPDATE_REMOTES,
        &json!({"name":name, "url":url, "expected":list["revision"]}),
    )
}

async fn list(f: &Fixture) -> Value {
    send(&f.app, request(Method::GET, UPDATE_REMOTES), StatusCode::OK).await
}

#[tokio::test]
async fn add_and_replace_remotes_only_changes_local_configuration() {
    let f = Fixture::writable();
    let before = list(&f).await;
    assert_eq!(before["remotes"], json!([{"name":"mirror","url":null}]));
    assert!(!before.to_string().contains("private remote"));
    let refs = git(&f.repo, &["show-ref", "--head"]);
    let index = fs::read(f.repo.join(".git/index")).unwrap();
    let added = send(&f.app, save(&before, "origin", URL), StatusCode::OK).await;
    assert_eq!(added, list(&f).await);
    assert_eq!(added["remotes"][1], json!({"name":"origin","url":URL}));
    assert_eq!(
        git(&f.repo, &["config", "remote.origin.fetch"]),
        "+refs/heads/*:refs/remotes/origin/*"
    );
    assert_eq!(
        git(&f.repo, &["config", "remote.origin.carrotRequireCheck"]),
        "true"
    );
    let ssh = "git@git.example.invalid:team/fork.git";
    let changed = send(&f.app, save(&added, "origin", ssh), StatusCode::OK).await;
    assert_eq!(changed["remotes"][1]["url"], ssh);
    assert_eq!(git(&f.repo, &["remote", "get-url", "origin"]), ssh);
    assert_ne!(changed["revision"], added["revision"]);

    // Check the local fixture only, then replace the tracked remote. No
    // comparison against the old transport should survive this save.
    commit(&f.remote, "1.1", "next");
    assert_eq!(f.check().await["state"], "available");
    let saved = send(&f.app, save(&changed, "mirror", URL), StatusCode::OK).await;
    assert_eq!(saved, list(&f).await);
    assert_eq!(saved["remotes"][0]["url"], URL);
    let local = f.local().await;
    assert!(local["checked_at"].is_null());
    assert_eq!(local["upstream"], "mirror/release/main");
    assert_eq!(local["state"], "incomplete");
    assert!(local["target"].is_null());
    assert_eq!(git(&f.repo, &["show-ref", "--head"]), refs);
    assert_eq!(fs::read(f.repo.join(".git/index")).unwrap(), index);
    assert!(!f.repo.join(".git/FETCH_HEAD").exists());
}

#[tokio::test]
async fn fetch_rewrites_are_hidden_and_rejected_before_saving() {
    let f = Fixture::writable();
    let before = list(&f).await;
    let prefix = "https://git.example.invalid/";
    let rule = "url.file:///private/mirror/.insteadOf";
    git(&f.repo, &["config", rule, prefix]);
    let guarded = list(&f).await;
    assert_ne!(before["revision"], guarded["revision"]);
    send(&f.app, save(&before, "origin", URL), StatusCode::CONFLICT).await;
    let config = f.repo.join(".git/config");
    let original = fs::read(&config).unwrap();
    send(
        &f.app,
        save(&guarded, "origin", URL),
        StatusCode::BAD_REQUEST,
    )
    .await;
    assert_eq!(fs::read(&config).unwrap(), original);

    git(&f.repo, &["remote", "add", "origin", URL]);
    let masked = list(&f).await;
    assert_eq!(masked["remotes"][1], json!({"name":"origin", "url":null}));
    assert!(!masked.to_string().contains("private"));
    git(&f.repo, &["config", "--unset", rule]);
    git(
        &f.repo,
        &["config", "url.file:///private/push/.pushInsteadOf", prefix],
    );
    let visible = list(&f).await;
    assert_eq!(visible["remotes"][1]["url"], URL);
    let saved = send(&f.app, save(&visible, "fork", URL), StatusCode::OK).await;
    assert_eq!(saved["remotes"][0]["url"], URL);
    assert!(!saved.to_string().contains("private"));
}

#[tokio::test]
async fn changing_a_url_repairs_only_a_single_standard_branch_mapping() {
    let f = Fixture::writable();
    let narrow = "+refs/heads/old:refs/remotes/origin/old";
    let key = "remote.origin.fetch";
    git(&f.repo, &["remote", "add", "origin", URL]);
    git(&f.repo, &["config", key, narrow]);
    let original = list(&f).await;
    let unchanged = send(&f.app, save(&original, "origin", URL), StatusCode::OK).await;
    assert_eq!(original, unchanged);
    assert_eq!(git(&f.repo, &["config", key]), narrow);
    let other = "ssh://git@host/repo";
    send(&f.app, save(&original, "origin", other), StatusCode::OK).await;
    assert_eq!(
        git(&f.repo, &["config", key]),
        "+refs/heads/*:refs/remotes/origin/*"
    );
    assert_eq!(
        git(&f.repo, &["config", "remote.origin.carrotRequireCheck"]),
        "true"
    );
    let custom = "+refs/heads/other:refs/remotes/origin/custom";
    git(&f.repo, &["config", key, custom]);
    send(&f.app, save(&list(&f).await, "origin", URL), StatusCode::OK).await;
    assert_eq!(git(&f.repo, &["config", key]), custom);
    git(&f.repo, &["config", "--add", key, narrow]);
    send(
        &f.app,
        save(&list(&f).await, "origin", other),
        StatusCode::OK,
    )
    .await;
    assert_eq!(
        git(&f.repo, &["config", "--get-all", key]),
        format!("{custom}\n{narrow}")
    );
}

#[tokio::test]
async fn stale_and_concurrent_edits_respect_both_repository_locks() {
    let f = Fixture::writable();
    let before = list(&f).await;
    let edit = || save(&before, "origin", URL);
    let lock = fs::File::create(f.root.join("git.lock")).unwrap();
    flock(&lock, FlockOperation::LockExclusive).unwrap();
    send(&f.app, edit(), StatusCode::CONFLICT).await;
    drop(lock);
    let config_lock = f.repo.join(".git/config.lock");
    fs::write(&config_lock, "another writer").unwrap();
    let writer = f.running_git();
    send(&f.app, edit(), StatusCode::CONFLICT).await;
    assert_eq!(fs::read_to_string(&config_lock).unwrap(), "another writer");
    drop(writer);
    assert_eq!(list(&f).await, before);

    let post = |name| f.app.clone().oneshot(save(&before, name, URL));
    let (a, b) = tokio::join!(post("origin"), post("fork"));
    let mut statuses = [a.unwrap().status(), b.unwrap().status()];
    statuses.sort();
    assert_eq!(statuses, [StatusCode::OK, StatusCode::CONFLICT]);
    assert_eq!(list(&f).await["remotes"].as_array().unwrap().len(), 2);
    send(&f.app, edit(), StatusCode::CONFLICT).await;
    assert!(!config_lock.exists());
}

#[tokio::test]
async fn remote_edits_reject_private_or_invalid_input_and_require_write_access() {
    let f = Fixture::writable();
    let secret = "https://private:secret@git.example.invalid/team/project";
    git(&f.repo, &["remote", "add", "origin", secret]);
    git(&f.repo, &["remote", "set-url", "--push", "origin", secret]);
    let before = list(&f).await;
    assert!(before["remotes"][1]["url"].is_null());
    assert!(!before.to_string().contains("secret"));
    let config = fs::read(f.repo.join(".git/config")).unwrap();
    for (name, url) in [
        ("--mirror", URL),
        ("bad..name", URL),
        ("a\nb", URL),
        ("", URL),
        ("origin", secret),
        ("origin", "file:///tmp/repo"),
        ("origin", "ext::echo"),
        ("origin", "https://host/repo?token=secret"),
        ("origin", "ssh://-option/repo"),
        ("origin", "https://host/repo\nother"),
        ("origin", "https:///repo"),
    ] {
        let error = send(&f.app, save(&before, name, url), StatusCode::BAD_REQUEST).await;
        assert!(!error.to_string().contains("secret"));
    }
    let mut foreign = save(&before, "origin", URL);
    foreign
        .headers_mut()
        .insert(header::ORIGIN, HeaderValue::from_static(OTHER));
    send(&f.app, foreign, StatusCode::FORBIDDEN).await;
    let read_only = Fixture::router(&f.root, &f.repo, false, JobStore::memory());
    let caps = send(
        &read_only,
        request(Method::GET, CAPABILITIES),
        StatusCode::OK,
    )
    .await;
    let features = caps["supported_features"].as_array().unwrap();
    assert!(features.contains(&json!("update_remotes")));
    assert!(!features.contains(&json!("save_update_remote")));
    send(
        &read_only,
        save(&before, "origin", URL),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    assert_eq!(fs::read(f.repo.join(".git/config")).unwrap(), config);
    let saved = send(&f.app, save(&before, "origin", URL), StatusCode::OK).await;
    assert_eq!(saved["remotes"][1]["url"], URL);
    assert!(!saved.to_string().contains("secret"));
    assert_eq!(git(&f.repo, &["config", "remote.origin.pushurl"]), secret);
    git(&f.repo, &["config", "--add", "remote.origin.url", secret]);
    let multiple = list(&f).await;
    assert!(!multiple.to_string().contains("secret"));
    let urls = git(&f.repo, &["config", "--get-all", "remote.origin.url"]);
    send(
        &f.app,
        save(&multiple, "origin", "ssh://git@host/repo"),
        StatusCode::CONFLICT,
    )
    .await;
    assert_eq!(
        git(&f.repo, &["config", "--get-all", "remote.origin.url"]),
        urls
    );
}
