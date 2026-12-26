use super::*;
use crate::{
    http::{
        CAPABILITIES, CHECK_UPDATE, COMMIT_HISTORY, HostSources, SettingsRoot, UPDATE_STATUS,
        router_with_sources,
    },
    jobs::JobStore,
};
use serde_json::json;
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
};

mod apply;
mod automatic;
mod broken;
mod reads;
mod remotes;
mod submit;

fn json_request(method: Method, path: &str, body: &Value) -> Request {
    let mut req = request(method, path);
    req.headers_mut().insert(
        header::CONTENT_TYPE,
        HeaderValue::from_static("application/json"),
    );
    *req.body_mut() = Body::from(body.to_string());
    req
}

struct Fixture {
    root: PathBuf,
    remote: PathBuf,
    repo: PathBuf,
    app: Router,
}

fn git(root: &Path, args: &[&str]) -> String {
    let output = Command::new("git")
        .current_dir(root)
        .env_clear()
        .env("PATH", "/usr/bin:/bin")
        .env("GIT_ALLOW_PROTOCOL", "file")
        .env("GIT_CONFIG_NOSYSTEM", "1")
        .env("GIT_CONFIG_GLOBAL", "/dev/null")
        .env("GIT_AUTHOR_DATE", "2026-01-02T00:01:00+09:00")
        .env("GIT_COMMITTER_DATE", "2026-01-02T00:01:00+09:00")
        .args([
            "-c",
            "user.name=Test",
            "-c",
            "user.email=test@example.invalid",
        ])
        .args(args)
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{args:?}: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8(output.stdout).unwrap().trim().into()
}

fn commit(repo: &Path, version: &str, message: &str) {
    let header = "openpilot/common/version.h";
    fs::write(
        repo.join(header),
        format!("#define COMMA_VERSION \"{version}\"\n"),
    )
    .unwrap();
    git(repo, &["add", header]);
    git(repo, &["commit", "-qm", message]);
}

impl Fixture {
    fn new() -> Self {
        Self::checkout(false, false)
    }

    fn writable() -> Self {
        Self::checkout(true, false)
    }

    fn checkout(writable: bool, shallow: bool) -> Self {
        let root = std::env::temp_dir().join(format!("cw-update-{}", getrandom::u64().unwrap()));
        let remote = root.join("private remote");
        let repo = root.join("checkout");
        fs::create_dir_all(remote.join("openpilot/common")).unwrap();
        git(&remote, &["init", "-q", "-b", "release/main"]);
        commit(&remote, "1.0", "시작");
        if shallow {
            commit(&remote, "1.1", "before shallow boundary");
            let url = format!("file://{}", remote.display());
            git(
                &root,
                &["clone", "-qo", "mirror", "--depth=1", &url, "checkout"],
            );
        } else {
            git(
                &root,
                &["clone", "-qo", "mirror", "private remote", "checkout"],
            );
        }
        git(&repo, &["branch", "-m", "device"]);
        let app = Self::router(&root, &repo, writable, JobStore::memory());
        Self {
            root,
            remote,
            repo,
            app,
        }
    }

    fn router(root: &Path, repo: &Path, writable: bool, jobs: JobStore) -> Router {
        router_with_sources(
            access(),
            jobs,
            Some(root.into()),
            SettingsRoot::read_only(root.into(), "d".into()),
            Default::default(),
            HostSources {
                check_remote: true,
                write_update_policy: writable,
                repository: Some(repo.into()),
                repository_lock: writable.then(|| root.join("git.lock")),
                ..Default::default()
            },
        )
    }

    async fn local(&self) -> Value {
        send(
            &self.app,
            request(Method::GET, UPDATE_STATUS),
            StatusCode::OK,
        )
        .await
    }

    async fn check(&self) -> Value {
        send(
            &self.app,
            request(Method::POST, CHECK_UPDATE),
            StatusCode::OK,
        )
        .await
    }

    async fn history(&self, head: &Value) -> Value {
        let body = json!({"head": head, "query": "", "date": "", "offset": 0});
        send(
            &self.app,
            json_request(Method::POST, COMMIT_HISTORY, &body),
            StatusCode::OK,
        )
        .await
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.root).unwrap();
    }
}

const LEGACY_STATUS: &str = "/api/tools/git_status";

#[tokio::test]
async fn android_git_status_only_announces_a_verified_remote_fast_forward() {
    let f = Fixture::new();
    let read = || {
        let mut req = request(Method::GET, LEGACY_STATUS);
        req.headers_mut().remove(header::ORIGIN);
        req.headers_mut().remove("sec-fetch-site");
        send(&f.app, req, StatusCode::OK)
    };
    commit(&f.remote, "1.1", "remote");
    git(&f.repo, &["fetch", "--no-write-fetch-head", "mirror"]);
    assert_eq!(f.local().await["state"], "available");
    let local = read().await;
    assert_eq!(local["available"], false);
    assert_eq!(local["state"], "unavailable");
    assert!(local["checked_at"].is_null());
    assert_eq!(local["auto_update"], json!({}));
    let head = request(Method::HEAD, &format!("{LEGACY_STATUS}?force=1"));
    assert_eq!(
        f.app.clone().oneshot(head).await.unwrap().status(),
        StatusCode::OK
    );
    assert!(f.local().await["checked_at"].is_null());

    commit(&f.remote, "1.2", "another change");
    let refs = git(&f.repo, &["show-ref", "--head"]);
    let index = fs::read(f.repo.join(".git/index")).unwrap();
    let mut refresh = request(Method::GET, &format!("{LEGACY_STATUS}?force=1"));
    refresh.headers_mut().remove(header::ORIGIN);
    let checked = send(&f.app, refresh, StatusCode::OK).await;
    assert_eq!(checked, read().await);
    let report = f.local().await;
    assert!(report.get("ahead_count").is_none());
    assert!(report["checked_at"].as_u64().unwrap() > 0);
    assert_eq!(
        checked,
        json!({
            "ok": true, "available": true, "state": "ok", "behind": 2,
            "ahead": 0, "head": report["head"], "target_head": report["target"],
            "branch": "device", "upstream": "mirror/release/main",
            "remote": "mirror", "remote_branch": "release/main", "error": "",
            "checked_at": report["checked_at"], "auto_update": {},
        })
    );
    assert_eq!(refs, git(&f.repo, &["show-ref", "--head"]));
    assert_eq!(index, fs::read(f.repo.join(".git/index")).unwrap());
    assert!(!f.repo.join(".git/FETCH_HEAD").exists());
    assert!(!f.root.join("state/git.json").exists());

    commit(&f.repo, "2.0", "local");
    assert_eq!(read().await["available"], false);
    assert_eq!(f.check().await["state"], "diverged");
    let split = read().await;
    assert_eq!(split["state"], "diverged");
    assert_eq!(split["available"], false);
    assert_eq!(split["ahead"], 1);
    assert_eq!(split["behind"], 2);
}

#[tokio::test]
async fn legacy_git_refresh_reuses_the_comparison_but_reads_the_latest_safe_event() {
    let f = Fixture::new();
    let read = |query: &str| request(Method::GET, &format!("{LEGACY_STATUS}{query}"));
    let current = f.check().await;
    let file = f.root.join("state/git.json");
    fs::create_dir_all(file.parent().unwrap()).unwrap();
    let event = json!({"status": "reboot_blocked", "event_id": "1541",
        "error_code": "duplicate_reboot_blocked", "target_head": current["head"], "updated_at": 123});
    let mut record = json!({"auto_update": event, "auto_update_history": ["private"]});
    record["auto_update"]["error"] = json!("private remote");
    record["auto_update"]["unknown"] = json!("private data");
    let saved = record.to_string();
    fs::write(&file, &saved).unwrap();
    commit(&f.remote, "1.1", "remote");
    let cached = send(&f.app, read("?force=0&force=1"), StatusCode::OK).await;
    assert_eq!(cached["behind"], 0);
    assert_eq!(cached["state"], "ok");
    assert_eq!(cached["auto_update"], event);
    assert!(!cached.to_string().contains("private"));
    let forced = send(&f.app, read("?force=no&refresh=+YeS%20"), StatusCode::OK).await;
    assert_eq!(forced["behind"], 1);
    assert_eq!(forced["auto_update"], event);
    assert_eq!(fs::read_to_string(&file).unwrap(), saved);
    fs::write(&file, b"malformed").unwrap();
    let latest = send(&f.app, read(""), StatusCode::OK).await;
    assert_eq!(latest["behind"], 1);
    assert_eq!(latest["auto_update"], json!({}));
    fs::rename(&f.remote, f.root.join("offline")).unwrap();
    let offline = send(&f.app, read("?force=true"), StatusCode::OK).await;
    assert_eq!(offline["available"], false);
    assert_eq!(offline["state"], "fetch_error");
    assert_eq!(offline["behind"], 0);
    assert_eq!(fs::read(&file).unwrap(), b"malformed");
}

#[tokio::test]
async fn legacy_git_refresh_respects_host_and_access_restrictions() {
    let f = Fixture::new();
    let guarded = router_with_sources(
        access(),
        JobStore::memory(),
        Some(f.root.clone()),
        SettingsRoot::read_only(f.root.clone(), "d".into()),
        Default::default(),
        HostSources {
            repository: Some(f.repo.clone()),
            ..Default::default()
        },
    );
    let force = || request(Method::GET, &format!("{LEGACY_STATUS}?force=1"));
    send(&guarded, force(), StatusCode::SERVICE_UNAVAILABLE).await;
    let read = send(
        &guarded,
        request(Method::GET, LEGACY_STATUS),
        StatusCode::OK,
    )
    .await;
    assert!(read["checked_at"].is_null());
    let mut foreign = force();
    foreign
        .headers_mut()
        .insert(header::ORIGIN, HeaderValue::from_static(OTHER));
    send(&f.app, foreign, StatusCode::FORBIDDEN).await;
    assert!(f.local().await["checked_at"].is_null());
}

#[tokio::test]
async fn recheck_compares_the_configured_upstream_without_installing_or_updating_refs() {
    let f = Fixture::new();
    let caps = send(&f.app, request(Method::GET, CAPABILITIES), StatusCode::OK).await;
    let features = caps["supported_features"].as_array().unwrap();
    assert!(
        features.contains(&json!("update_status")) && features.contains(&json!("check_update"))
    );
    git(&f.remote, &["config", "uploadpack.allowFilter", "true"]);
    commit(&f.remote, "1.1", "첫 변경");
    git(&f.remote, &["branch", "review"]);
    fs::write(f.repo.join("local"), "preserve").unwrap();
    git(&f.repo, &["add", "local"]);
    fs::write(f.repo.join("local"), "preserve too").unwrap();
    let refs = git(&f.repo, &["show-ref", "--head"]);
    let index = fs::read(f.repo.join(".git/index")).unwrap();
    let local = f.local().await;
    assert_eq!(local["state"], "current");
    assert!(local["checked_at"].is_null());
    assert_eq!(local["branch"], "device");
    assert_eq!(local["upstream"], "mirror/release/main");
    assert_eq!(local["history"], json!([]));
    let page = f.history(&local["head"]).await;
    assert_eq!(page["commits"][0]["message"], "시작");
    assert_eq!(
        page["commits"][0]["committed_at"],
        "2026-01-02T00:01:00+09:00"
    );
    assert_eq!(local["pending_count"], 0);

    let first = f.check().await;
    assert_eq!(first["history"], json!([]));
    assert_eq!(first["state"], "available");
    assert_eq!(first["pending_count"], 1);
    assert_eq!(first["changes"][0]["message"], "첫 변경");
    assert_eq!(first["version"], "1.0");
    assert_eq!(first["target_version"], "1.1");
    assert!(first["checked_at"].as_u64().unwrap() > 0);
    assert!(
        first["branches"]
            .as_array()
            .unwrap()
            .iter()
            .any(|b| b["name"] == "mirror/review")
    );
    assert!(!first.to_string().contains("private remote"));
    assert_eq!(first, f.local().await);
    commit(&f.remote, "1.2", "다음 변경");
    let next = f.check().await;
    assert_eq!(next["pending_count"], 2);
    assert_eq!(next["target"], git(&f.remote, &["rev-parse", "HEAD"]));
    assert_eq!(local["head"], next["head"]);
    assert_eq!(refs, git(&f.repo, &["show-ref", "--head"]));
    assert_eq!(index, fs::read(f.repo.join(".git/index")).unwrap());
    assert_eq!(fs::read(f.repo.join("local")).unwrap(), b"preserve too");
    assert!(!f.repo.join(".git/FETCH_HEAD").exists());
}

#[tokio::test]
async fn shallow_unrelated_tips_are_not_reported_as_a_known_count() {
    let f = Fixture::new();
    commit(&f.repo, "1.1", "local");
    let shallow = format!("{}\n", git(&f.repo, &["rev-parse", "HEAD"]));
    fs::write(f.repo.join(".git/shallow"), &shallow).unwrap();
    let report = f.local().await;
    assert_eq!(report["shallow"], true);
    assert_eq!(report["state"], "diverged");
    assert_eq!(report["local_commits"], 1);
    assert!(report["pending_count"].is_null());
    assert_eq!(
        fs::read_to_string(f.repo.join(".git/shallow")).unwrap(),
        shallow
    );
}

#[tokio::test]
async fn changed_checkout_and_unreachable_remote_do_not_reuse_the_last_comparison() {
    let f = Fixture::new();
    assert_eq!(f.check().await["state"], "current");
    commit(&f.repo, "1.1", "local");
    let ahead = f.local().await;
    assert_eq!(ahead["state"], "ahead");
    assert!(ahead["checked_at"].is_null());
    commit(&f.remote, "1.2", "remote");
    let split = f.check().await;
    assert_eq!(split["state"], "diverged");
    assert_eq!(split["pending_count"], 1);
    fs::rename(&f.remote, f.root.join("offline")).unwrap();
    let offline = f.check().await;
    assert_eq!(offline["state"], "offline");
    assert!(offline["pending_count"].is_null());
    assert_eq!(offline["history"], json!([]));
    let page = f.history(&offline["head"]).await;
    assert_eq!(page["commits"][0]["message"], "local");
    assert!(!offline.to_string().contains("private remote"));
    git(&f.repo, &["branch", "--unset-upstream"]);
    assert_eq!(f.local().await["state"], "no_upstream");
    git(&f.repo, &["switch", "--detach"]);
    assert_eq!(f.local().await["state"], "detached");
    fs::rename(f.repo.join(".git"), f.root.join("before")).unwrap();
    send(
        &f.app,
        request(Method::GET, UPDATE_STATUS),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    send(
        &router(access()),
        request(Method::POST, CHECK_UPDATE),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
}
