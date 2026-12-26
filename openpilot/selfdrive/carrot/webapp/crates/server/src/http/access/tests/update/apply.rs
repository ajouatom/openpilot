use super::*;
use crate::http::{APPLY_UPDATE, UPDATE_POLICY};
use rustix::fs::{FlockOperation, flock};

mod preparation;

pub(super) fn change(report: &Value, action: &str, name: &Value, target: &Value) -> Value {
    json!({
        "action": action, "head": report["head"], "branch": report["branch"],
        "target": target, "name": name, "key": format!("{:016x}", getrandom::u64().unwrap())
    })
}

pub(super) fn install(report: &Value) -> Value {
    change(report, "install", &report["upstream"], &report["target"])
}

pub(super) fn post(body: &Value) -> Request {
    json_request(Method::POST, APPLY_UPDATE, body)
}

impl Fixture {
    pub(super) async fn apply(&self, body: &Value, outcome: &str) -> Value {
        let result = send(&self.app, post(body), StatusCode::OK).await;
        assert_eq!(result["outcome"], outcome, "{result}");
        assert!(!result.to_string().contains("private remote"));
        let head = git(&self.repo, &["rev-parse", "HEAD"]);
        let branch = git(&self.repo, &["branch", "--show-current"]);
        assert_eq!(result["head"], head);
        assert_eq!(
            result["branch"].as_str(),
            (!branch.is_empty()).then_some(branch.as_str())
        );
        if outcome == "applied" {
            assert_eq!(head, body["target"]);
        }
        result
    }
}

#[tokio::test]
async fn install_honors_the_shared_lock_and_replays_the_original_result() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "ready");
    let report = f.check().await;
    let personal = f.repo.join("notes");
    fs::write(&personal, "keep").unwrap();
    let lock = fs::File::create(f.root.join("git.lock")).unwrap();
    flock(&lock, FlockOperation::LockExclusive).unwrap();
    let busy = send(&f.app, post(&install(&report)), StatusCode::OK).await;
    assert_eq!(busy["outcome"], "busy");
    assert_eq!(report["head"], git(&f.repo, &["rev-parse", "HEAD"]));
    drop(lock);

    let body = install(&report);
    let result = f.apply(&body, "applied").await;
    assert_eq!(result["branch"], "device");
    assert!(result["job_id"].is_string());
    assert_eq!(f.apply(&body, "applied").await, result);
    assert_eq!(fs::read(personal).unwrap(), b"keep");
    let current = f.local().await;
    assert_eq!(current["version"], "1.1");
    assert_eq!(current["state"], "current");
    f.apply(&install(&current), "unchanged").await;
    let state: Value =
        serde_json::from_slice(&fs::read(f.root.join("state/git.json")).unwrap()).unwrap();
    assert!(state["git_pull_time"].as_u64().unwrap() > 0);
}

#[tokio::test]
async fn stale_remote_then_moved_head_and_divergence_preserve_local_commits() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "offered");
    let offered = f.check().await;
    commit(&f.remote, "1.2", "changed since check");
    assert_eq!(
        f.apply(&install(&offered), "conflict").await["head"],
        offered["head"]
    );
    let next = f.check().await;
    commit(&f.repo, "local", "independent");
    let local = git(&f.repo, &["rev-parse", "HEAD"]);
    assert_eq!(f.apply(&install(&next), "conflict").await["head"], local);
    let split = f.check().await;
    assert_eq!(f.apply(&install(&split), "diverged").await["head"], local);
    assert!(!f.root.join("state/git.json").exists());
}

#[tokio::test]
async fn install_preserves_unstaged_and_staged_changes() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    let report = f.check().await;
    let header = "openpilot/common/version.h";
    fs::write(f.repo.join(header), "local edit").unwrap();
    for staged in [false, true] {
        if staged {
            git(&f.repo, &["add", header]);
        }
        let index = git(&f.repo, &["ls-files", "--stage"]);
        assert_eq!(
            f.apply(&install(&report), "dirty").await["head"],
            report["head"]
        );
        assert_eq!(git(&f.repo, &["ls-files", "--stage"]), index);
        assert_eq!(fs::read(f.repo.join(header)).unwrap(), b"local edit");
    }
}

#[tokio::test]
async fn install_saves_an_ignored_local_file_before_replacing_it() {
    let f = Fixture::writable();
    fs::write(f.remote.join("notes"), "incoming").unwrap();
    git(&f.remote, &["add", "notes"]);
    commit(&f.remote, "1.1", "add notes");
    let report = f.check().await;
    fs::write(f.repo.join(".git/info/exclude"), "notes\n").unwrap();
    fs::write(f.repo.join("notes"), "personal").unwrap();
    let result = f.apply(&install(&report), "applied").await;
    assert_eq!(fs::read(f.repo.join("notes")).unwrap(), b"incoming");
    assert_eq!(result["kept"], "refs/carrot/kept/1");
    assert_eq!(
        git(&f.repo, &["show", "refs/carrot/kept/1:notes"]),
        "personal"
    );
}

#[tokio::test]
async fn a_local_file_in_the_way_stops_a_branch_change_without_side_effects() {
    let f = Fixture::writable();
    git(&f.remote, &["switch", "-c", "other"]);
    commit(&f.remote, "2.0", "other");
    git(&f.repo, &["fetch", "mirror"]);
    git(&f.repo, &["branch", "--track", "other", "mirror/other"]);
    fs::write(f.remote.join("notes"), "incoming").unwrap();
    git(&f.remote, &["add", "notes"]);
    commit(&f.remote, "2.1", "notes");
    fs::write(f.repo.join("notes"), "local").unwrap();
    let report = f.check().await;
    let target = json!(git(&f.remote, &["rev-parse", "HEAD"]));
    let switch = change(&report, "switch", &json!("mirror/other"), &target);
    let result = f.apply(&switch, "dirty").await;
    assert_eq!(result["branch"], report["branch"]);
    assert_eq!(result["head"], report["head"]);
    assert_eq!(fs::read(f.repo.join("notes")).unwrap(), b"local");
}

#[tokio::test]
async fn shallow_install_fast_forwards_when_the_boundary_proves_ancestry() {
    let f = Fixture::checkout(true, true);
    commit(&f.remote, "1.2", "fast forward");
    let report = f.check().await;
    assert_eq!(report["shallow"], true);
    f.apply(&install(&report), "applied").await;
    assert_eq!(f.local().await["version"], "1.2");
}

#[tokio::test]
async fn switch_tracks_the_selected_remote_then_restore_and_resume_preserve_the_tip() {
    let f = Fixture::checkout(true, true);
    git(&f.remote, &["switch", "-c", "test/next"]);
    commit(&f.remote, "2.0", "new branch");
    let report = f.check().await;
    let branch = report["branches"]
        .as_array()
        .unwrap()
        .iter()
        .find(|b| b["name"] == "mirror/test/next")
        .unwrap();
    let switch = change(&report, "switch", &branch["name"], &branch["hash"]);
    assert_eq!(f.apply(&switch, "applied").await["branch"], "test/next");
    commit(&f.remote, "2.1", "follow selected branch");
    let next = f.check().await;
    assert_eq!(next["upstream"], "mirror/test/next");
    assert_eq!(next["target"], git(&f.remote, &["rev-parse", "HEAD"]));
    let applied = f.apply(&install(&next), "applied").await;

    let restore = change(&applied, "restore", &Value::Null, &branch["hash"]);
    assert!(f.apply(&restore, "applied").await["branch"].is_null());
    let detached = f.local().await;
    assert_eq!(detached["state"], "detached");
    assert_eq!(detached["local_branches"].as_array().unwrap().len(), 2);
    assert!(
        detached["local_branches"]
            .as_array()
            .unwrap()
            .contains(&json!({
                "name":"test/next", "hash":applied["head"], "upstream":"mirror/test/next",
            }))
    );
    let resume = change(&detached, "resume", &applied["branch"], &applied["head"]);
    assert_eq!(f.apply(&resume, "applied").await["branch"], "test/next");
    assert_eq!(git(&f.repo, &["rev-parse", "device"]), report["head"]);
}

#[tokio::test]
async fn local_switch_preserves_divergent_tips_offline_even_from_a_detached_commit() {
    let f = Fixture::writable();
    git(&f.repo, &["switch", "-c", "test/local"]);
    commit(&f.repo, "local", "unpublished");
    let local = f.local().await;
    git(&f.repo, &["switch", "device"]);
    commit(&f.repo, "device", "independent");
    fs::rename(&f.remote, f.root.join("offline")).unwrap();
    let device = f.local().await;
    let branches = ["for-each-ref", "refs/heads", "refs/remotes"];
    let refs = git(&f.repo, &branches);
    let select = |from| change(from, "resume", &local["branch"], &local["head"]);
    let result = f.apply(&select(&device), "applied").await;
    assert_eq!(result["branch"], "test/local");
    assert_eq!(result["install_record"], "not_required");
    assert_eq!(f.local().await["state"], "no_upstream");
    let back = change(&local, "resume", &device["branch"], &device["head"]);
    f.apply(&back, "applied").await;
    assert_eq!(git(&f.repo, &branches), refs);
    assert!(!f.repo.join(".git/FETCH_HEAD").exists());
    assert!(!f.root.join("state/git.json").exists());

    // The device branch still holds this commit. Only one that no branch holds
    // would get lost.
    git(&f.repo, &["switch", "--detach", "HEAD"]);
    let detached = f.local().await;
    assert_eq!(detached["local_branches"].as_array().unwrap().len(), 2);
    f.apply(&select(&detached), "applied").await;
    git(&f.repo, &["switch", "--detach", "HEAD"]);
    commit(&f.repo, "lost", "only here");
    let detached = f.local().await;
    assert_eq!(detached["local_commits"], 1);
    assert!(f.apply(&select(&detached), "diverged").await["branch"].is_null());
    let mut agreed = select(&detached);
    agreed["keep"] = json!(true);
    let kept = f.apply(&agreed, "applied").await["kept"].clone();
    let kept = format!("{}~1", kept.as_str().unwrap());
    assert_eq!(git(&f.repo, &["rev-parse", &kept]), detached["head"]);
}

#[tokio::test]
async fn local_switch_pins_both_names_and_tips_even_at_the_same_commit() {
    let f = Fixture::writable();
    git(&f.repo, &["branch", "other"]);
    let report = f.local().await;
    let switch = change(&report, "resume", &json!("other"), &report["head"]);
    let stale = change(&report, "resume", &json!("device"), &report["head"]);
    let result = f.apply(&switch, "applied").await;
    assert_eq!(result["branch"], "other");
    assert_eq!(f.apply(&switch, "applied").await, result);
    assert_eq!(f.apply(&stale, "conflict").await["branch"], "other");
    let same = change(&result, "resume", &result["branch"], &result["head"]);
    let log = fs::read(f.repo.join(".git/logs/HEAD")).unwrap();
    f.apply(&same, "unchanged").await;
    assert_eq!(fs::read(f.repo.join(".git/logs/HEAD")).unwrap(), log);

    git(&f.repo, &["switch", "device"]);
    f.apply(&switch, "unknown").await;
    commit(&f.repo, "new", "new source");
    let current = f.local().await;
    let moved = change(&current, "resume", &json!("other"), &report["head"]);
    git(&f.repo, &["branch", "-f", "other", "HEAD"]);
    assert_eq!(f.apply(&moved, "conflict").await["branch"], "device");
}

#[tokio::test]
async fn local_switch_refuses_edits_and_unfinished_operations_but_not_a_matching_tag() {
    let f = Fixture::writable();
    git(&f.repo, &["switch", "-c", "other"]);
    fs::write(f.repo.join("notes"), "tracked").unwrap();
    git(&f.repo, &["add", "notes"]);
    commit(&f.repo, "other", "add notes");
    let other = f.local().await;
    git(&f.repo, &["switch", "device"]);
    let report = f.local().await;
    let select = || change(&report, "resume", &other["branch"], &other["head"]);
    let marker = f.repo.join(".git/MERGE_HEAD");
    fs::write(&marker, other["head"].as_str().unwrap()).unwrap();
    f.apply(&select(), "dirty").await;
    fs::remove_file(marker).unwrap();
    let header = f.repo.join("openpilot/common/version.h");
    let original = fs::read(&header).unwrap();
    fs::write(&header, "local edit").unwrap();
    f.apply(&select(), "dirty").await;
    assert_eq!(fs::read(&header).unwrap(), b"local edit");
    fs::write(header, original).unwrap();
    fs::write(f.repo.join("notes"), "personal").unwrap();
    f.apply(&select(), "dirty").await;
    assert_eq!(fs::read(f.repo.join("notes")).unwrap(), b"personal");
    fs::write(f.repo.join(".git/info/exclude"), "notes\n").unwrap();
    git(&f.repo, &["tag", "other", "device"]);
    let result = f.apply(&select(), "applied").await;
    assert_eq!(result["branch"], "other");
    assert_eq!(fs::read(f.repo.join("notes")).unwrap(), b"tracked");
}

#[tokio::test]
async fn read_only_repository_can_read_policy_without_enabling_writes() {
    let f = Fixture::new();
    let report = f.local().await;
    let policy = json!({"auto_update_git_pull":{"expected":false,"value":true}});
    let current = send(&f.app, request(Method::GET, UPDATE_POLICY), StatusCode::OK).await;
    assert_eq!(current["auto_update_git_pull"], false);
    for req in [
        post(&install(&report)),
        json_request(Method::PATCH, UPDATE_POLICY, &policy),
    ] {
        send(&f.app, req, StatusCode::SERVICE_UNAVAILABLE).await;
    }
    assert!(!f.root.join("state").exists());
    let caps = send(&f.app, request(Method::GET, CAPABILITIES), StatusCode::OK).await;
    assert!(
        !caps["supported_features"]
            .as_array()
            .unwrap()
            .contains(&json!("apply_update"))
    );
}

#[tokio::test]
async fn policy_storage_is_independent_of_checkout_and_web_preferences() {
    use crate::http::{WEB_SETTINGS, router_with_maintenance};
    let root = std::env::temp_dir().join(format!("cw-policy-{}", getrandom::u64().unwrap()));
    fs::create_dir(&root).unwrap();
    let patch = json!({"auto_update_reboot":{"expected":"off","value":"park"}});
    for writable in [true, false] {
        let (app, scheduler) = router_with_maintenance(
            access(),
            JobStore::memory(),
            Some(root.clone()),
            SettingsRoot::read_only(root.clone(), "d".into()),
            Default::default(),
            HostSources {
                write_update_policy: writable,
                ..Default::default()
            },
        );
        assert!(scheduler.automatic.is_none());
        let caps = send(&app, request(Method::GET, CAPABILITIES), StatusCode::OK).await;
        let features = caps["supported_features"].as_array().unwrap();
        assert!(features.contains(&json!("update_policy")));
        assert_eq!(features.contains(&json!("save_update_policy")), writable);
        for name in [
            "update_status",
            "check_update",
            "apply_update",
            "submit_update",
            "update_preferences",
        ] {
            assert!(!features.contains(&json!(name)));
        }
        let status = if writable {
            StatusCode::OK
        } else {
            StatusCode::SERVICE_UNAVAILABLE
        };
        send(
            &app,
            json_request(Method::PATCH, UPDATE_POLICY, &patch),
            status,
        )
        .await;
        assert_eq!(
            send(&app, request(Method::GET, UPDATE_POLICY), StatusCode::OK).await,
            json!({"auto_update_git_pull":false, "auto_update_reboot":"park"})
        );
        send(
            &app,
            json_request(Method::PATCH, WEB_SETTINGS, &json!({"web_language":"ko"})),
            StatusCode::SERVICE_UNAVAILABLE,
        )
        .await;
    }
    fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn policy_tabs_merge_disjoint_edits_and_reject_stale_edits_without_exposing_private_fields() {
    let f = Fixture::writable();
    let file = f.root.join("state/web_settings.json");
    fs::create_dir_all(file.parent().unwrap()).unwrap();
    fs::write(&file, r#"{"web_upload_url":"private","web_language":"ko"}"#).unwrap();
    let read = || request(Method::GET, UPDATE_POLICY);
    let patch = |body: &Value| json_request(Method::PATCH, UPDATE_POLICY, body);
    let defaults = json!({"auto_update_git_pull":false, "auto_update_reboot":"off"});
    assert_eq!(send(&f.app, read(), StatusCode::OK).await, defaults);
    let pull = json!({"auto_update_git_pull":{"expected":false,"value":true}});
    let reboot = json!({"auto_update_reboot":{"expected":"off","value":"disengaged"}});
    for invalid in [
        defaults,
        json!({}),
        json!({"auto_update_git_pull":null}),
        json!({"auto_update_git_pull":{"expected":null,"value":true}}),
        json!({"auto_update_git_pull":{"expected":false,"value":null}}),
        json!({"auto_update_reboot":{"expected":"off","value":"unknown"}}),
        json!({"auto_update_reboot":{"value":"park"}}),
        json!({"auto_update_git_pull":{"expected":false,"value":true,"extra":1}}),
        json!({"web_upload_url":{"expected":"private","value":"overwrite"}}),
        json!({"auto_update_git_pull":pull["auto_update_git_pull"], "auto_update_reboot":reboot["auto_update_reboot"]}),
    ] {
        let error = send(&f.app, patch(&invalid), StatusCode::BAD_REQUEST).await;
        assert_eq!(error["code"], "INVALID_REQUEST");
    }
    assert_eq!(
        send(&f.app, patch(&pull), StatusCode::OK).await,
        json!({"auto_update_git_pull":true,"auto_update_reboot":"off"})
    );
    let policy = json!({"auto_update_git_pull":true, "auto_update_reboot":"disengaged"});
    assert_eq!(send(&f.app, patch(&reboot), StatusCode::OK).await, policy);
    let stale = json!({"auto_update_reboot":{"expected":"off","value":"park"}});
    for invalid in [stale, pull] {
        let error = send(&f.app, patch(&invalid), StatusCode::CONFLICT).await;
        assert_eq!(error["code"], "CONFLICT");
    }
    assert_eq!(send(&f.app, read(), StatusCode::OK).await, policy);
    let saved: Value = serde_json::from_slice(&fs::read(file).unwrap()).unwrap();
    assert_eq!(saved["web_upload_url"], "private");
    assert_eq!(saved["web_language"], "ko");
}

#[tokio::test]
async fn blocked_new_branch_does_not_expand_single_branch_fetch_until_the_user_agrees() {
    let f = Fixture::checkout(true, true);
    let specs = || git(&f.repo, &["config", "--get-all", "remote.mirror.fetch"]);
    let original = specs();
    git(&f.remote, &["switch", "-c", "other"]);
    fs::write(f.remote.join("notes"), "remote").unwrap();
    git(&f.remote, &["add", "notes"]);
    commit(&f.remote, "2.0", "other");
    fs::write(f.repo.join("notes"), "local").unwrap();
    let report = f.check().await;
    let target = json!(git(&f.remote, &["rev-parse", "HEAD"]));
    let mut body = change(&report, "switch", &json!("mirror/other"), &target);
    let result = f.apply(&body, "dirty").await;
    assert_eq!(result["branch"], report["branch"]);
    assert_eq!(result["head"], report["head"]);
    assert_eq!(fs::read(f.repo.join("notes")).unwrap(), b"local");
    assert_eq!(specs(), original);
    assert_eq!(git(&f.repo, &["branch", "--list", "other"]), "");
    body["keep"] = json!(true);
    body["key"] = json!("00000000000000aa");
    // The first attempt already downloaded everything.
    fs::rename(&f.remote, f.root.join("offline")).unwrap();
    f.apply(&body, "applied").await;
    let added = "+refs/heads/other:refs/remotes/mirror/other";
    assert_eq!(specs(), format!("{original}\n{added}"));
}
