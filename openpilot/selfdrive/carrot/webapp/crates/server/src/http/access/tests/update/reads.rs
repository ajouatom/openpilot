use super::*;
use crate::http::{REMOTE_BRANCHES, UPDATE_REMOTES, UPDATE_WORKTREE};
use tokio::time::{Duration, sleep, timeout};

impl Fixture {
    // Gate the real file transport in this checkout only. Dropping the fixture
    // also removes the hold file if an assertion fails before release.
    pub(super) fn pause_upload(&self) {
        self.pause_upload_after(0);
    }

    // A scheduled installation first checks the configured remote, then
    // verifies the advertised tip again after downloading it privately.
    pub(super) fn pause_upload_after(&self, skip: usize) {
        fs::write(self.repo.join(".git/hold"), "").unwrap();
        fs::write(
            self.repo.join(".git/upload"),
            format!(
                r#"echo x >> .git/calls
if test "$(wc -l < .git/calls)" -gt {skip}; then
  touch .git/paused
  while test -f .git/hold; do sleep 0.01; done
fi
exec git-upload-pack "$@"
"#,
            ),
        )
        .unwrap();
        git(
            &self.repo,
            &["config", "remote.mirror.uploadpack", "sh .git/upload"],
        );
    }

    pub(super) async fn wait_for_upload(&self) {
        timeout(Duration::from_secs(4), async {
            while !self.repo.join(".git/paused").exists() {
                sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("Git did not start the remote read");
    }

    pub(super) fn release_upload(&self) {
        fs::remove_file(self.repo.join(".git/hold")).unwrap();
    }

    async fn read_during_upload(&self, head: &Value, queued: impl Future<Output = Value>) -> Value {
        self.wait_for_upload().await;
        tokio::pin!(queued);
        tokio::select! {
            biased;
            result = &mut queued => panic!("request completed before release: {result}"),
            reads = timeout(Duration::from_secs(4), async {
                assert_eq!(&self.local().await["head"], head);
                assert_eq!(&self.history(head).await["commits"][0]["hash"], head);
            }) => reads.expect("local reads waited for the remote"),
        }
        self.release_upload();
        queued.await
    }
}

#[tokio::test]
async fn overlapping_checks_share_a_remote_read_while_local_reads_continue() {
    let f = Fixture::new();
    let head = json!(git(&f.repo, &["rev-parse", "HEAD"]));
    f.pause_upload();
    let (first, second) = tokio::join!(f.check(), f.read_during_upload(&head, f.check()));
    assert_eq!(first["state"], "current");
    assert_eq!(first, second);
    assert_eq!(f.local().await, first);
    let calls = || fs::read_to_string(f.repo.join(".git/calls")).unwrap();
    assert_eq!(calls(), "x\n");
    assert_eq!(f.check().await["state"], "current");
    assert_eq!(calls(), "x\nx\n");
}

#[tokio::test]
async fn install_allows_reads_but_reconciliation_waits_for_the_new_head() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    let report = f.check().await;
    let body = apply::install(&report);
    f.pause_upload();
    let req = request(Method::GET, &format!("{UPDATE_STATUS}?after_change=true"));
    let reconcile = send(&f.app, req, StatusCode::OK);
    let (result, after) = tokio::join!(
        f.apply(&body, "applied"),
        f.read_during_upload(&report["head"], reconcile)
    );
    assert_eq!(after["head"], result["head"]);
    assert_eq!(after["version"], "1.1");
    assert_eq!(f.local().await, after);
}

#[tokio::test]
async fn changing_only_the_remote_url_invalidates_the_checked_result() {
    let f = Fixture::new();
    commit(&f.remote, "1.1", "incoming");
    let checked = f.check().await;
    assert_eq!(checked["state"], "available");
    git(&f.repo, &["remote", "set-url", "mirror", "../missing"]);
    let local = f.local().await;
    assert_eq!(local["head"], checked["head"]);
    assert_eq!(local["upstream"], checked["upstream"]);
    assert!(local["checked_at"].is_null());
    assert_eq!(local["target"], local["head"]);
    assert_eq!(local["pending_count"], 0);
    assert_eq!(f.check().await["state"], "offline");
}

fn browse(list: &Value, name: &str) -> Request {
    json_request(
        Method::POST,
        REMOTE_BRANCHES,
        &json!({"name":name, "expected":list["revision"]}),
    )
}

#[tokio::test]
async fn browse_only_the_selected_remote_without_changing_upstream_or_tracking_refs() {
    let f = Fixture::new();
    let other = f.root.join("second");
    fs::create_dir_all(other.join("openpilot/common")).unwrap();
    git(&other, &["init", "-q", "-b", "feature/next"]);
    commit(&other, "2.0", "another remote");
    git(
        &f.repo,
        &["remote", "add", "other", other.to_str().unwrap()],
    );
    git(
        &f.repo,
        &["config", "remote.other.carrotRequireCheck", "true"],
    );
    git(
        &f.repo,
        &[
            "config",
            "remote.empty.fetch",
            "+refs/heads/*:refs/remotes/empty/*",
        ],
    );
    let checked = f.check().await;
    let list = send(&f.app, request(Method::GET, UPDATE_REMOTES), StatusCode::OK).await;
    let refs = git(&f.repo, &["show-ref", "--head"]);
    let config = fs::read(f.repo.join(".git/config")).unwrap();
    let heads = send(&f.app, browse(&list, "other"), StatusCode::OK).await;
    assert_eq!(
        heads,
        json!([{"name":"other/feature/next", "hash":git(&other, &["rev-parse", "HEAD"])}])
    );
    assert_eq!(f.local().await, checked);
    assert_eq!(git(&f.repo, &["show-ref", "--head"]), refs);
    assert_eq!(fs::read(f.repo.join(".git/config")).unwrap(), config);
    assert!(!f.repo.join(".git/FETCH_HEAD").exists());
    for name in ["empty", "--help", other.to_str().unwrap()] {
        send(&f.app, browse(&list, name), StatusCode::BAD_REQUEST).await;
    }
    fs::rename(&other, f.root.join("gone")).unwrap();
    send(
        &f.app,
        browse(&list, "other"),
        StatusCode::SERVICE_UNAVAILABLE,
    )
    .await;
    git(&f.repo, &["remote", "set-url", "other", "../changed"]);
    send(&f.app, browse(&list, "other"), StatusCode::CONFLICT).await;
}

#[tokio::test]
async fn remote_change_during_branch_listing_discards_the_result() {
    let f = Fixture::new();
    f.pause_upload();
    let list = send(&f.app, request(Method::GET, UPDATE_REMOTES), StatusCode::OK).await;
    let query = send(&f.app, browse(&list, "mirror"), StatusCode::CONFLICT);
    tokio::join!(query, async {
        f.wait_for_upload().await;
        assert!(f.local().await["checked_at"].is_null());
        git(&f.repo, &["remote", "set-url", "mirror", "../elsewhere"]);
        f.release_upload();
    });
}

#[tokio::test]
async fn marked_remote_requires_fresh_comparison_even_after_restart() {
    let f = Fixture::new();
    commit(&f.remote, "1.1", "old tracking tip");
    git(&f.repo, &["fetch", "--no-write-fetch-head", "mirror"]);
    git(
        &f.repo,
        &[
            "config",
            "--add",
            "remote.mirror.fetch",
            "+refs/heads/*:refs/remotes/old/*",
        ],
    );
    git(&f.repo, &["update-ref", "refs/remotes/old/stale", "HEAD"]);
    git(&f.repo, &["update-ref", "refs/remotes/other/keep", "HEAD"]);
    assert_eq!(f.check().await["state"], "available");
    git(
        &f.repo,
        &["config", "remote.mirror.carrotRequireCheck", "true"],
    );
    let local = f.local().await;
    assert_eq!(local["state"], "incomplete");
    assert_eq!(local["upstream"], "mirror/release/main");
    assert!(local["target"].is_null() && local["checked_at"].is_null());
    assert_eq!(
        local["branches"],
        json!([{"name":"other/keep","hash":local["head"]}])
    );
    commit(&f.remote, "1.2", "new tip");
    let verified = f.check().await;
    assert_eq!(verified["pending_count"], 2);
    assert_eq!(verified, f.local().await);
    let restarted = Fixture::router(&f.root, &f.repo, false, JobStore::memory());
    assert_eq!(
        send(
            &restarted,
            request(Method::GET, UPDATE_STATUS),
            StatusCode::OK
        )
        .await,
        local
    );
}

#[tokio::test]
async fn worktree_counts_only_the_changes_that_block_an_update() {
    let f = Fixture::new();
    for name in ["a", "b", "c d"] {
        fs::write(f.repo.join(name), "one").unwrap();
    }
    git(&f.repo, &["add", "."]);
    git(&f.repo, &["commit", "-qm", "files"]);
    let read = || {
        send(
            &f.app,
            request(Method::GET, UPDATE_WORKTREE),
            StatusCode::OK,
        )
    };
    assert_eq!(read().await, json!({"staged":0, "unstaged":0}));

    fs::write(f.repo.join("a"), "two!").unwrap();
    fs::write(f.repo.join("c d"), "two!").unwrap();
    git(&f.repo, &["add", "a"]);
    git(&f.repo, &["mv", "c d", "e f"]);
    fs::write(f.repo.join("a"), "three").unwrap();
    fs::remove_file(f.repo.join("b")).unwrap();
    fs::write(f.repo.join("untracked"), "new").unwrap();
    let index = fs::read(f.repo.join(".git/index")).unwrap();
    // "a" is staged and edited again, the renamed file is staged and edited,
    // and "b" is missing.
    assert_eq!(read().await, json!({"staged":2, "unstaged":3}));
    assert_eq!(fs::read(f.repo.join(".git/index")).unwrap(), index);

    fs::rename(f.repo.join(".git"), f.root.join("moved")).unwrap();
    let req = request(Method::GET, UPDATE_WORKTREE);
    send(&f.app, req, StatusCode::SERVICE_UNAVAILABLE).await;
}

#[tokio::test]
async fn device_branches_name_the_remote_branch_they_follow() {
    let f = Fixture::new();
    git(&f.repo, &["branch", "--no-track", "alone"]);
    git(&f.repo, &["branch", "path"]);
    git(&f.repo, &["config", "branch.path.remote", "/private/path"]);
    git(&f.repo, &["config", "branch.path.merge", "refs/heads/path"]);
    let report = f.check().await;
    let head = &report["head"];
    assert_eq!(
        report["local_branches"],
        json!([
            {"name":"alone", "hash":head},
            {"name":"device", "hash":head, "upstream":"mirror/release/main"},
            {"name":"path", "hash":head},
        ])
    );
    assert_eq!(
        report["branches"],
        json!([{"name":"mirror/release/main", "hash":head}])
    );
}
