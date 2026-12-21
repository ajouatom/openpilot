use super::*;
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
