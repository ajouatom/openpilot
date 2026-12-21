use super::*;
use std::collections::BTreeMap;
use tokio::{
    net::TcpListener,
    time::{Duration, timeout},
};

impl Fixture {
    fn native_lock(&self) -> fs::File {
        let lock = fs::File::create(self.root.join("git.lock")).unwrap();
        flock(&lock, FlockOperation::NonBlockingLockExclusive)
            .expect("remote preparation held the native checkout lock");
        lock
    }

    // Include the object store, index, refs, config and worktree. Only the
    // upload barrier's signal files can change during a read.
    fn checkout_files(&self) -> BTreeMap<PathBuf, Vec<u8>> {
        let mut files = BTreeMap::new();
        let mut pending = vec![self.repo.clone()];
        while let Some(dir) = pending.pop() {
            for entry in fs::read_dir(dir).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    pending.push(path);
                } else {
                    let name = path.strip_prefix(&self.repo).unwrap();
                    if !matches!(
                        name.to_str(),
                        Some(".git/calls" | ".git/hold" | ".git/paused")
                    ) {
                        files.insert(name.to_owned(), fs::read(&path).unwrap());
                    }
                }
            }
        }
        files
    }

    async fn race(&self, body: &Value, outcome: &str, edit: impl FnOnce()) {
        // The private fetch uses its own remote. The configured upload-pack
        // blocks the final ls-remote after the target has been downloaded.
        self.pause_upload();
        let before = self.checkout_files();
        let (_, edited) = tokio::join!(self.apply(body, outcome), async {
            self.wait_for_upload().await;
            let lock = self.native_lock();
            assert_eq!(self.checkout_files(), before);
            edit();
            let edited = self.checkout_files();
            drop(lock);
            self.release_upload();
            edited
        });
        assert_eq!(self.checkout_files(), edited);
        assert!(!self.root.join("state/git.json").exists());
    }
}

#[tokio::test]
async fn a_native_updater_holding_the_lock_after_download_blocks_even_object_import() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    let body = install(&f.check().await);
    f.pause_upload();
    let before = f.checkout_files();
    let (result, _lock) = tokio::join!(send(&f.app, post(&body), StatusCode::OK), async {
        f.wait_for_upload().await;
        let lock = f.native_lock();
        f.release_upload();
        lock
    });
    assert_eq!(result["outcome"], "busy", "{result}");
    assert_eq!(f.checkout_files(), before);
    assert!(!f.root.join("state/git.json").exists());
}

#[tokio::test]
async fn install_preserves_a_native_commit_made_during_preparation() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    f.race(&install(&f.check().await), "conflict", || {
        commit(&f.repo, "local", "native change");
    })
    .await;
}

#[tokio::test]
async fn install_rechecks_staged_edits_and_in_progress_operations() {
    for outcome in ["dirty", "busy"] {
        let f = Fixture::writable();
        commit(&f.remote, "1.1", "incoming");
        f.race(&install(&f.check().await), outcome, || {
            if outcome == "dirty" {
                fs::write(f.repo.join("notes"), "new local work").unwrap();
                git(&f.repo, &["add", "notes"]);
            } else {
                fs::create_dir(f.repo.join(".git/rebase-merge")).unwrap();
                fs::write(f.repo.join(".git/rebase-merge/msgnum"), "1\n").unwrap();
            }
        })
        .await;
    }
}

#[tokio::test]
async fn switch_rejects_a_moved_destination_even_when_still_fast_forwardable() {
    let f = Fixture::writable();
    git(&f.remote, &["switch", "-c", "other"]);
    commit(&f.remote, "2.0", "intermediate");
    git(&f.repo, &["fetch", "mirror"]);
    git(&f.repo, &["branch", "other", "HEAD"]);
    git(&f.repo, &["branch", "-u", "mirror/other", "other"]);
    commit(&f.remote, "2.1", "offered");
    let target = json!(git(&f.remote, &["rev-parse", "HEAD"]));
    let body = change(&f.check().await, "switch", &json!("mirror/other"), &target);
    f.race(&body, "conflict", || {
        git(&f.repo, &["branch", "-f", "other", "mirror/other"]);
    })
    .await;
}

#[tokio::test]
async fn install_rejects_a_changed_remote_url_or_newly_advertised_tip() {
    for move_tip in [true, false] {
        let f = Fixture::writable();
        commit(&f.remote, "1.1", "offered");
        f.race(&install(&f.check().await), "conflict", || {
            if move_tip {
                commit(&f.remote, "1.2", "new tip");
            } else {
                // The same commits at a different URL still invalidate consent.
                git(
                    &f.repo,
                    &["remote", "set-url", "mirror", "../private remote"],
                );
            }
        })
        .await;
    }
}

#[tokio::test]
async fn losing_the_fetch_connection_leaves_the_checkout_untouched_and_unlocked() {
    let f = Fixture::writable();
    commit(&f.remote, "1.1", "incoming");
    let body = install(&f.check().await);
    let server = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("git://{}/mirror", server.local_addr().unwrap());
    git(&f.repo, &["remote", "set-url", "mirror", &url]);
    let before = f.checkout_files();
    let disconnect = async {
        let (socket, _) = server.accept().await.unwrap();
        drop(server);
        assert!(socket.peek(&mut [0; 1]).await.unwrap() > 0);
        let _lock = f.native_lock();
        assert_eq!(f.checkout_files(), before);
        drop(socket);
    };
    let (_, connection) = tokio::join!(
        f.apply(&body, "offline"),
        timeout(Duration::from_secs(4), disconnect)
    );
    connection.expect("Git did not contact the fetch server");
    assert_eq!(f.checkout_files(), before);
    assert!(!f.root.join("state/git.json").exists());
}
