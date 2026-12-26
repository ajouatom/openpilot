//! Checkouts as real devices leave them: power cuts, killed processes, hand
//! made changes and rewritten branches. None of them may need a shell.
use super::{
    apply::{change, install},
    *,
};
use std::process::{Child, Stdio};
use tokio::time::{Duration, sleep};

/// A Git command that this server did not start.
pub(super) struct RunningGit(Child);

impl Drop for RunningGit {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn agree(body: &Value) -> Value {
    let mut body = body.clone();
    body["keep"] = json!(true);
    body["key"] = json!(format!("{:016x}", getrandom::u64().unwrap()));
    body
}

fn write(path: impl AsRef<Path>, content: &str) {
    fs::create_dir_all(path.as_ref().parent().unwrap()).unwrap();
    fs::write(path, content).unwrap();
}

impl Fixture {
    pub(super) fn running_git(&self) -> RunningGit {
        let child = Command::new("git")
            .args(["hash-object", "--stdin"])
            .current_dir(&self.repo)
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .spawn()
            .unwrap();
        while fs::read_to_string(format!("/proc/{}/comm", child.id())).unwrap() != "git\n" {
            std::thread::yield_now();
        }
        RunningGit(child)
    }

    /// Publish files together with the next version.
    fn publish(&self, version: &str, files: &[(&str, &str)]) -> String {
        for (path, content) in files {
            write(self.remote.join(path), content);
        }
        git(&self.remote, &["add", "--all", "--force"]);
        commit(&self.remote, version, version);
        git(&self.remote, &["rev-parse", "HEAD"])
    }

    fn head(&self) -> String {
        git(&self.repo, &["rev-parse", "HEAD"])
    }

    fn dot(&self, path: &str) -> PathBuf {
        self.repo.join(".git").join(path)
    }

    fn clean(&self) -> bool {
        git(&self.repo, &["status", "--porcelain"]).is_empty()
    }

    fn restart(&self) -> Router {
        Self::router(&self.root, &self.repo, true, JobStore::memory())
    }

    async fn update(&self) -> Value {
        let report = self.check().await;
        assert_eq!(report["state"], "available", "{report}");
        let result = self.apply(&install(&report), "applied").await;
        assert!(self.clean());
        assert_eq!(result["branch"], "device");
        assert!(!self.dot("carrot-update").exists());
        result
    }
}

#[tokio::test]
async fn abandoned_locks_and_unfinished_files_never_block_an_update() {
    let f = Fixture::writable();
    for (number, name) in [
        "index.lock",
        "HEAD.lock",
        "config.lock",
        "shallow.lock",
        "packed-refs.lock",
        "refs/heads/device.lock",
        "refs/remotes/mirror/release/main.lock",
        "objects/info/commit-graph.lock",
        "objects/pack/tmp_pack_a1b2c3",
        "objects/ab/tmp_obj_a1b2c3",
        "objects/ab/00000000000000000000000000000000000000",
        "carrot-update-0123456789abcdef/objects/pack/tmp_pack_1",
    ]
    .into_iter()
    .enumerate()
    {
        write(f.dot(name), "");
        f.publish(&format!("1.{}", number + 1), &[]);
        f.update().await;
        assert!(!f.dot(name).exists(), "{name}");
    }
    let left = fs::read_dir(f.dot("")).unwrap().flatten();
    let left: Vec<_> = left.map(|e| e.file_name()).collect();
    assert!(
        left.iter()
            .all(|name| !name.to_string_lossy().starts_with("carrot-update")),
        "{left:?}"
    );
}

#[tokio::test]
async fn a_lock_of_a_running_git_command_is_respected() {
    let f = Fixture::writable();
    f.publish("1.1", &[]);
    let report = f.check().await;
    let running = f.running_git();
    write(f.dot("index.lock"), "");
    f.apply(&install(&report), "busy").await;
    assert!(f.dot("index.lock").exists());
    drop(running);
    f.update().await;
}

#[tokio::test]
async fn unreadable_refs_and_indexes_are_repaired_from_what_is_left() {
    let missing = "1234567890123456789012345678901234567890\n";
    for (path, content) in [
        ("refs/remotes/mirror/release/main", ""),
        ("refs/remotes/mirror/release/main", missing),
        ("refs/heads/device", ""),
        ("index", ""),
        ("index", "DIRC garbage"),
    ] {
        let f = Fixture::writable();
        let head = f.head();
        let branch = git(&f.repo, &["rev-parse", "HEAD"]) + "\n";
        write(f.dot(path), content);
        f.publish("1.1", &[("new", "one")]);
        let app = f.restart();
        let check = request(Method::POST, CHECK_UPDATE);
        let first = send(&app, check, StatusCode::OK).await;
        assert_eq!(first["head"], head, "{path}");
        f.update().await;
        assert!(fs::read_to_string(f.dot("refs/heads/device")).unwrap() != branch);
    }
    let f = Fixture::writable();
    f.publish("1.1", &[]);
    fs::remove_file(f.dot("index")).unwrap();
    f.update().await;
    // A rebuilt index must not hide a real edit.
    f.publish("1.2", &[]);
    write(f.repo.join("openpilot/common/version.h"), "edited");
    fs::remove_file(f.dot("index")).unwrap();
    let report = f.check().await;
    f.apply(&install(&report), "dirty").await;
}

fn record(from: &str, from_branch: &str, branch: &str, old: &str, target: &str) -> String {
    format!(
        "carrot-update 1\nfrom {from}\nfrom-branch {from_branch}\nbranch {branch}\nold {old}\ntarget {target}\n"
    )
}

#[tokio::test]
async fn an_interrupted_move_is_finished_or_undone_but_never_repeated_over_new_work() {
    let f = Fixture::writable();
    let from = f.publish("1.1", &[("gone", "old"), ("same", "s")]);
    f.update().await;
    fs::remove_file(f.remote.join("gone")).unwrap();
    let target = f.publish("1.2", &[("new", "two"), ("dir/new", "two")]);
    git(&f.repo, &["fetch", "-q", "mirror"]);
    let text = record(&from, "device", "device", &from, &target);
    let half = || {
        write(f.dot("carrot-update"), &text);
        write(f.dot("index.lock"), "");
        write(f.repo.join("new"), "tw");
    };
    for index in [true, false] {
        half();
        if !index {
            write(f.dot("index"), "");
        }
        assert_eq!(f.check().await["state"], "current");
        assert_eq!(f.head(), target);
        assert!(f.clean() && !f.repo.join("gone").exists());
        assert!(!f.dot("carrot-update").exists());
        git(&f.repo, &["reset", "-q", "--hard", &from]);
    }

    // The objects never arrived. A new branch disappears again.
    let missing = "f".repeat(40);
    git(&f.repo, &["branch", "next"]);
    write(
        f.dot("carrot-update"),
        &record(&from, "device", "next", "-", &missing),
    );
    write(f.dot("index.lock"), "");
    fs::remove_file(f.repo.join("same")).unwrap();
    f.check().await;
    assert_eq!(f.head(), from);
    assert!(f.clean());
    assert_eq!(git(&f.repo, &["branch", "--list", "next"]), "");

    // Someone used Git in the meantime, or the file is not ours.
    commit(&f.repo, "by hand", "by hand");
    let head = f.head();
    let long = text.replace("target", "goal");
    for text in [&text, &long, &String::new()] {
        write(f.dot("carrot-update"), text);
        write(f.repo.join("same"), "edited");
        f.check().await;
        assert_eq!(f.head(), head);
        assert_eq!(fs::read_to_string(f.repo.join("same")).unwrap(), "edited");
        assert!(!f.dot("carrot-update").exists());
    }
}

const VICTIM: &str = "CARROT_UPDATE_VICTIM";

/// Runs in a process of its own, see the next test.
#[tokio::test]
async fn victim() {
    let Ok(root) = std::env::var(VICTIM) else {
        return;
    };
    let root = PathBuf::from(root);
    let app = Fixture::router(&root, &root.join("checkout"), true, JobStore::memory());
    let check = request(Method::POST, CHECK_UPDATE);
    let report = send(&app, check, StatusCode::OK).await;
    fs::write(root.join("started"), "").unwrap();
    send(&app, apply::post(&install(&report)), StatusCode::OK).await;
}

fn kill_everything(server: &mut Child, repo: &Path) {
    let _ = server.kill();
    let _ = server.wait();
    // A killed process may still finish a write, and one pass can miss a new child.
    loop {
        let mut left = false;
        for process in fs::read_dir("/proc").unwrap().flatten() {
            if fs::read_link(process.path().join("cwd")).is_ok_and(|cwd| cwd.starts_with(repo)) {
                left = true;
                let mut kill = Command::new("kill");
                let _ = kill
                    .arg("-9")
                    .arg(process.file_name())
                    .stderr(Stdio::null())
                    .status();
            }
        }
        if !left {
            return;
        }
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_power_cut_at_any_moment_leaves_a_checkout_that_the_next_start_completes() {
    // One stop during the download, then ever later ones through the import,
    // the record and the move.
    let mut seen = std::collections::BTreeSet::new();
    for step in 0..60u64 {
        // How long Git holds its lock depends on the machine.
        if step >= 12 && seen.iter().any(|(record, lock, _)| *record && *lock) {
            break;
        }
        let f = Fixture::writable();
        let files: Vec<_> = (0..400).map(|i| format!("many/{}/{i}", i % 20)).collect();
        let write_all = |text: &str| {
            let files: Vec<_> = files.iter().map(|path| (path.as_str(), text)).collect();
            f.publish(text, &files)
        };
        let from = write_all("1.1");
        f.update().await;
        let target = write_all("1.2");
        let mut server = Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                &format!("{}::victim", module_path!().split_once("::").unwrap().1),
            ])
            .env(VICTIM, &f.root)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        while !f.root.join("started").exists() {
            assert!(server.try_wait().unwrap().is_none());
            sleep(Duration::from_millis(1)).await;
        }
        let until = |ready: &dyn Fn() -> bool| {
            for _ in 0..5000 {
                if ready() {
                    return;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        };
        match step {
            0..4 => std::thread::sleep(Duration::from_millis(20 * step)),
            4..6 => {
                until(&|| f.dot("refs/carrot/previous").exists() && f.dot("carrot-update").exists())
            }
            _ => {
                until(&|| f.dot("carrot-update").exists());
                until(&|| f.dot("index.lock").exists());
                std::thread::sleep(Duration::from_millis((step % 6) * 4));
            }
        }
        kill_everything(&mut server, &f.repo);
        seen.insert((
            f.dot("carrot-update").exists(),
            f.dot("index.lock").exists(),
            f.head() == target,
        ));
        let app = f.restart();
        let check = request(Method::POST, CHECK_UPDATE);
        let report = send(&app, check, StatusCode::OK).await;
        let head = f.head();
        assert!(head == from || head == target);
        let status = git(&f.repo, &["status", "--porcelain"]);
        assert_eq!(status, "", "step {step}: {:?}", seen);
        if report["state"] != "current" {
            let result = send(&app, apply::post(&install(&report)), StatusCode::OK).await;
            assert_eq!(result["outcome"], "applied", "step {step}");
        }
        assert_eq!(f.head(), target);
        assert!(f.clean() && !f.dot("carrot-update").exists());
    }
    assert!(
        seen.iter().any(|(record, lock, _)| *record && *lock),
        "{seen:?}"
    );
}

#[tokio::test]
async fn file_modes_and_files_of_the_new_version_are_not_edits() {
    use std::os::unix::fs::PermissionsExt;
    let f = Fixture::writable();
    f.publish("1.1", &[("tool", "x"), ("text", "one")]);
    f.update().await;
    f.publish("1.2", &[("text", "two"), ("new", "n")]);
    git(&f.repo, &["fetch", "-q", "mirror"]);
    fs::set_permissions(f.repo.join("tool"), fs::Permissions::from_mode(0o755)).unwrap();
    // Another tool stopped halfway through the same update.
    write(f.repo.join("text"), "two");
    write(f.repo.join("new"), "n");
    let result = f.update().await;
    assert!(result.get("kept").is_none());

    // The same edit next to a real one needs the user.
    fs::set_permissions(f.repo.join("tool"), fs::Permissions::from_mode(0o755)).unwrap();
    write(f.repo.join("text"), "mine");
    f.publish("1.3", &[]);
    let report = f.check().await;
    f.apply(&install(&report), "dirty").await;
}

#[tokio::test]
async fn agreed_edits_are_saved_with_the_staged_version_and_conflicts() {
    let f = Fixture::writable();
    f.publish(
        "1.1",
        &[("a", "one"), ("b", "one"), (".gitignore", "*.so\n")],
    );
    f.update().await;
    f.publish(
        "1.2",
        &[("a", "two"), ("in/the/way", "remote"), ("x.so", "remote")],
    );
    write(f.repo.join("a"), "staged");
    git(&f.repo, &["add", "a"]);
    write(f.repo.join("a"), "edited");
    fs::remove_file(f.repo.join("b")).unwrap();
    write(f.repo.join("in"), "a file where a folder comes");
    write(f.repo.join("x.so"), "built here");
    write(f.repo.join("private"), "not in the way");
    let report = f.check().await;
    let before = git(&f.repo, &["status", "--porcelain"]);
    f.apply(&install(&report), "dirty").await;
    assert_eq!(git(&f.repo, &["status", "--porcelain"]), before);
    let result = f.apply(&agree(&install(&report)), "applied").await;
    let kept = result["kept"].as_str().unwrap();
    let show = |path: &str| git(&f.repo, &["show", &format!("{kept}{path}")]);
    assert_eq!(show(":a"), "edited");
    assert_eq!(show("^2:a"), "staged");
    assert_eq!(show(":in"), "a file where a folder comes");
    assert_eq!(show(":x.so"), "built here");
    assert_eq!(git(&f.repo, &["ls-tree", "--name-only", kept, "b"]), "");
    assert_eq!(
        git(&f.repo, &["rev-parse", &format!("{kept}^1")]),
        report["head"]
    );
    assert_eq!(
        fs::read_to_string(f.repo.join("in/the/way")).unwrap(),
        "remote"
    );
    assert_eq!(git(&f.repo, &["status", "--porcelain"]), "?? private");

    // A folder where the new version has a file.
    f.publish("1.3", &[("folder", "file")]);
    write(f.repo.join("folder/notes"), "mine");
    let report = f.check().await;
    f.apply(&install(&report), "dirty").await;
    let result = f.apply(&agree(&install(&report)), "applied").await;
    let kept = result["kept"].as_str().unwrap();
    assert_eq!(kept, "refs/carrot/kept/2");
    let notes = format!("{kept}:folder/notes");
    assert_eq!(git(&f.repo, &["show", &notes]), "mine");
    assert_eq!(fs::read_to_string(f.repo.join("folder")).unwrap(), "file");
}

#[tokio::test]
async fn unfinished_merges_and_rebases_end_with_an_agreed_update() {
    for rebase in [false, true] {
        let f = Fixture::writable();
        f.publish("1.1", &[("a", "one")]);
        f.update().await;
        let target = f.publish("1.2", &[("a", "two")]);
        write(f.repo.join("a"), "mine");
        git(&f.repo, &["commit", "-qam", "mine"]);
        let own = f.head();
        git(&f.repo, &["fetch", "-q", "mirror"]);
        let command = if rebase { "rebase" } else { "merge" };
        let output = Command::new("git")
            .args(["-c", "user.name=T", "-c", "user.email=t@example.invalid"])
            .args([command, "mirror/release/main"])
            .current_dir(&f.repo)
            .output()
            .unwrap();
        assert!(!output.status.success());
        let report = f.check().await;
        assert_eq!(report["branch"], "device", "{report}");
        assert_eq!(report["target"], target);
        // During a rebase HEAD already is the new version.
        let send_it = |body| send(&f.app, apply::post(body), StatusCode::OK);
        let body = install(&report);
        assert_eq!(send_it(&body).await["outcome"], "dirty");
        // Only an explicit branch switch may replace divergent work.
        git(&f.remote, &["branch", "-f", "device", &target]);
        let switch = change(&report, "switch", &json!("mirror/device"), &json!(target));
        let result = send_it(&agree(&switch)).await;
        assert_eq!(result["outcome"], "applied", "{result}");
        let kept = result["kept"].as_str().unwrap();
        let saved = git(&f.repo, &["show", &format!("{kept}:a")]);
        assert!(saved.contains("<<<<<<<") && saved.contains("mine"));
        git(&f.repo, &["merge-base", "--is-ancestor", &own, kept]);
        assert_eq!(git(&f.repo, &["branch", "--show-current"]), "device");
        assert_eq!(f.head(), target);
        assert!(f.clean());
        for name in ["MERGE_HEAD", "rebase-merge", "rebase-apply"] {
            assert!(!f.dot(name).exists());
        }
        assert_eq!(f.check().await["state"], "current");
    }
}

#[tokio::test]
async fn own_commits_wait_for_the_user_and_only_the_newest_copies_stay() {
    let f = Fixture::writable();
    for round in 1..=7 {
        write(f.repo.join("own"), &format!("own {round}"));
        git(&f.repo, &["add", "own"]);
        git(&f.repo, &["commit", "-qm", "own"]);
        let own = f.head();
        f.publish(&format!("1.{round}"), &[]);
        git(&f.remote, &["branch", "-f", "device", "release/main"]);
        let report = f.check().await;
        assert_eq!(report["state"], "diverged");
        assert_eq!(report["local_commits"], 1);
        f.apply(&install(&report), "diverged").await;
        f.apply(&agree(&install(&report)), "diverged").await;
        assert_eq!(f.head(), own);
        let switch = change(
            &report,
            "switch",
            &json!("mirror/device"),
            &report["target"],
        );
        let result = f.apply(&agree(&switch), "applied").await;
        assert_eq!(result["kept"], format!("refs/carrot/kept/{round}"));
        let parent = format!("refs/carrot/kept/{round}^1");
        assert_eq!(git(&f.repo, &["rev-parse", &parent]), own);
        assert!(f.check().await.get("local_commits").is_none());
    }
    let kept = git(
        &f.repo,
        &[
            "for-each-ref",
            "--format=%(refname:strip=3)",
            "refs/carrot/kept",
        ],
    );
    assert_eq!(kept, "3\n4\n5\n6\n7");
}

#[tokio::test]
async fn a_rewritten_branch_cannot_be_installed_even_with_keep() {
    for shallow in [false, true] {
        let f = Fixture::checkout(true, shallow);
        f.publish("2.0", &[("old", "o")]);
        f.update().await;
        git(&f.remote, &["reset", "-q", "--hard", "HEAD~1"]);
        f.publish("2.1", &[("new", "n")]);
        // The old Python web fetched before it failed to merge.
        git(&f.repo, &["fetch", "-q", "mirror"]);
        let original = f.head();
        let report = f.check().await;
        f.apply(&agree(&install(&report)), "diverged").await;
        assert_eq!(f.head(), original);
        assert!(f.repo.join("old").exists());
        git(&f.remote, &["reset", "-q", "--hard", "HEAD~1"]);
        let report = f.check().await;
        f.apply(&install(&report), "diverged").await;
        assert_eq!(f.head(), original);
    }
}

#[tokio::test]
async fn a_long_shallow_update_proves_ancestry_and_can_still_be_undone() {
    let f = Fixture::checkout(true, true);
    let mut target = String::new();
    for number in 0..60 {
        target = f.publish(&format!("2.{number}"), &[]);
    }
    let old = f.head();
    let report = f.check().await;
    assert_eq!(report["pending_count"], 60);
    f.apply(&install(&report), "applied").await;
    let history = git(&f.repo, &["rev-list", "HEAD"]);
    assert_eq!(history.lines().next(), Some(target.as_str()));
    assert!(history.lines().any(|s| s == old));
    let report = f.local().await;
    assert_eq!(report["previous"]["hash"], old);
    let restore = change(&report, "restore", &Value::Null, &json!(old));
    f.apply(&restore, "applied").await;
    assert!(f.clean());
    let detached = f.local().await;
    assert_eq!(detached["previous"]["hash"], target);
    // No branch holds this commit, but it came from the remote.
    let resume = change(&detached, "resume", &json!("device"), &json!(target));
    f.apply(&resume, "applied").await;
}

#[tokio::test]
async fn an_unknown_distance_never_allows_an_unrelated_install() {
    let f = Fixture::checkout(true, true);
    git(&f.remote, &["checkout", "-q", "--orphan", "fresh"]);
    f.publish("3.0", &[]);
    git(&f.remote, &["branch", "-f", "release/main", "fresh"]);
    let report = f.check().await;
    assert_eq!(report["state"], "available");
    assert!(report["pending_count"].is_null());
    f.apply(&install(&report), "diverged").await;
    assert_eq!(f.head(), report["head"]);
}

#[tokio::test]
async fn a_branch_with_missing_or_wrong_settings_follows_its_remote_branch_again() {
    for broken in ["none", "remote", "narrow", "two", "same"] {
        let f = Fixture::writable();
        git(&f.remote, &["branch", "-m", "device"]);
        git(&f.repo, &["fetch", "-q", "--prune", "mirror"]);
        git(&f.repo, &["branch", "-u", "mirror/device"]);
        let key = "remote.mirror.fetch";
        match broken {
            "none" => {
                git(&f.repo, &["branch", "--unset-upstream"]);
            }
            "remote" => {
                git(&f.repo, &["config", "--unset", "branch.device.merge"]);
            }
            "two" => {
                let extra = ["config", "--add", "branch.device.merge", "refs/heads/x"];
                git(&f.repo, &extra);
            }
            _ => {
                git(&f.remote, &["branch", "other"]);
                let narrow = "+refs/heads/other:refs/remotes/mirror/other";
                git(&f.repo, &["config", key, narrow]);
            }
        }
        let target = f.publish("1.1", &[]);
        let report = f.check().await;
        assert_eq!(report["upstream"], "mirror/device", "{broken}");
        let action = if broken == "same" {
            "switch"
        } else {
            "install"
        };
        let body = change(&report, action, &json!("mirror/device"), &json!(target));
        f.apply(&body, "applied").await;
        let report = f.local().await;
        assert_eq!(report["state"], "current", "{broken}");
        assert_eq!(report["upstream"], "mirror/device");
        f.publish("1.2", &[]);
        git(&f.repo, &["fetch", "-q", "mirror"]);
        assert_eq!(f.local().await["state"], "available", "{broken}");
    }
}

#[tokio::test]
async fn a_stale_remote_branch_gives_way_to_a_new_name_but_a_local_one_never_does() {
    let f = Fixture::writable();
    git(&f.repo, &["update-ref", "refs/remotes/mirror/dev", "HEAD"]);
    git(&f.remote, &["switch", "-qc", "dev/x"]);
    let target = f.publish("2.0", &[]);
    let report = f.check().await;
    let body = change(&report, "switch", &json!("mirror/dev/x"), &json!(target));
    assert_eq!(f.apply(&body, "applied").await["branch"], "dev/x");
    assert_eq!(f.check().await["upstream"], "mirror/dev/x");

    git(&f.repo, &["switch", "-q", "device"]);
    git(&f.repo, &["branch", "-D", "dev/x"]);
    git(&f.repo, &["branch", "dev"]);
    let report = f.check().await;
    let body = change(&report, "switch", &json!("mirror/dev/x"), &json!(target));
    assert_eq!(f.apply(&body, "failed").await["branch"], "device");
    git(&f.repo, &["rev-parse", "refs/heads/dev"]);
}

#[tokio::test]
async fn recovery_actions_preserve_the_checkout_and_check_targets() {
    let f = Fixture::writable();
    let report = f.local().await;
    let head = &report["head"];
    f.apply(
        &change(&report, "recover", &json!("carrot-official/../topic"), head),
        "conflict",
    )
    .await;
    git(&f.repo, &["branch", "temporary"]);
    git(&f.repo, &["switch", "-q", "temporary"]);
    write(f.repo.join("only-here"), "draft");
    git(&f.repo, &["add", "only-here"]);
    git(&f.repo, &["commit", "-qm", "draft"]);
    let own = f.head();
    git(&f.repo, &["switch", "-q", "device"]);
    git(
        &f.repo,
        &[
            "worktree",
            "add",
            "-qb",
            "occupied",
            f.root.join("second").to_str().unwrap(),
        ],
    );
    let cleanup = || change(&report, "cleanup", &Value::Null, head);
    let offline = f.root.join("offline");
    fs::rename(&f.remote, &offline).unwrap();
    let failure = send(&f.app, apply::post(&cleanup()), StatusCode::OK).await;
    assert!(!matches!(
        failure["outcome"].as_str(),
        Some("applied" | "unchanged")
    ));
    assert_eq!(git(&f.repo, &["rev-parse", "temporary"]), own);
    write(f.repo.join("openpilot/common/version.h"), "edited");
    let repair = change(&report, "repair", &Value::Null, head);
    f.apply(&agree(&repair), "unchanged").await;
    assert!(f.clean());
    fs::rename(offline, &f.remote).unwrap();
    f.apply(&cleanup(), "unchanged").await;
    assert_eq!(
        git(
            &f.repo,
            &["rev-parse", &format!("refs/carrot/sync/{own}/temporary")]
        ),
        own
    );
    assert_eq!(
        git(&f.repo, &["rev-parse", "occupied"]),
        head.as_str().unwrap()
    );
    assert!(!git(&f.repo, &["branch", "--list"]).contains("temporary"));
}
