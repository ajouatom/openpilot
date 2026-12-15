//! The 6999 Git actions on a depth-1 device clone like /data/openpilot, over
//! file:// only. Fetched without depth, every branch or a line merged into the
//! tracked one came with its whole history, past the time limits on a device
//! (12-15: test01 merging pin's line).
use super::{native_action, pull};
use crate::{config::Config, Value};
use std::{
    collections::BTreeSet,
    fs::{self, File},
    path::{Path, PathBuf},
    process::Command,
};

/// `git` without the user's configuration, as the test identity.
fn git(repo: &Path, args: &[&str]) -> String {
    let output = Command::new("git")
        .env("GIT_CONFIG_GLOBAL", "/dev/null")
        .env("GIT_CONFIG_NOSYSTEM", "1")
        .env("GIT_AUTHOR_NAME", "6999 test")
        .env("GIT_AUTHOR_EMAIL", "test@example.invalid")
        .env("GIT_COMMITTER_NAME", "6999 test")
        .env("GIT_COMMITTER_EMAIL", "test@example.invalid")
        .arg("-C")
        .arg(repo)
        .args(args)
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "git {args:?}: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8_lossy(&output.stdout).trim().to_owned()
}

fn commit(seed: &Path, name: &str) {
    fs::write(seed.join(format!("{name}.txt")), format!("{name}\n")).unwrap();
    git(seed, &["add", "-A"]);
    git(seed, &["commit", "-qm", name]);
}

fn text(path: &Path) -> &str {
    path.to_str().unwrap()
}

struct Device {
    _root: tempfile::TempDir,
    seed: PathBuf,
    remote: PathBuf,
    config: Config,
    lock: File,
}

impl Device {
    fn path(&self) -> &Path {
        &self.config.repository
    }

    fn head(&self) -> String {
        git(self.path(), &["rev-parse", "HEAD"])
    }

    /// The seed's `revision` was downloaded to the device.
    fn has(&self, revision: &str) -> bool {
        let commit = git(&self.seed, &["rev-parse", revision]);
        Command::new("git")
            .arg("-C")
            .arg(self.path())
            .args(["cat-file", "-e", &commit])
            .status()
            .unwrap()
            .success()
    }

    fn remote_refs(&self) -> String {
        git(
            self.path(),
            &["for-each-ref", "--format=%(refname)", "refs/remotes"],
        )
    }
}

/// A depth-1 device on carrot-wip with the device's two fetch refspecs. Its
/// remote then merged "side", forked below the device's cut, into carrot-wip
/// (test01 merging pin's line) and moved "foreign", a branch with its own
/// history (the remote's other branches).
fn device() -> Device {
    let root = tempfile::tempdir().unwrap();
    let seed = root.path().join("seed");
    let remote = root.path().join("origin.git");
    let device = root.path().join("device");
    fs::create_dir(&seed).unwrap();
    git(&seed, &["init", "-q", "-b", "carrot-wip"]);
    commit(&seed, "base");
    git(&seed, &["branch", "side"]);
    commit(&seed, "cut");
    git(&seed, &["checkout", "-q", "--orphan", "foreign"]);
    git(&seed, &["rm", "-rqf", "."]);
    commit(&seed, "foreign");
    git(&seed, &["checkout", "-q", "carrot-wip"]);
    git(
        &seed,
        &["clone", "-q", "--bare", text(&seed), text(&remote)],
    );
    let url = format!("file://{}", remote.display());
    git(
        &seed,
        &[
            "clone",
            "-q",
            "--depth=1",
            "--branch",
            "carrot-wip",
            &url,
            text(&device),
        ],
    );
    let key = "remote.origin.fetch";
    let pinned = "+refs/heads/carrot-wip:refs/remotes/origin/carrot-wip";
    git(&device, &["config", "--replace-all", key, pinned]);
    git(
        &device,
        &[
            "config",
            "--add",
            key,
            "+refs/heads/*:refs/remotes/origin/*",
        ],
    );
    commit(&seed, "next");
    git(&seed, &["checkout", "-q", "side"]);
    for index in 0..5 {
        commit(&seed, &format!("side{index}"));
    }
    git(&seed, &["checkout", "-q", "carrot-wip"]);
    git(
        &seed,
        &["merge", "-q", "--no-ff", "-m", "merge side", "side"],
    );
    git(&seed, &["checkout", "-q", "foreign"]);
    commit(&seed, "foreign-next");
    git(&seed, &["checkout", "-q", "carrot-wip"]);
    git(&seed, &["push", "-q", text(&remote), "--all"]);
    // rust/bin/openpilot-runtime-install on a device built by device_build.sh.
    let helper = device.join("rust/bin/openpilot-runtime-install");
    fs::create_dir_all(helper.parent().unwrap()).unwrap();
    let script = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/device_stage_update.sh");
    fs::copy(script, &helper).unwrap();
    let executable = std::env::current_exe().unwrap();
    let config = Config {
        web: root.path().join("web"),
        launcher: executable
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .join("openpilot-process-child"),
        data: root.path().join("data"),
        params: root.path().join("params"),
        tmux_log: root.path().join("tmux.log"),
        repository: device,
    };
    let lock = File::create(root.path().join("lock")).unwrap();
    Device {
        _root: root,
        seed,
        remote,
        config,
        lock,
    }
}

fn names(listed: &Value) -> BTreeSet<String> {
    assert!(listed.get("ok").truth(), "{}", listed.encode().unwrap());
    let Value::Array(items) = listed.get("branches") else {
        panic!("no branch list: {}", listed.encode().unwrap());
    };
    items
        .iter()
        .map(|item| {
            let kind = item.get("kind").string().unwrap();
            format!("{kind} {}", item.get("name").string().unwrap())
        })
        .collect()
}

#[test]
fn a_pull_on_a_shallow_clone_takes_the_merged_tip_at_depth_one() {
    // What the pull fetched until now: the merged line's whole history.
    let before = device();
    let target = "+refs/heads/carrot-wip:refs/remotes/origin/carrot-wip";
    let fetch = [
        "fetch",
        "--prune",
        "--no-recurse-submodules",
        "origin",
        target,
    ];
    git(before.path(), &fetch);
    assert!(before.has("side~4"));

    let device = device();
    assert_eq!(pull(&device.config, &device.lock).unwrap(), 0);
    assert_eq!(
        device.head(),
        git(&device.seed, &["rev-parse", "carrot-wip"])
    );
    let upstream = git(device.path(), &["rev-parse", "--abbrev-ref", "@{upstream}"]);
    assert_eq!(upstream, "origin/carrot-wip");
    for revision in ["side~1", "side~4", "foreign"] {
        assert!(!device.has(revision), "the pull downloaded {revision}");
    }
}

#[test]
fn sync_commit_and_branch_changes_on_a_shallow_clone_fetch_only_what_they_stage() {
    // What they fetched until now: every branch with its whole history.
    let before = device();
    git(before.path(), &["fetch", "origin", "--prune"]);
    assert!(before.has("side~4") && before.has("foreign~1"));

    for (action, value, branch) in [
        ("__fetch-native", None, None),
        ("__stage-commit", Some("HEAD"), None),
        ("__stage-checkout", Some("origin/foreign"), Some("foreign")),
        ("__stage-reset-repo", Some("side"), Some("side")),
    ] {
        let device = device();
        let head = device.head();
        let code = native_action(&device.config, action, value, &device.lock).unwrap();
        assert_eq!(code, 0, "{action}");
        let tracked = git(
            device.path(),
            &["rev-parse", "refs/remotes/origin/carrot-wip"],
        );
        assert_eq!(
            tracked,
            git(&device.seed, &["rev-parse", "carrot-wip"]),
            "{action}"
        );
        if let Some(branch) = branch {
            assert_eq!(
                device.head(),
                git(&device.seed, &["rev-parse", branch]),
                "{action}"
            );
            assert_eq!(git(device.path(), &["branch", "--show-current"]), branch);
        } else {
            assert_eq!(device.head(), head, "{action}");
        }
        // Tips at depth 1: the merged line and foreign's history stay behind.
        for revision in ["side~1", "side~4", "foreign~1"] {
            assert!(!device.has(revision), "{action} downloaded {revision}");
        }
        assert_eq!(device.has("foreign"), branch == Some("foreign"), "{action}");
    }
}

#[test]
fn the_branch_list_on_a_shallow_clone_asks_the_server_and_downloads_nothing() {
    let device = device();
    let refs = device.remote_refs();
    let listed = super::super::branches(&device.config).unwrap();
    let expected = [
        "local carrot-wip",
        "remote origin/carrot-wip",
        "remote origin/foreign",
        "remote origin/side",
    ];
    assert_eq!(names(&listed), expected.map(String::from).into());
    assert!(listed.get("current").text_eq("carrot-wip"));
    assert_eq!(device.remote_refs(), refs);
    assert!(!device.has("carrot-wip") && !device.has("foreign"));
    // A server that cannot be asked is an error, not an empty list.
    let gone = ["remote", "set-url", "origin", "file:///nonexistent.git"];
    git(device.path(), &gone);
    let failed = super::super::branches(&device.config).unwrap();
    assert!(!failed.get("ok").truth());
}

#[test]
fn a_full_clone_keeps_fetching_every_branch() {
    let device = device();
    let full = device.path().with_file_name("full");
    let url = format!("file://{}", device.remote.display());
    git(&device.seed, &["clone", "-q", &url, text(&full)]);
    let config = Config {
        repository: full.clone(),
        ..device.config.clone()
    };
    let advance = |branch: &str| {
        git(&device.seed, &["checkout", "-q", branch]);
        commit(&device.seed, &format!("{branch}-last"));
        git(&device.seed, &["push", "-q", text(&device.remote), branch]);
        git(&device.seed, &["rev-parse", branch])
    };
    // git_sync: still `git fetch origin --prune`, every branch.
    let tip = advance("foreign");
    let code = native_action(&config, "__fetch-native", None, &device.lock).unwrap();
    assert_eq!(code, 0);
    assert_eq!(git(&full, &["rev-parse", "origin/foreign"]), tip);
    // git_branches: still `git fetch --all --prune`, then the fetched refs.
    let tip = advance("side");
    let listed = super::super::branches(&config).unwrap();
    assert!(names(&listed).contains("remote origin/side"));
    assert_eq!(git(&full, &["rev-parse", "origin/side"]), tip);
}
