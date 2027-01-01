use crate::models::{GitBranchStatus, GitBranchStatusState as State};
use std::{
    fs, io,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread::{self, JoinHandle},
    time::Duration,
};

pub trait GitCommands {
    fn run(&mut self, repo: &Path, args: &[&str], timeout: Duration) -> GitOutput;
}

#[derive(Clone, Debug, Default, serde::Deserialize, serde::Serialize)]
pub struct GitOutput {
    pub code: i32,
    pub stdout: String,
}

fn trim(value: &str) -> &str {
    value.trim_matches(openpilot_startup_ui::text::whitespace)
}

#[must_use]
pub fn find_git_root(start: &Path) -> Option<PathBuf> {
    let start = std::path::absolute(start).ok()?;
    start
        .ancestors()
        .filter_map(|path| fs::canonicalize(path).ok())
        .find(|path| path.join(".git").exists())
}

#[must_use]
pub fn resolve_git_dir(repo: &Path) -> Option<PathBuf> {
    let path = repo.join(".git");
    if path.is_dir() {
        return Some(path);
    }
    let bytes = fs::read(path).ok()?;
    let text = String::from_utf8_lossy(&bytes);
    let text = trim(&text);
    if !text.get(..7)?.eq_ignore_ascii_case("gitdir:") {
        return None;
    }
    let target = Path::new(trim(&text[7..]));
    Some(if target.is_absolute() {
        target.to_owned()
    } else {
        repo.join(target)
    })
}

#[must_use]
pub fn read_head_branch(repo: &Path) -> Option<String> {
    let bytes = fs::read(resolve_git_dir(repo)?.join("HEAD")).ok()?;
    let text = String::from_utf8_lossy(&bytes);
    let text = trim(&text);
    if let Some(branch) = text.strip_prefix("ref: refs/heads/") {
        return Some(branch.into());
    }
    (!text.is_empty()).then(|| text.chars().take(12).collect())
}

fn status(branch: impl Into<String>, state: State, detail: impl Into<String>) -> GitBranchStatus {
    GitBranchStatus {
        branch: branch.into(),
        state,
        detail: detail.into(),
    }
}

pub fn read_git_status(
    repo: Option<&Path>,
    commands: &mut impl GitCommands,
    timeout: Duration,
) -> GitBranchStatus {
    let Some(repo) = repo else {
        return status("git", State::Unknown, "저장소 없음");
    };
    let output = commands.run(repo, &["branch", "--show-current"], Duration::from_secs(1));
    let branch = trim(&output.stdout);
    if output.code != 0 || branch.is_empty() {
        return status(
            read_head_branch(repo).unwrap_or_else(|| "HEAD".into()),
            State::Unknown,
            "브렌치 아님",
        );
    }
    let Some((remote, remote_branch)) = tracking_branch(repo, branch, commands) else {
        return status(branch, State::Missing, "원격 설정 없음");
    };
    let listed = commands.run(
        repo,
        &[
            "ls-remote",
            "--exit-code",
            "--heads",
            &remote,
            &remote_branch,
        ],
        timeout,
    );
    match listed.code {
        0 => (),
        2 => return status(branch, State::Missing, "원격에서 삭제됨"),
        _ => return status(branch, State::Unknown, "원격 확인 실패"),
    }
    let head = format!("refs/heads/{remote_branch}");
    let tip = listed
        .stdout
        .lines()
        .filter_map(|line| line.split_once('\t'))
        .find(|(_, reference)| trim(reference) == head)
        .map(|(commit, _)| commit);
    match behind_count(repo, &remote, &remote_branch, tip, commands, timeout) {
        Some(count) if count > 0 => status(branch, State::Pull, format!("git pull 가능 +{count}")),
        Some(_) => status(branch, State::Ok, ""),
        None => status(branch, State::Unknown, "pull 확인 실패"),
    }
}

fn tracking_branch(
    repo: &Path,
    branch: &str,
    commands: &mut impl GitCommands,
) -> Option<(String, String)> {
    let output = commands.run(repo, &["remote"], Duration::from_secs(1));
    if output.code != 0 {
        return None;
    }
    let remotes: Vec<_> = output
        .stdout
        .lines()
        .map(trim)
        .filter(|value| !value.is_empty())
        .collect();
    if remotes.is_empty() {
        return None;
    }
    let upstream = commands.run(
        repo,
        &[
            "for-each-ref",
            "--format=%(upstream:short)",
            &format!("refs/heads/{branch}"),
        ],
        Duration::from_secs(1),
    );
    if upstream.code == 0 {
        let upstream = trim(&upstream.stdout);
        let mut ordered = remotes.clone();
        ordered.sort_by_key(|value| std::cmp::Reverse(value.chars().count()));
        for remote in ordered {
            if let Some(remote_branch) = upstream
                .strip_prefix(&format!("{remote}/"))
                .filter(|value| !value.is_empty())
            {
                return Some((remote.into(), remote_branch.into()));
            }
        }
    }
    Some((
        remotes
            .iter()
            .find(|value| **value == "origin")
            .unwrap_or(&remotes[0])
            .to_string(),
        branch.into(),
    ))
}

/// carrot-server's shallow-clone rule (git_config/shallow.rs): a tip not here
/// yet is fetched at --depth=1. Without depth a tip that merged another line
/// brings that line's whole history (GBs on 12-15), cut at the time limit and
/// started over every minute. A tip already here is fetched without depth,
/// which would cut its history.
fn new_tip_on_shallow_clone(
    repo: &Path,
    tip: Option<&str>,
    commands: &mut impl GitCommands,
) -> bool {
    let local = Duration::from_secs(1);
    let shallow = commands.run(repo, &["rev-parse", "--is-shallow-repository"], local);
    trim(&shallow.stdout) == "true"
        && tip.is_none_or(|tip| commands.run(repo, &["cat-file", "-e", tip], local).code != 0)
}

fn behind_count(
    repo: &Path,
    remote: &str,
    branch: &str,
    tip: Option<&str>,
    commands: &mut impl GitCommands,
    timeout: Duration,
) -> Option<i64> {
    let tracking = format!("refs/remotes/{remote}/{branch}");
    let known = commands.run(
        repo,
        &["rev-parse", "--verify", "--quiet", &tracking],
        Duration::from_secs(1),
    );
    // A fetch writes into .git also without news, and then the comma's own
    // updater does not install the version it prepared (git_status/read.rs).
    if tip != Some(trim(&known.stdout)) {
        let refspec = format!("+refs/heads/{branch}:{tracking}");
        let mut fetch = vec!["fetch", "--quiet", "--prune"];
        if new_tip_on_shallow_clone(repo, tip, commands) {
            fetch.extend(["--no-tags", "--depth=1"]);
        }
        fetch.extend([remote, refspec.as_str()]);
        if commands.run(repo, &fetch, timeout).code != 0 {
            return None;
        }
    }
    let result = commands.run(
        repo,
        &["rev-list", "--count", &format!("HEAD..{tracking}")],
        Duration::from_secs(1),
    );
    if result.code != 0 {
        return None;
    }
    trim(&result.stdout)
        .parse::<i64>()
        .ok()
        .map(|count| count.max(0))
}

pub struct GitBranchStatusProvider {
    repo: Option<PathBuf>,
    interval: f64,
    timeout: Duration,
    remote_enabled: bool,
    next: f64,
    status: Arc<Mutex<GitBranchStatus>>,
    closed: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
}

impl GitBranchStatusProvider {
    #[must_use]
    pub fn new(start: &Path, interval: f64, timeout: f64, remote_enabled: bool) -> Self {
        let repo = find_git_root(start);
        let branch = repo
            .as_deref()
            .and_then(read_head_branch)
            .filter(|value| !value.is_empty())
            .unwrap_or_else(|| "git".into());
        let detail = if repo.is_none() {
            "저장소 없음"
        } else if remote_enabled {
            "확인 중"
        } else {
            ""
        };
        Self {
            repo,
            interval: interval.max(5.0),
            timeout: Duration::from_secs_f64(timeout.max(0.5)),
            remote_enabled,
            next: 0.0,
            status: Arc::new(Mutex::new(status(branch, State::Unknown, detail))),
            closed: Arc::new(AtomicBool::new(false)),
            worker: None,
        }
    }

    /// # Errors
    /// Returns OS worker creation errors or a completed worker panic.
    pub fn status(&mut self, now: f64) -> io::Result<GitBranchStatus> {
        if self.worker.as_ref().is_some_and(JoinHandle::is_finished) {
            self.join()?;
        }
        if self.remote_enabled
            && !self.closed.load(Ordering::Acquire)
            && self.repo.is_some()
            && now >= self.next
            && self.worker.is_none()
        {
            self.next = now + self.interval;
            let repo = self.repo.clone();
            let timeout = self.timeout;
            let shared = Arc::clone(&self.status);
            let closed = Arc::clone(&self.closed);
            self.worker = Some(
                thread::Builder::new()
                    .name("cluster-git-status".into())
                    .spawn(move || {
                        #[cfg(feature = "device")]
                        {
                            use openpilot_ui_application::scheduling::{Native, Platform};
                            let _ = Native { root: "/".into() }.set_other(0);
                        }
                        let mut commands = super::git_command::NativeGitCommands::new(closed);
                        let next = read_git_status(repo.as_deref(), &mut commands, timeout);
                        *shared
                            .lock()
                            .unwrap_or_else(std::sync::PoisonError::into_inner) = next;
                    })?,
            );
        }
        Ok(self
            .status
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone())
    }

    fn join(&mut self) -> io::Result<()> {
        if let Some(worker) = self.worker.take() {
            worker
                .join()
                .map_err(|_| io::Error::other("git status worker panicked"))?;
        }
        Ok(())
    }

    /// # Errors
    /// Returns a worker panic after cancelling any owned Git command and joining.
    pub fn close(&mut self) -> io::Result<()> {
        self.closed.store(true, Ordering::Release);
        self.join()
    }
}

impl Drop for GitBranchStatusProvider {
    fn drop(&mut self) {
        let _ = self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::process::{Command, Output};

    /// Git without the user's configuration.
    fn command(repo: &Path, args: &[&str]) -> Output {
        Command::new("git")
            .arg("-C")
            .arg(repo)
            .args(args)
            .env("GIT_CONFIG_GLOBAL", "/dev/null")
            .env("GIT_CONFIG_NOSYSTEM", "1")
            .env("GIT_TERMINAL_PROMPT", "0")
            .env("GIT_AUTHOR_NAME", "cluster test")
            .env("GIT_AUTHOR_EMAIL", "test@example.invalid")
            .env("GIT_COMMITTER_NAME", "cluster test")
            .env("GIT_COMMITTER_EMAIL", "test@example.invalid")
            .output()
            .unwrap()
    }

    fn git(repo: &Path, args: &[&str]) -> String {
        let output = command(repo, args);
        let error = String::from_utf8_lossy(&output.stderr);
        assert!(output.status.success(), "git {args:?}: {error}");
        String::from_utf8_lossy(&output.stdout).trim().to_owned()
    }

    struct Isolated;
    impl GitCommands for Isolated {
        fn run(&mut self, repo: &Path, args: &[&str], _: Duration) -> GitOutput {
            let output = command(repo, args);
            GitOutput {
                code: output.status.code().unwrap_or(-1),
                stdout: String::from_utf8_lossy(&output.stdout).into(),
            }
        }
    }

    fn commit(seed: &Path, name: &str) {
        fs::write(seed.join(format!("{name}.txt")), name).unwrap();
        git(seed, &["add", "."]);
        git(seed, &["commit", "-qm", name]);
    }

    #[test]
    fn a_shallow_clone_checks_a_merged_tip_without_its_line() {
        // carrot-server git_config/shallow.rs `merged_layout` (12-15): the
        // remote merged a line forked below the device's cut.
        let root = tempfile::tempdir().unwrap();
        let (seed, remote) = (root.path().join("seed"), root.path().join("origin.git"));
        let (shallow, full) = (root.path().join("shallow"), root.path().join("full"));
        fs::create_dir(&seed).unwrap();
        git(&seed, &["init", "-q", "-b", "carrot-wip"]);
        commit(&seed, "base");
        git(&seed, &["branch", "side"]);
        commit(&seed, "cut");
        let path = |repo: &Path| repo.to_str().unwrap().to_owned();
        git(&seed, &["clone", "-q", "--bare", ".", &path(&remote)]);
        let url = format!("file://{}", path(&remote));
        git(
            root.path(),
            &["clone", "-q", "--depth=1", &url, &path(&shallow)],
        );
        git(root.path(), &["clone", "-q", &url, &path(&full)]);
        git(&seed, &["checkout", "-q", "side"]);
        for index in 0..5 {
            commit(&seed, &format!("side{index}"));
        }
        git(&seed, &["checkout", "-q", "carrot-wip"]);
        git(
            &seed,
            &["merge", "-q", "--no-ff", "-m", "merge side", "side"],
        );
        git(&seed, &["push", "-q", &path(&remote), "--all"]);
        let line = ["side~1", "side~4"].map(|name| git(&seed, &["rev-parse", name]));
        let here = |repo: &Path| {
            line.iter()
                .map(|commit| command(repo, &["cat-file", "-e", commit]).status.success())
                .collect::<Vec<_>>()
        };

        let timeout = Duration::from_secs(4);
        // The second check finds the tip here and fetches nothing.
        for _ in 0..2 {
            let status = read_git_status(Some(&shallow), &mut Isolated, timeout);
            assert_eq!(status.state, State::Pull, "{}", status.detail);
            assert_eq!(here(&shallow), [false, false]);
        }
        // A full clone keeps the complete fetch and the exact count.
        let status = read_git_status(Some(&full), &mut Isolated, timeout);
        assert_eq!(status.detail, "git pull 가능 +6");
        assert_eq!(here(&full), [true, true]);
    }

    /// seed/ with `commits` on carrot-wip and its bare copy origin.git, as a
    /// file:// URL (a local path would ignore --depth).
    fn origin(root: &Path, commits: &[&str]) -> String {
        let seed = root.join("seed");
        fs::create_dir(&seed).unwrap();
        git(&seed, &["init", "-q", "-b", "carrot-wip"]);
        for name in commits {
            commit(&seed, name);
        }
        git(root, &["clone", "-q", "--bare", "seed", "origin.git"]);
        format!("file://{}", root.join("origin.git").display())
    }

    #[test]
    fn an_up_to_date_shallow_clone_keeps_its_history() {
        // The tip is here, so nothing is fetched: --depth=1 would cut the clone
        // to that one commit, and any fetch writes into .git.
        let root = tempfile::tempdir().unwrap();
        let root = root.path();
        let url = origin(root, &["one", "two", "three"]);
        git(root, &["clone", "-q", "--depth=2", &url, "clone"]);
        let clone = root.join("clone");
        let status = read_git_status(Some(&clone), &mut Isolated, Duration::from_secs(4));
        assert_eq!(status.state, State::Ok, "{}", status.detail);
        assert_eq!(git(&clone, &["rev-list", "--count", "HEAD"]), "2");
        assert!(!clone.join(".git/FETCH_HEAD").exists());
    }

    #[test]
    fn a_fetch_cut_at_the_time_limit_leaves_no_shallow_lock() {
        // A --depth=1 fetch holds .git/shallow.lock until its pack is in;
        // killed there by SIGKILL, it left the lock and every later depth-1
        // fetch failed on it.
        let root = tempfile::tempdir().unwrap();
        let root = root.path();
        let url = origin(root, &["one", "two"]);
        git(root, &["clone", "-q", "--depth=1", &url, "clone"]);
        commit(&root.join("seed"), "three");
        git(&root.join("seed"), &["push", "-q", &url, "carrot-wip"]);
        // The server sends the new shallow boundary, then stalls before the pack.
        let clone = root.join("clone");
        let stall = "git -c 'uploadpack.packObjectsHook=sleep 30;' upload-pack";
        git(&clone, &["config", "remote.origin.uploadpack", stall]);
        let timeout = Duration::from_secs(2);
        let started = std::time::Instant::now();
        let mut commands = crate::monitors::NativeGitCommands::new(Arc::default());
        let status = read_git_status(Some(&clone), &mut commands, timeout);
        assert_eq!(status.detail, "pull 확인 실패");
        assert!(started.elapsed() >= timeout, "the fetch ended early");
        assert!(!clone.join(".git/shallow.lock").exists());
    }
}
