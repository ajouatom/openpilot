//! Shallow-clone fetches from joongyu01/carrot-wip-dev
//! server/services/git_config.py (fetch_all_commands, shallow_remote_refs,
//! fetch_branch_commands).
//!
//! Why: on 12-08 a depth-1 device timed out (180 s) fetching every branch,
//! even with the foreign heads at --depth=1: their tips were 210 MB. On a
//! shallow clone nothing foreign is downloaded: a fetch-all brings only the
//! upstreams of the local branches, the branch list comes from ls-remote and
//! a checkout fetches its one branch. On 12-15 the tracked upstream had merged
//! another line (pin's), and fetched without depth that line's whole history
//! (GBs) came along: every pull timed out. A commit not here yet is fetched at
//! --depth=1, and the pull moves the branch onto it
//! (rust/tools/device_stage_update.sh).
//!
//! A full clone follows the same rule without the depth: after every update
//! device_cleanup.sh drops all branches but the current one and the one used
//! before it, so a fetch of every branch downloads them again (1.4 GB on 12-21,
//! past the limit).
//!
//! A depth-1 fetch takes no tags: Git adds every tag whose commit is here, each
//! at depth 1, and the prebuilt-* tags made 123 MB into 1.4 GB (12-21).
//!
//! carrot-recovery compiles this file into its own git_config (`#[path]`) so
//! the 6999 fetches the same; it relies only on what both have:
//! commands::run, Deadline, Failure and Repository.
use super::{
    commands::{self, Deadline},
    Failure, Repository,
};

/// Runs `git <args>`: Ok((exit code, trimmed stdout)) when the code is one of
/// the allowed ones, else Err with the command's output or why it could not
/// run (the text of Python's GitConfigError).
type Git<'a> = dyn FnMut(&[&str], &[i32]) -> Result<(i32, String), String> + 'a;

/// git_config.py `_git`: 30 s per query, under the caller's repository lock.
fn runner<'a>(
    repository: &'a Repository<'a>,
) -> impl FnMut(&[&str], &[i32]) -> Result<(i32, String), String> + 'a {
    move |args, allowed| match commands::run(repository, args, Deadline::Integer(30)) {
        Ok(result) if allowed.contains(&result.code) => Ok((result.code, result.stdout)),
        Ok(result) => {
            let output = [result.stdout, result.stderr]
                .into_iter()
                .filter(|text| !text.is_empty())
                .collect::<Vec<_>>()
                .join("\n");
            Err(if output.is_empty() {
                let name = args.first().copied().unwrap_or("");
                format!("git {name} failed ({})", result.code)
            } else {
                output
            })
        }
        Err(Failure::Caught(message)) => Err(message),
        Err(Failure::Boundary(error)) => Err(error.to_string()),
    }
}

fn query(git: &mut Git<'_>, args: &[&str]) -> Result<String, String> {
    git(args, &[0]).map(|(_, stdout)| stdout)
}

fn is_shallow(git: &mut Git<'_>) -> Result<bool, String> {
    Ok(query(git, &["rev-parse", "--is-shallow-repository"])? == "true")
}

/// `commit` is not in this clone yet. `cat-file -e`: 0 present, 1 missing.
fn missing(git: &mut Git<'_>, commit: &str) -> Result<bool, String> {
    Ok(git(&["cat-file", "-e", commit], &[0, 1])?.0 != 0)
}

/// (branch, commit) of the remote's heads, in the order the server lists them.
fn remote_heads(
    git: &mut Git<'_>,
    remote: &str,
    pattern: Option<&str>,
) -> Result<Vec<(String, String)>, String> {
    let mut args = vec!["ls-remote", "--heads", remote];
    args.extend(pattern);
    Ok(query(git, &args)?
        .lines()
        .filter_map(|line| line.split_once('\t'))
        .map(|(commit, reference)| {
            let branch = reference.strip_prefix("refs/heads/").unwrap_or(reference);
            (branch.to_owned(), commit.to_owned())
        })
        .collect())
}

/// Ends by itself when less than 1 kB/s comes for 2 min. The callers can then give
/// a slow line its time: a branch that is new here is 265 MB, 221 s at 1.2 MB/s.
const FETCH: [&str; 6] = [
    "git",
    "-c",
    "http.lowSpeedLimit=1000",
    "-c",
    "http.lowSpeedTime=120",
    "fetch",
];

fn step(parts: &[&str]) -> Vec<String> {
    parts.iter().map(|part| (*part).to_owned()).collect()
}

/// The git command(s) replacing `command`, a fetch of every branch of `--all`
/// or of the named remotes.
///
/// Only the upstreams of all local branches are fetched. Shallow clone: a tip
/// not here yet at --depth=1 and one already here without depth (nothing to
/// download, and a depth-1 fetch would cut its history); a full clone never
/// uses a depth. With --prune, `git remote prune` then drops stale
/// remote-tracking refs without a download. Err when Git cannot be queried.
fn fetch_all_steps(git: &mut Git<'_>, command: &[&str]) -> Result<Vec<Vec<String>>, String> {
    let shallow = is_shallow(git)?;
    let arguments = command.get(2..).unwrap_or_default();
    let flags: Vec<&str> = arguments
        .iter()
        .copied()
        // The depth goes after the flags, so a `--` ending them cannot stay.
        .filter(|argument| argument.starts_with('-') && !["--all", "--"].contains(argument))
        .collect();
    let remotes: Vec<String> = if command.contains(&"--all") {
        query(git, &["remote"])?
            .split_whitespace()
            .map(str::to_owned)
            .collect()
    } else {
        arguments
            .iter()
            .filter(|argument| !argument.starts_with('-'))
            .map(|argument| (*argument).to_owned())
            .collect()
    };
    // All local branches, not only HEAD's: switching back to one stages its
    // remote-tracking branch (device_stage_update.sh), so each is kept current.
    let mut tracked: Vec<(String, Vec<String>)> = remotes
        .into_iter()
        .map(|remote| (remote, Vec::new()))
        .collect();
    let upstreams = query(
        git,
        &[
            "for-each-ref",
            "--format=%(upstream:remotename)\t%(upstream:remoteref)",
            "refs/heads",
        ],
    )?;
    for line in upstreams.lines() {
        let (remote, reference) = line.split_once('\t').unwrap_or((line, ""));
        let Some(name) = reference.strip_prefix("refs/heads/") else {
            continue;
        };
        if let Some((_, names)) = tracked.iter_mut().find(|(known, _)| known == remote) {
            if !names.iter().any(|known| known == name) {
                names.push(name.to_owned());
            }
        }
    }
    let mut steps = Vec::new();
    for (remote, names) in tracked {
        let heads = if names.is_empty() {
            Vec::new()
        } else {
            remote_heads(git, &remote, None)?
        };
        // A deleted upstream is skipped (prune drops its ref). Without depth a
        // new tip that merged another line brings that line's whole history.
        let (mut here, mut new) = (Vec::new(), Vec::new());
        for name in &names {
            if let Some((_, commit)) = heads.iter().find(|(head, _)| head == name) {
                if shallow && missing(git, commit)? {
                    new.push(name);
                } else {
                    here.push(name);
                }
            }
        }
        for (names, depth) in [(here, None), (new, Some("--depth=1"))] {
            if names.is_empty() {
                continue;
            }
            let mut fetch = step(&FETCH);
            fetch.extend(flags.iter().map(|flag| (*flag).to_owned()));
            if let Some(depth) = depth {
                if !flags.contains(&"--no-tags") {
                    fetch.push("--no-tags".into());
                }
                fetch.push(depth.to_owned());
            }
            fetch.push(remote.clone());
            fetch.extend(
                names
                    .iter()
                    .map(|name| format!("+refs/heads/{name}:refs/remotes/{remote}/{name}")),
            );
            steps.push(fetch);
        }
        if flags.contains(&"--prune") {
            steps.push(step(&["git", "remote", "prune", remote.as_str()]));
        }
    }
    Ok(steps)
}

/// (exit code, output) listing every head of every remote from ls-remote,
/// formatted like `for-each-ref --format=%(refname:short) refs/remotes`
/// ("origin/<name>"), so the branch list downloads nothing. A remote that
/// cannot be asked does not hide the others; the code is 1 when none answers.
fn remote_refs(git: &mut Git<'_>) -> (i32, String) {
    let remotes = match query(git, &["remote"]) {
        Ok(remotes) => remotes,
        Err(message) => return (1, message),
    };
    let (mut refs, mut errors, mut answered) = (Vec::new(), Vec::new(), false);
    for remote in remotes.split_whitespace() {
        match remote_heads(git, remote, None) {
            Ok(heads) => {
                answered = true;
                refs.extend(heads.iter().map(|(name, _)| format!("{remote}/{name}")));
            }
            Err(message) => errors.push(message),
        }
    }
    if answered || errors.is_empty() {
        (0, refs.join("\n"))
    } else {
        (1, errors.join("\n"))
    }
}

/// The fetch that using `<remote>/<name>` needs, since `fetch_all_steps` no
/// longer brings foreign branches. Nothing when a local `<name>` exists (unless
/// `refresh`: the caller takes the remote's tip, not the local branch), when
/// `<remote>/<name>` is already current or when the remote lacks the branch.
/// Err when Git cannot be queried.
fn fetch_branch_steps(
    git: &mut Git<'_>,
    remote: &str,
    name: &str,
    refresh: bool,
) -> Result<Vec<Vec<String>>, String> {
    let local = format!("refs/heads/{name}");
    let tracking = format!("refs/remotes/{remote}/{name}");
    let known = query(
        git,
        &[
            "for-each-ref",
            "--format=%(refname) %(objectname)",
            &local,
            &tracking,
        ],
    )?;
    let commit_of = |reference: &str| {
        known
            .lines()
            .filter_map(|line| line.split_once(' '))
            .find(|(name, _)| *name == reference)
            .map(|(_, commit)| commit)
    };
    if commit_of(&local).is_some() && !refresh {
        return Ok(Vec::new());
    }
    let heads = remote_heads(git, remote, Some(&local))?;
    let Some((_, commit)) = heads.iter().find(|(head, _)| head == name) else {
        return Ok(Vec::new());
    };
    if commit_of(&tracking) == Some(commit.as_str()) {
        return Ok(Vec::new());
    }
    // A depth-1 fetch marks its tip shallow even when the commit is already
    // complete here, cutting that history.
    let mut fetch = step(&FETCH);
    if is_shallow(git)? && missing(git, commit)? {
        fetch.extend(step(&["--no-tags", "--depth=1"]));
    }
    fetch.extend([remote.to_owned(), format!("+{local}:{tracking}")]);
    Ok(vec![fetch])
}

/// repair's fetch (`fetch --prune --no-recurse-submodules <remote>` with the
/// target's refspec): the arguments after `git`, None without a target (the
/// branch list asks the server). Shallow clone: at --depth=1 unless `tip` (its
/// commit on the server) is here already. Err when Git cannot be queried.
fn repair_fetch_args(
    git: &mut Git<'_>,
    remote: &str,
    target: &str,
    tip: Option<&str>,
) -> Result<Option<Vec<String>>, String> {
    let Some(commit) = tip.filter(|_| !target.is_empty()) else {
        return Ok(None);
    };
    let mut fetch = step(&["fetch", "--prune", "--no-recurse-submodules"]);
    if is_shallow(git)? && missing(git, commit)? {
        fetch.extend(step(&["--no-tags", "--depth=1"]));
    }
    fetch.push(remote.to_owned());
    fetch.push(format!(
        "+refs/heads/{target}:refs/remotes/{remote}/{target}"
    ));
    Ok(Some(fetch))
}

/// `repair_fetch_args` on the repository.
pub(super) fn repair_fetch(
    repository: &Repository<'_>,
    remote: &str,
    target: &str,
    tip: Option<&str>,
) -> Result<Option<Vec<String>>, String> {
    repair_fetch_args(&mut runner(repository), remote, target, tip)
}

/// `fetch_all_steps` on the repository. The steps are planned up front: every
/// remote is queried before the first command runs (the Python generator
/// queried each remote just before its fetch).
pub fn fetch_all_commands(
    repository: &Repository<'_>,
    command: &[&str],
) -> Result<Vec<Vec<String>>, String> {
    fetch_all_steps(&mut runner(repository), command)
}

/// `remote_refs` on the repository.
pub fn server_refs(repository: &Repository<'_>) -> (i32, String) {
    remote_refs(&mut runner(repository))
}

/// The branches of the repository at `url`, sorted. Nothing is written here
/// (git_config.py official_reset_branches).
pub fn branches_at(repository: &Repository<'_>, url: &str) -> Result<Vec<String>, String> {
    let heads = remote_heads(&mut runner(repository), url, None)?;
    let mut branches: Vec<_> = heads.into_iter().map(|(name, _)| name).collect();
    branches.sort();
    Ok(branches)
}

/// `fetch_branch_steps` on the repository.
pub fn fetch_branch_commands(
    repository: &Repository<'_>,
    remote: &str,
    name: &str,
    refresh: bool,
) -> Result<Vec<Vec<String>>, String> {
    fetch_branch_steps(&mut runner(repository), remote, name, refresh)
}

#[cfg(test)]
mod tests {
    //! server/tests/test_git_config.py of joongyu01/carrot-wip-dev: the
    //! shallow-clone scenarios on real repositories. The web-dispatcher tests
    //! run here as the planned steps followed by the git command the tool then
    //! runs (my Python switches and merges; this runtime stages the commit).
    use super::*;
    use std::{
        collections::BTreeSet,
        fs,
        path::{Path, PathBuf},
        process::{Command, Output},
    };

    const FETCH_ALL: [&str; 4] = ["git", "fetch", "--all", "--prune"];
    /// What this runtime's repo fetch and sync run (tools `native_fetch`).
    const FETCH_ORIGIN: [&str; 4] = ["git", "fetch", "origin", "--prune"];
    const FOREIGN: [&str; 5] = ["long-line", "feature", "same-as-tip", "mid", "ahead"];

    /// `program` without the user's Git configuration, as the test identity.
    fn isolated(program: &str) -> Command {
        let mut command = Command::new(program);
        command
            .env("GIT_CONFIG_GLOBAL", "/dev/null")
            .env("GIT_CONFIG_NOSYSTEM", "1")
            .env("GIT_TERMINAL_PROMPT", "0")
            .env("GIT_AUTHOR_NAME", "Git repair test")
            .env("GIT_AUTHOR_EMAIL", "test@example.invalid")
            .env("GIT_COMMITTER_NAME", "Git repair test")
            .env("GIT_COMMITTER_EMAIL", "test@example.invalid");
        command
    }

    fn command(repo: &Path, args: &[&str]) -> Output {
        isolated("git")
            .arg("-C")
            .arg(repo)
            .args(args)
            .output()
            .unwrap()
    }

    fn git(repo: &Path, args: &[&str]) -> String {
        let output = command(repo, args);
        assert!(
            output.status.success(),
            "git {args:?}: {}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
        String::from_utf8_lossy(&output.stdout).trim().to_owned()
    }

    /// The planner's git on `repo`, without the server's launcher.
    fn plan(repo: &Path) -> impl FnMut(&[&str], &[i32]) -> Result<(i32, String), String> + '_ {
        move |args, allowed| {
            let output = command(repo, args);
            let code = output.status.code().unwrap_or(-1);
            let stdout = String::from_utf8_lossy(&output.stdout).trim().to_owned();
            if allowed.contains(&code) {
                Ok((code, stdout))
            } else {
                Err(format!(
                    "{stdout}{}",
                    String::from_utf8_lossy(&output.stderr)
                ))
            }
        }
    }

    fn run_steps(repo: &Path, steps: Vec<Vec<String>>) {
        for step in steps {
            assert_eq!(step[0], "git");
            let args: Vec<&str> = step[1..].iter().map(String::as_str).collect();
            git(repo, &args);
        }
    }

    /// The pull after the fetch: on a device rust/bin/openpilot-runtime-install
    /// is device_stage_update.sh (device_build.sh installs it), given the
    /// verified upstream commit and --ff-only (tools `git_pull`).
    fn pull(device: &Path) -> Output {
        let target = git(device, &["rev-parse", "@{upstream}"]);
        stage(device, &["--target", target.as_str(), "--ff-only"])
    }

    fn stage(device: &Path, update: &[&str]) -> Output {
        isolated("bash")
            .arg(tool("device_stage_update.sh"))
            .args(["--stage-update", "--root"])
            .arg(device)
            .args(update)
            .output()
            .unwrap()
    }

    fn tool(name: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../tools")
            .join(name)
    }

    fn pulled(device: &Path) {
        let output = pull(device);
        assert!(
            output.status.success(),
            "pull: {}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
    }

    fn uri(path: &Path) -> String {
        format!("file://{}", path.display())
    }

    fn text(path: &Path) -> &str {
        path.to_str().unwrap()
    }

    struct Repos {
        _root: tempfile::TempDir,
        seed: PathBuf,
        remote: PathBuf,
        device: PathBuf,
    }

    /// `checkout()`: a depth-1 device one commit behind its remote branch.
    fn checkout() -> Repos {
        let root = tempfile::tempdir().unwrap();
        let seed = root.path().join("seed");
        let remote = root.path().join("origin.git");
        let device = root.path().join("device");
        fs::create_dir(&seed).unwrap();
        git(&seed, &["init", "-q", "-b", "carrot-wip"]);
        fs::write(seed.join("version.txt"), "old\n").unwrap();
        git(&seed, &["add", "version.txt"]);
        git(&seed, &["commit", "-qm", "initial"]);
        git(
            &seed,
            &["clone", "-q", "--bare", text(&seed), text(&remote)],
        );
        git(
            &seed,
            &[
                "clone",
                "-q",
                "--depth=1",
                "--branch",
                "carrot-wip",
                &uri(&remote),
                text(&device),
            ],
        );
        fs::write(seed.join("version.txt"), "new\n").unwrap();
        git(&seed, &["commit", "-qam", "update"]);
        git(&seed, &["push", "-q", text(&remote), "carrot-wip"]);
        Repos {
            _root: root,
            seed,
            remote,
            device,
        }
    }

    fn commit(seed: &Path, name: &str) {
        let file = format!("{name}.txt");
        fs::write(seed.join(&file), format!("{name}\n")).unwrap();
        git(seed, &["add", &file]);
        git(seed, &["commit", "-qm", name]);
    }

    fn push_commit(seed: &Path, remote: &Path, name: &str) {
        commit(seed, name);
        git(seed, &["push", "-q", text(remote), "carrot-wip"]);
    }

    /// `shallow_layout()`: upstream then adds a merge, a side line and
    /// branches on / ahead of the new tip; the remote "fork" has the same
    /// branches. Returns the fork.
    fn shallow_layout(repos: &Repos) -> PathBuf {
        let (seed, device) = (&repos.seed, &repos.device);
        let wildcard = "+refs/heads/*:refs/remotes/origin/*";
        git(
            device,
            &["config", "--replace-all", "remote.origin.fetch", wildcard],
        );
        git(seed, &["checkout", "-q", "-b", "long-line", "HEAD~1"]);
        for index in 0..5 {
            commit(seed, &format!("long{index}"));
        }
        git(seed, &["checkout", "-q", "-b", "feature", "carrot-wip"]);
        commit(seed, "feature");
        git(seed, &["checkout", "-q", "carrot-wip"]);
        git(
            seed,
            &["merge", "-q", "--no-ff", "-m", "merge feature", "feature"],
        );
        // Fetched with --depth=1 these two would be marked shallow and cut HEAD off the tracked tip.
        git(seed, &["branch", "same-as-tip"]);
        git(seed, &["branch", "mid", "HEAD~1"]);
        git(seed, &["checkout", "-q", "-b", "ahead"]);
        commit(seed, "ahead");
        git(seed, &["checkout", "-q", "carrot-wip"]);
        git(seed, &["push", "-q", text(&repos.remote), "--all"]);
        let fork = repos.remote.with_file_name("fork.git");
        git(
            seed,
            &["clone", "-q", "--bare", text(&repos.remote), text(&fork)],
        );
        git(device, &["remote", "add", "fork", &uri(&fork)]);
        fork
    }

    /// A depth-1 device whose remote then moved base.txt and merged "side", a
    /// line forked below the device's cut, into carrot-wip: test01 merging
    /// pin's line (12-15).
    fn merged_layout() -> Repos {
        let root = tempfile::tempdir().unwrap();
        let seed = root.path().join("seed");
        let remote = root.path().join("origin.git");
        let device = root.path().join("device");
        fs::create_dir(&seed).unwrap();
        git(&seed, &["init", "-q", "-b", "carrot-wip"]);
        commit(&seed, "base");
        git(&seed, &["branch", "side"]);
        commit(&seed, "cut");
        git(
            &seed,
            &["clone", "-q", "--bare", text(&seed), text(&remote)],
        );
        git(
            &seed,
            &[
                "clone",
                "-q",
                "--depth=1",
                "--branch",
                "carrot-wip",
                &uri(&remote),
                text(&device),
            ],
        );
        let wildcard = "+refs/heads/*:refs/remotes/origin/*";
        git(
            &device,
            &["config", "--add", "remote.origin.fetch", wildcard],
        );
        fs::write(seed.join("base.txt"), "base moved\n").unwrap();
        git(&seed, &["commit", "-qam", "move base"]);
        git(&seed, &["checkout", "-q", "side"]);
        for index in 0..5 {
            commit(&seed, &format!("side{index}"));
        }
        git(&seed, &["checkout", "-q", "carrot-wip"]);
        git(
            &seed,
            &["merge", "-q", "--no-ff", "-m", "merge side", "side"],
        );
        git(&seed, &["push", "-q", text(&remote), "--all"]);
        Repos {
            _root: root,
            seed,
            remote,
            device,
        }
    }

    fn has_ref(repo: &Path, reference: &str) -> bool {
        command(repo, &["rev-parse", "--verify", "--quiet", reference])
            .status
            .success()
    }

    /// None of the seed branches' tip commits was downloaded to `device`.
    fn missing_objects(device: &Path, seed: &Path, branches: &[&str]) -> bool {
        branches.iter().all(|branch| {
            let tip = git(seed, &["rev-parse", branch]);
            !command(device, &["cat-file", "-e", &tip]).status.success()
        })
    }

    fn heads(repo: &Path, remote: &str) -> Vec<String> {
        git(repo, &["ls-remote", "--heads", remote])
            .lines()
            .map(|line| {
                let reference = line.split('\t').nth(1).unwrap();
                reference.strip_prefix("refs/heads/").unwrap().to_owned()
            })
            .collect()
    }

    /// The device of 12-21, but cloned without a depth: device_cleanup.sh left
    /// only the current branch, so every other one would be downloaded again.
    #[test]
    fn a_full_clone_fetches_one_branch_and_keeps_its_history() {
        let repos = checkout();
        shallow_layout(&repos);
        let seed = &repos.seed;
        let full = repos.device.with_file_name("full");
        let clone = ["clone", "-q", "--single-branch", "--branch", "carrot-wip"];
        let (from, to) = (uri(&repos.remote), text(&full).to_owned());
        git(seed, &[&clone[..], &[from.as_str(), to.as_str()]].concat());
        let wildcard = "+refs/heads/*:refs/remotes/origin/*";
        git(
            &full,
            &["config", "--replace-all", "remote.origin.fetch", wildcard],
        );
        push_commit(seed, &repos.remote, "next");

        run_steps(
            &full,
            fetch_all_steps(&mut plan(&full), &FETCH_ALL).unwrap(),
        );
        assert!(missing_objects(&full, seed, &["long-line", "ahead"]));
        let (code, listed) = remote_refs(&mut plan(&full));
        assert_eq!(code, 0);
        assert!(listed.lines().any(|name| name == "origin/long-line"));
        assert_eq!(
            repair_fetch_args(&mut plan(&full), "origin", "", None),
            Ok(None)
        );
        pulled(&full);
        assert_eq!(
            git(&full, &["rev-parse", "HEAD"]),
            git(seed, &["rev-parse", "carrot-wip"])
        );

        let branch = fetch_branch_steps(&mut plan(&full), "origin", "long-line", true);
        run_steps(&full, branch.unwrap());
        assert_eq!(
            git(&full, &["rev-parse", "origin/long-line"]),
            git(seed, &["rev-parse", "long-line"])
        );
        assert!(missing_objects(&full, seed, &["ahead"]));
        assert_eq!(
            git(&full, &["rev-parse", "--is-shallow-repository"]),
            "false"
        );
    }

    /// What the web's branch change does with origin's `branch`. Returns how many
    /// objects it downloaded.
    fn change_branch(device: &Path, branch: &str) -> usize {
        let all = ["cat-file", "--batch-all-objects", "--batch-check"];
        let before = git(device, &all).lines().count();
        let fetch = ["git", "fetch", "--prune", "--", "origin"];
        run_steps(device, fetch_all_steps(&mut plan(device), &fetch).unwrap());
        let one = fetch_branch_steps(&mut plan(device), "origin", branch, true);
        run_steps(device, one.unwrap());
        let target = format!("refs/remotes/origin/{branch}");
        let switched = stage(device, &["--target", &target, "--branch", branch]);
        assert!(switched.status.success(), "{switched:?}");
        git(device, &all).lines().count() - before
    }

    /// device_cleanup.sh after an update was built, with `free` MB left.
    /// Returns the refs it kept.
    fn trim(repos: &Repos, free: u32) -> String {
        use std::os::unix::fs::PermissionsExt;
        let root = repos.device.parent().unwrap();
        let df = root.join("df");
        fs::write(&df, format!("#!/bin/sh\necho\necho /data 0 0 {free}\n")).unwrap();
        fs::set_permissions(&df, fs::Permissions::from_mode(0o755)).unwrap();
        let path = format!("{}:{}", root.display(), std::env::var("PATH").unwrap());
        let trimmed = isolated("bash")
            .arg(tool("device_cleanup.sh"))
            .arg("git")
            .args([&repos.device, root])
            .env("PATH", path)
            .env("CARROT_REPO_LOCK_PATH", root.join("lock"))
            .output()
            .unwrap();
        assert!(trimmed.status.success(), "{trimmed:?}");
        git(&repos.device, &["fsck", "--no-dangling"]);
        git(&repos.device, &["for-each-ref", "--format=%(refname)"]).replace("refs/", "")
    }

    #[test]
    fn going_back_to_the_branch_used_before_downloads_only_its_new_commits() {
        // 12-25: each update dropped the other branch, 265 MB on every way back.
        let repos = checkout();
        shallow_layout(&repos);
        let (seed, device) = (&repos.seed, &repos.device);
        let push = |branch: &str, name: &str| {
            git(seed, &["checkout", "-q", branch]);
            commit(seed, name);
            git(seed, &["push", "-q", text(&repos.remote), branch]);
        };
        let update = || {
            let steps = fetch_all_steps(&mut plan(device), &FETCH_ALL);
            run_steps(device, steps.unwrap());
            pulled(device);
        };
        update();
        trim(&repos, 8192);
        assert_ne!(change_branch(device, "long-line"), 0);
        let kept = "heads/long-line\nremotes/origin/carrot-wip\nremotes/origin/long-line";
        assert_eq!(trim(&repos, 8192), kept);
        // The Python branches pull without a depth, which leaves history here.
        push("long-line", "pulled");
        git(device, &["pull", "-q", "--ff-only"]);
        assert_eq!(change_branch(device, "carrot-wip"), 0);

        // Two updates in a row. Git logs each as a move from carrot-wip to
        // itself, and the first trim empties that log.
        let kept = "heads/carrot-wip\nremotes/origin/carrot-wip\nremotes/origin/long-line";
        for name in ["first", "second"] {
            push("carrot-wip", name);
            update();
            assert_eq!(trim(&repos, 8192), kept, "{name}");
        }
        let history = ["rev-list", "--count", "origin/long-line"];
        assert_eq!(git(device, &history), "1");

        // One new commit with one new file on each branch: 3 objects per branch.
        push("carrot-wip", "while-here");
        push("long-line", "while-away");
        assert_eq!(change_branch(device, "long-line"), 6);
        let tip = git(seed, &["rev-parse", "long-line"]);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);

        // A saved stash makes the trim write the shallow file anew.
        fs::write(device.join("version.txt"), "local edit\n").unwrap();
        git(device, &["stash", "-q"]);
        assert!(trim(&repos, 8192).contains("remotes/origin/carrot-wip"));
        git(device, &["stash", "pop", "-q"]);
        git(device, &["checkout", "-q", "--", "version.txt"]);

        // With less room only the branch in use stays.
        let kept = "heads/long-line\nremotes/origin/long-line";
        assert_eq!(trim(&repos, 8191), kept);
        assert_ne!(change_branch(device, "carrot-wip"), 0);
    }

    #[test]
    fn the_branch_used_before_is_kept_by_the_name_it_follows() {
        let repos = checkout();
        shallow_layout(&repos);
        change_branch(&repos.device, "long-line");
        git(&repos.device, &["branch", "-m", "work"]);
        change_branch(&repos.device, "carrot-wip");
        let kept = "heads/carrot-wip\nremotes/origin/carrot-wip\nremotes/origin/long-line";
        // The first trim drops the local branch, and what it followed is known still.
        for _ in 0..2 {
            assert_eq!(trim(&repos, 8192), kept);
        }
    }

    /// 12-08 device: even depth-1 tips of the old foreign branches were 210 MB
    /// and timed out; none may be downloaded.
    fn only_tracked_upstreams_are_fetched(upstream: &str) {
        let repos = checkout();
        let fork = shallow_layout(&repos);
        let (seed, device) = (&repos.seed, &repos.device);
        let head = git(device, &["rev-parse", "HEAD"]);
        for name in ["origin", "fork"] {
            let gone = format!("refs/remotes/{name}/gone");
            git(device, &["update-ref", &gone, &head]);
        }
        if upstream == "detached" {
            git(device, &["checkout", "-q", "--detach"]);
        } else {
            git(device, &["config", "branch.carrot-wip.remote", upstream]);
        }

        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ALL).unwrap(),
        );

        for name in ["origin", "fork"] {
            assert!(!has_ref(device, &format!("refs/remotes/{name}/gone")));
            for foreign in FOREIGN {
                assert!(!has_ref(device, &format!("refs/remotes/{name}/{foreign}")));
            }
        }
        assert!(missing_objects(device, seed, &["long-line", "ahead"]));
        let tracked = if upstream == "detached" {
            "origin"
        } else {
            upstream
        };
        let tip = || git(seed, &["rev-parse", "carrot-wip"]);
        let fetched = format!("refs/remotes/{tracked}/carrot-wip");
        assert_eq!(git(device, &["rev-parse", &fetched]), tip());
        if upstream == "detached" {
            assert_eq!(git(device, &["rev-parse", "HEAD"]), head);
            return;
        }
        pulled(device);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip());
        let remote = if upstream == "fork" {
            &fork
        } else {
            &repos.remote
        };
        push_commit(seed, remote, "next");
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ALL).unwrap(),
        );
        pulled(device);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip());
    }

    #[test]
    fn a_shallow_clone_fetches_only_the_tracked_upstream_of_origin() {
        only_tracked_upstreams_are_fetched("origin");
    }

    #[test]
    fn a_shallow_clone_fetches_only_the_tracked_upstream_of_a_fork() {
        only_tracked_upstreams_are_fetched("fork");
    }

    #[test]
    fn a_shallow_clone_on_a_detached_head_still_fetches_the_branchs_upstream() {
        only_tracked_upstreams_are_fetched("detached");
    }

    #[test]
    fn the_branch_list_on_a_shallow_clone_is_the_servers_without_a_download() {
        let repos = checkout();
        shallow_layout(&repos);
        let (seed, device) = (&repos.seed, &repos.device);
        let steps = fetch_all_steps(&mut plan(device), &FETCH_ALL).unwrap();
        assert!(!steps.iter().any(|step| step == &FETCH_ALL));
        run_steps(device, steps);

        let (code, listed) = remote_refs(&mut plan(device));
        assert_eq!(code, 0);
        let mut advertised = BTreeSet::new();
        for name in ["origin", "fork"] {
            for head in heads(device, name) {
                advertised.insert(format!("{name}/{head}"));
            }
        }
        assert_eq!(advertised.len(), 12);
        let listed: BTreeSet<String> = listed.lines().map(str::to_owned).collect();
        assert_eq!(listed, advertised);
        assert!(!has_ref(device, "refs/remotes/origin/long-line"));
        assert!(!has_ref(device, "refs/remotes/fork/ahead"));
        assert!(missing_objects(device, seed, &["long-line", "ahead"]));
        // git_pull: the tracked upstream came at depth 1; the pull moves onto it.
        pulled(device);
        let tip = git(seed, &["rev-parse", "carrot-wip"]);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);

        // A remote that cannot be asked leaves the others listed; none at all
        // is an error, not an empty list.
        let gone = "file:///nonexistent.git";
        git(device, &["remote", "set-url", "fork", gone]);
        let (code, listed) = remote_refs(&mut plan(device));
        assert_eq!(code, 0);
        assert!(listed.lines().any(|name| name == "origin/long-line"));
        assert!(!listed.contains("fork/"));
        git(device, &["remote", "set-url", "origin", gone]);
        let (code, message) = remote_refs(&mut plan(device));
        assert_eq!(code, 1);
        assert!(message.contains("nonexistent.git"), "{message}");
    }

    fn a_never_fetched_branch_is_checked_out(branch: &str) {
        let repos = checkout();
        shallow_layout(&repos);
        let (seed, device) = (&repos.seed, &repos.device);
        // git_checkout: the fetch-all, the one branch, then the switch.
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ALL).unwrap(),
        );
        let cut = fs::read_to_string(device.join(".git/shallow")).unwrap();
        let fetch = fetch_branch_steps(&mut plan(device), "origin", branch, false).unwrap();
        assert_eq!(fetch.len(), 1);
        run_steps(device, fetch);
        let upstream = format!("origin/{branch}");
        git(
            device,
            &["switch", "-q", "-c", branch, "--track", &upstream],
        );
        let head = git(device, &["rev-parse", "HEAD"]);
        assert_eq!(head, git(seed, &["rev-parse", branch]));
        assert_eq!(
            git(device, &["rev-parse", "--abbrev-ref", "@{upstream}"]),
            upstream
        );
        assert!(missing_objects(device, seed, &["long-line"]));
        if branch == "ahead" {
            assert_eq!(git(device, &["rev-list", "--count", "HEAD"]), "1");
        } else {
            // Its commit was here already (the tracked tip): fetched without
            // depth, the cut stays where it was.
            let shallow = fs::read_to_string(device.join(".git/shallow")).unwrap();
            assert_eq!(shallow, cut);
        }
        // Nothing more to fetch: the local branch exists and origin's is current.
        for refresh in [false, true] {
            let again = fetch_branch_steps(&mut plan(device), "origin", branch, refresh);
            assert!(again.unwrap().is_empty());
        }

        push_commit(seed, &repos.remote, "while-away");
        // Back to carrot-wip, a local branch, then git_pull.
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ALL).unwrap(),
        );
        git(device, &["switch", "-q", "carrot-wip"]);
        pulled(device);
        let tip = git(seed, &["rev-parse", "carrot-wip"]);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);
    }

    #[test]
    fn checkout_of_a_never_fetched_branch_ahead_of_the_tip() {
        a_never_fetched_branch_is_checked_out("ahead");
    }

    #[test]
    fn checkout_of_a_never_fetched_branch_on_the_tracked_tip() {
        a_never_fetched_branch_is_checked_out("same-as-tip");
    }

    #[test]
    fn a_repo_fetch_on_a_shallow_clone_restores_the_tracked_upstream() {
        let repos = checkout();
        shallow_layout(&repos);
        let (seed, device) = (&repos.seed, &repos.device);
        git(
            device,
            &["update-ref", "-d", "refs/remotes/origin/carrot-wip"],
        );
        git(device, &["update-ref", "refs/remotes/origin/gone", "HEAD"]);
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ORIGIN).unwrap(),
        );
        let tip = git(seed, &["rev-parse", "carrot-wip"]);
        assert_eq!(
            git(device, &["rev-parse", "refs/remotes/origin/carrot-wip"]),
            tip
        );
        assert!(!has_ref(device, "refs/remotes/origin/gone"));
        assert!(!has_ref(device, "refs/remotes/origin/long-line"));
        assert!(missing_objects(device, seed, &["long-line", "ahead"]));
        pulled(device);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);
    }

    #[test]
    fn switching_away_and_back_keeps_the_pull_working() {
        // Review 12-08: on X, a fetch-all took origin/carrot-wip at depth 1 and
        // the left-behind carrot-wip could no longer fast-forward.
        let repos = checkout();
        let (seed, device) = (&repos.seed, &repos.device);
        let wildcard = "+refs/heads/*:refs/remotes/origin/*";
        git(
            device,
            &["config", "--replace-all", "remote.origin.fetch", wildcard],
        );
        git(seed, &["checkout", "-q", "-b", "X"]);
        commit(seed, "x");
        git(seed, &["push", "-q", text(&repos.remote), "X"]);
        git(seed, &["checkout", "-q", "carrot-wip"]);

        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ALL).unwrap(),
        );
        assert!(!has_ref(device, "refs/remotes/origin/X"));
        pulled(device);
        run_steps(
            device,
            fetch_branch_steps(&mut plan(device), "origin", "X", false).unwrap(),
        );
        git(device, &["switch", "-q", "-c", "X", "--track", "origin/X"]);
        fs::write(seed.join("version.txt"), "newer\n").unwrap();
        git(
            seed,
            &["commit", "-qam", "upstream moves while the device is on X"],
        );
        git(seed, &["push", "-q", text(&repos.remote), "carrot-wip"]);
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ALL).unwrap(),
        );
        git(device, &["switch", "-q", "carrot-wip"]);
        pulled(device);
        let tip = git(seed, &["rev-parse", "carrot-wip"]);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);
    }

    #[test]
    fn a_merged_line_below_the_cut_is_not_downloaded() {
        // 12-15: without depth, the pull and the sync brought the merged line's
        // whole history (GBs) and timed out.
        for sync in [false, true] {
            let repos = merged_layout();
            let (seed, device) = (&repos.seed, &repos.device);
            let tip = git(seed, &["rev-parse", "carrot-wip"]);
            let steps = if sync {
                fetch_all_steps(&mut plan(device), &FETCH_ORIGIN).unwrap()
            } else {
                let fetch = repair_fetch_args(
                    &mut plan(device),
                    "origin",
                    "carrot-wip",
                    Some(tip.as_str()),
                );
                vec![[step(&["git"]), fetch.unwrap().unwrap()].concat()]
            };
            assert!(steps[0].iter().any(|part| part == "--depth=1"), "{steps:?}");
            run_steps(device, steps);
            assert_eq!(
                git(device, &["rev-parse", "refs/remotes/origin/carrot-wip"]),
                tip
            );
            assert!(missing_objects(device, seed, &["side~1", "side~4"]));
            pulled(device);
            assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);
            assert_eq!(
                git(device, &["rev-parse", "--abbrev-ref", "@{upstream}"]),
                "origin/carrot-wip"
            );
        }
        // No target on a shallow clone: not every branch's history either.
        let repos = merged_layout();
        let none = repair_fetch_args(&mut plan(&repos.device), "origin", "", None);
        assert_eq!(none.unwrap(), None);
    }

    #[test]
    fn a_pull_on_a_shallow_clone_keeps_local_work() {
        let repos = merged_layout();
        let device = &repos.device;
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ORIGIN).unwrap(),
        );
        let head = git(device, &["rev-parse", "HEAD"]);
        // An edit to a file the update changes stops it, as in a merge.
        fs::write(device.join("base.txt"), "local edit\n").unwrap();
        let refused = pull(device);
        assert!(!refused.status.success());
        assert!(String::from_utf8_lossy(&refused.stderr).contains("base.txt"));
        assert_eq!(git(device, &["rev-parse", "HEAD"]), head);
        let edit = || fs::read_to_string(device.join("base.txt")).unwrap();
        assert_eq!(edit(), "local edit\n");
        // One the update does not touch stays.
        git(device, &["checkout", "--", "base.txt"]);
        fs::write(device.join("cut.txt"), "local edit\n").unwrap();
        pulled(device);
        let kept = fs::read_to_string(device.join("cut.txt")).unwrap();
        assert_eq!(kept, "local edit\n");
        // A local commit is never dropped: the server does not have it, so
        // refused, also once the history is cut at it (device_cleanup.sh cuts
        // at HEAD when a stash is kept).
        git(device, &["commit", "-qam", "local commit"]);
        let local = git(device, &["rev-parse", "HEAD"]);
        push_commit(&repos.seed, &repos.remote, "next");
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ORIGIN).unwrap(),
        );
        assert!(!pull(device).status.success());
        assert_eq!(git(device, &["rev-parse", "HEAD"]), local);
        let cuts = device.join(".git/shallow");
        let cut = fs::read_to_string(&cuts).unwrap();
        fs::write(&cuts, format!("{cut}{local}\n")).unwrap();
        assert!(!pull(device).status.success());
        assert_eq!(git(device, &["rev-parse", "HEAD"]), local);
        assert_eq!(fs::read_to_string(device.join("cut.txt")).unwrap(), kept);
    }

    #[test]
    fn a_pull_on_a_shallow_clone_whose_head_has_history_here() {
        // Review 12-15: an earlier fetch without depth (the old pull, a shell
        // `git pull`, 6999) linked HEAD to its parent, and the pull refused the
        // depth-1 tip although the server has HEAD.
        let repos = checkout();
        let device = &repos.device;
        git(device, &["pull", "-q", "--ff-only"]);
        assert_eq!(git(device, &["rev-list", "--count", "HEAD"]), "2");
        push_commit(&repos.seed, &repos.remote, "next");
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ALL).unwrap(),
        );
        pulled(device);
        let tip = git(&repos.seed, &["rev-parse", "carrot-wip"]);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);
    }

    #[test]
    fn a_repo_reset_on_a_shallow_clone_lists_the_servers_branches_and_uses_current_tips() {
        // Review 12-08: the reset list came from `git branch -r` (only fetched
        // refs) and a stale foreign ref reset to an old commit.
        let repos = checkout();
        shallow_layout(&repos);
        let (seed, device) = (&repos.seed, &repos.device);
        run_steps(
            device,
            fetch_all_steps(&mut plan(device), &FETCH_ORIGIN).unwrap(),
        );
        let (code, listed) = remote_refs(&mut plan(device));
        assert_eq!(code, 0);
        let origin: BTreeSet<&str> = listed
            .lines()
            .filter_map(|line| line.strip_prefix("origin/"))
            .collect();
        let server = heads(device, "origin");
        assert_eq!(origin, server.iter().map(String::as_str).collect());
        // Left over, older than the server's mid.
        let head = git(device, &["rev-parse", "HEAD"]);
        git(device, &["update-ref", "refs/remotes/origin/mid", &head]);
        for branch in ["ahead", "mid"] {
            run_steps(
                device,
                fetch_branch_steps(&mut plan(device), "origin", branch, true).unwrap(),
            );
            let upstream = format!("origin/{branch}");
            git(device, &["checkout", "-q", "-f", "-B", branch, &upstream]);
            let tip = git(seed, &["rev-parse", branch]);
            assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);
        }
    }
}
