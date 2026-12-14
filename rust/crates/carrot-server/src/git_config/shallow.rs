//! Shallow-clone fetches from joongyu01/carrot-wip-dev
//! server/services/git_config.py (fetch_all_commands, shallow_remote_refs,
//! fetch_branch_commands).
//!
//! Why: on 12-08 a depth-1 device timed out (180 s) fetching every branch,
//! even with the foreign heads at --depth=1: their tips were 210 MB. On a
//! shallow clone nothing foreign is downloaded: a fetch-all brings only the
//! upstreams of the local branches, the branch list comes from ls-remote and
//! a checkout fetches its one branch.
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

fn step(parts: &[&str]) -> Vec<String> {
    parts.iter().map(|part| (*part).to_owned()).collect()
}

/// The git command(s) replacing `command`, a fetch of every branch of `--all`
/// or of the named remotes.
///
/// Full clone: `command` unchanged. Shallow clone: only the upstreams of all
/// local branches are fetched, without depth so each stays connected to its
/// branch (a fast-forward keeps working, also after switching away and back);
/// with --prune, `git remote prune` then drops stale remote-tracking refs
/// without a download. Err when Git cannot be queried.
fn fetch_all_steps(git: &mut Git<'_>, command: &[&str]) -> Result<Vec<Vec<String>>, String> {
    if !is_shallow(git)? {
        return Ok(vec![step(command)]);
    }
    let arguments = command.get(2..).unwrap_or_default();
    let flags: Vec<&str> = arguments
        .iter()
        .copied()
        .filter(|argument| argument.starts_with('-') && *argument != "--all")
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
    // All local branches, not only HEAD's: review 12-08 reproduced a branch
    // left by a checkout whose upstream came at depth 1 meanwhile, so
    // switching back failed the fast-forward (unrelated histories).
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
        // A deleted upstream is skipped (prune drops its ref).
        let names: Vec<&String> = names
            .iter()
            .filter(|name| heads.iter().any(|(head, _)| head == *name))
            .collect();
        if !names.is_empty() {
            let mut fetch = step(&["git", "fetch"]);
            fetch.extend(flags.iter().map(|flag| (*flag).to_owned()));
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

/// Shallow clone: (exit code, output) listing every head of every remote from
/// ls-remote, formatted like `for-each-ref --format=%(refname:short)
/// refs/remotes` ("origin/<name>"), so the branch list downloads nothing.
/// None on a full clone (its refs/remotes are complete after a fetch-all).
fn remote_refs(git: &mut Git<'_>) -> Option<(i32, String)> {
    let listed = (|| -> Result<Option<String>, String> {
        if !is_shallow(git)? {
            return Ok(None);
        }
        let remotes = query(git, &["remote"])?;
        let mut refs = Vec::new();
        for remote in remotes.split_whitespace() {
            for (name, _) in remote_heads(git, remote, None)? {
                refs.push(format!("{remote}/{name}"));
            }
        }
        Ok(Some(refs.join("\n")))
    })();
    match listed {
        Ok(None) => None,
        Ok(Some(refs)) => Some((0, refs)),
        Err(message) => Some((1, message)),
    }
}

/// Shallow clone: the fetch that using `<remote>/<name>` needs, since
/// `fetch_all_steps` no longer brings foreign branches. Nothing on a full
/// clone, when a local `<name>` exists (unless `refresh`: the caller takes the
/// remote's tip, not the local branch), when `<remote>/<name>` is already
/// current or when the remote lacks the branch. Err when Git cannot be queried.
fn fetch_branch_steps(
    git: &mut Git<'_>,
    remote: &str,
    name: &str,
    refresh: bool,
) -> Result<Vec<Vec<String>>, String> {
    if !is_shallow(git)? {
        return Ok(Vec::new());
    }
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
    // complete here, cutting that history. `cat-file -e`: 0 present, 1 missing.
    let (missing, _) = git(&["cat-file", "-e", commit.as_str()], &[0, 1])?;
    // shortcut: a depth-1 tip that a tracked branch later fast-forwards onto stays shallow and blocks a fast-forward until a repo reset; upgrade if seen.
    let mut fetch = step(&["git", "fetch"]);
    if missing != 0 {
        fetch.push("--depth=1".into());
    }
    fetch.extend([remote.to_owned(), format!("+{local}:{tracking}")]);
    Ok(vec![fetch])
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
pub fn shallow_remote_refs(repository: &Repository<'_>) -> Option<(i32, String)> {
    remote_refs(&mut runner(repository))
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

    fn command(repo: &Path, args: &[&str]) -> Output {
        Command::new("git")
            .arg("-C")
            .arg(repo)
            .args(args)
            .env("GIT_CONFIG_GLOBAL", "/dev/null")
            .env("GIT_CONFIG_NOSYSTEM", "1")
            .env("GIT_TERMINAL_PROMPT", "0")
            .env("GIT_AUTHOR_NAME", "Git repair test")
            .env("GIT_AUTHOR_EMAIL", "test@example.invalid")
            .env("GIT_COMMITTER_NAME", "Git repair test")
            .env("GIT_COMMITTER_EMAIL", "test@example.invalid")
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

    #[test]
    fn a_full_clone_keeps_the_command() {
        let repos = checkout();
        let full = repos.device.with_file_name("full");
        git(
            &repos.seed,
            &["clone", "-q", &uri(&repos.remote), text(&full)],
        );
        let force = ["git", "fetch", "origin", "--prune", "--force"];
        for command in [&FETCH_ALL[..], &force[..]] {
            assert_eq!(
                fetch_all_steps(&mut plan(&full), command).unwrap(),
                [command]
            );
        }
        let branch = fetch_branch_steps(&mut plan(&full), "origin", "never-fetched", false);
        assert!(branch.unwrap().is_empty());
        assert_eq!(remote_refs(&mut plan(&full)), None);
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
        git(device, &["merge", "-q", "--ff-only", "@{upstream}"]);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip());
        let remote = if upstream == "fork" {
            &fork
        } else {
            &repos.remote
        };
        push_commit(seed, remote, "next");
        git(device, &["pull", "-q", "--ff-only"]);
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

        let (code, listed) = remote_refs(&mut plan(device)).unwrap();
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
        // git_pull: the tracked upstream came without depth, so it fast-forwards.
        git(device, &["merge", "-q", "--ff-only", "@{upstream}"]);
        let tip = git(seed, &["rev-parse", "carrot-wip"]);
        assert_eq!(git(device, &["rev-parse", "HEAD"]), tip);

        // A remote that cannot be asked is an error, not an empty list.
        git(
            device,
            &["remote", "set-url", "fork", "file:///nonexistent.git"],
        );
        let (code, message) = remote_refs(&mut plan(device)).unwrap();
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
            // Its commit was already complete (the tracked tip): a depth-1
            // fetch would have cut carrot-wip's pull below.
            let shallow = fs::read_to_string(device.join(".git/shallow")).unwrap();
            assert!(!shallow.contains(&head));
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
        git(device, &["merge", "-q", "--ff-only", "@{upstream}"]);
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
        git(device, &["merge", "-q", "--ff-only", "@{upstream}"]);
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
        git(device, &["merge", "-q", "--ff-only", "origin/carrot-wip"]);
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
        git(device, &["merge", "-q", "--ff-only", "origin/carrot-wip"]);
        let tip = git(seed, &["rev-parse", "carrot-wip"]);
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
        let (code, listed) = remote_refs(&mut plan(device)).unwrap();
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
