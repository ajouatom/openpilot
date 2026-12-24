//! Read the installed commit and its configured upstream. Only the apply path
//! may change the checkout. Remote comparisons have a private object store.
mod apply;
mod checkout;
mod command;
mod history;
mod origin;
mod recover;
mod remotes;
mod scratch;
mod snapshot;
pub(super) use apply::{Change, apply, refusal, verified_checkout};
pub(super) use history::history;
pub(super) use recover::heal;
pub(super) use remotes::{remotes, save_remote};
pub(super) use snapshot::{Fingerprint, fingerprint, position, repository_id};

use carrot_protocol::{
    ErrorCode,
    update::{GitBranch, GitCommit, GitWorktree, UpdateReport, UpdateState},
};
use command::Git;
use std::{path::Path, time::Duration};

const REFS: &str = "--format=%(refname)%09%(objectname)%09%(symref)%09%(HEAD)%09%(upstream:remotename)%09%(upstream:remoteref)%09%(upstream)";

fn advertised_branches(git: &Git<'_>, remote: &str, hash_len: usize) -> Result<Vec<GitBranch>, ()> {
    git.remote(&["ls-remote", "--heads", "--", remote])?
        .lines()
        .map(|line| {
            let (hash, name) = line.split_once("\trefs/heads/").ok_or(())?;
            if hash.len() != hash_len
                || !hash.bytes().all(|b| b.is_ascii_hexdigit())
                || name.is_empty()
                || name.chars().any(char::is_control)
            {
                return Err(());
            }
            Ok(GitBranch {
                name: format!("{remote}/{name}"),
                hash: hash.to_owned(),
                upstream: None,
            })
        })
        .collect()
}

pub(super) fn remote_branches(root: &Path, remote: &str) -> Result<Vec<GitBranch>, ErrorCode> {
    let head = position(root).map_err(|_| ErrorCode::Unavailable)?.head;
    let git = Git::new(root, Duration::from_secs(60));
    // A name with only a fetch spec or a push URL can still appear in
    // GitRemotes. Never let Git treat that name as a relative repository.
    let url = git
        .local(&["config", "--get", &format!("remote.{remote}.url")])
        .map_err(|_| ErrorCode::InvalidRequest)?;
    if url.trim().is_empty() || git.local(&["remote", "get-url", "--", remote]).is_err() {
        return Err(ErrorCode::InvalidRequest);
    }
    advertised_branches(&git, remote, head.len()).map_err(|_| ErrorCode::Unavailable)
}

/// Count the changes that would stop an install. GIT_OPTIONAL_LOCKS=0 keeps
/// this from refreshing the index of a checkout another process is using.
pub(super) fn worktree(root: &Path) -> Result<GitWorktree, ()> {
    snapshot::reader(root)?;
    let git = Git::new(root, Duration::from_secs(30));
    let mut changes = GitWorktree {
        staged: 0,
        unstaged: 0,
    };
    // Each entry starts with its index and worktree columns. Git quotes a
    // newline in a name, so an entry never spans lines.
    let mut column = 0;
    git.local_stream(
        &[
            "status",
            "--porcelain=v1",
            "--untracked-files=no",
            "--ignore-submodules=none",
        ],
        |chunk| {
            for byte in chunk {
                match (column, byte) {
                    (_, b'\n') => {
                        column = 0;
                        continue;
                    }
                    (_, b' ') => {}
                    (0, _) => changes.staged += 1,
                    (1, _) => changes.unstaged += 1,
                    _ => {}
                }
                column += 1;
            }
            Ok(true)
        },
    )?;
    Ok(changes)
}

// branch.*.remote may itself be a path or a URL. Only accept a named remote.
fn named(remote: &str) -> bool {
    !remote.is_empty() && !remote.starts_with(['.', '/', '-']) && !remote.contains([':', '@', '\\'])
}

pub(super) fn read(root: &Path, refresh: bool, snapshot: &Fingerprint) -> Result<UpdateReport, ()> {
    let head = snapshot.base.head.clone();
    let git = Git::new(root, Duration::from_secs(180));
    // Another local branch also keeps a detached commit.
    let kept: &[&str] = match &snapshot.base.branch {
        None => &["--branches"],
        Some(_) => &[],
    };
    let own = origin::own_commits(|args| git.local(args), root, &head, kept).unwrap_or(0);
    let previous = log(&git, "-1", origin::PREVIOUS)
        .ok()
        .and_then(|mut commits| commits.pop())
        .filter(|commit| commit.hash != head);
    let mut report = UpdateReport {
        state: UpdateState::Detached,
        branch: snapshot.base.branch.clone(),
        upstream: None,
        version: version(&git, &head),
        target: None,
        target_version: None,
        pending_count: None,
        ahead_count: None,
        local_commits: (own > 0).then_some(own),
        blocked: None,
        previous,
        changes: Vec::new(),
        branches: Vec::new(),
        local_branches: Vec::new(),
        history: Vec::new(),
        head,
        shallow: snapshot.base.shallow,
        checked_at: None,
    };
    let mut current = None;
    for line in snapshot.refs.lines() {
        let fields: Vec<_> = line.split('\t').collect();
        let [name, hash, symref, _, remote, merge, upstream] = fields.as_slice() else {
            return Err(());
        };
        if let Some(name) = name.strip_prefix("refs/remotes/")
            && symref.is_empty()
            && !snapshot.unverified.tracking_ref(name)
        {
            report.branches.push(GitBranch {
                name: name.to_owned(),
                hash: (*hash).to_owned(),
                upstream: None,
            });
        }
        let Some(name) = name.strip_prefix("refs/heads/") else {
            continue;
        };
        let configured = merge.strip_prefix("refs/heads/").filter(|_| named(remote));
        let followed = configured
            .filter(|_| upstream.starts_with("refs/remotes/"))
            .map(|branch| format!("{remote}/{branch}"));
        if symref.is_empty() {
            report.local_branches.push(GitBranch {
                name: name.to_owned(),
                hash: (*hash).to_owned(),
                upstream: followed.clone(),
            });
        }
        if report.branch.as_deref() == Some(name) {
            report.state = UpdateState::NoUpstream;
            // The remote may still have this branch although the settings do
            // not say so. The next update repairs them.
            current = match (followed, configured) {
                (Some(name), _) => {
                    report.upstream = Some(name.clone());
                    Some((
                        (*remote).to_owned(),
                        name,
                        upstream.strip_prefix("refs/remotes/"),
                    ))
                }
                (None, Some(branch)) => Some(((*remote).to_owned(), branch.to_owned(), None)),
                (None, None) => default_remote(&git, remote).map(|r| (r, name.to_owned(), None)),
            }
            .map(|(remote, name, tracking)| match tracking {
                Some(tracking) => (remote, name, tracking.to_owned()),
                None => {
                    let name = format!("{remote}/{name}");
                    (remote, name.clone(), name)
                }
            });
        }
    }
    let Some((remote, upstream, tracking)) = current else {
        return Ok(report);
    };
    if !refresh && report.upstream.is_some() && snapshot.unverified.remotes.contains(&remote) {
        report.state = UpdateState::Incomplete;
        return Ok(report);
    }
    let name = if refresh {
        if git.local(&["remote", "get-url", "--", &remote]).is_err() {
            return Ok(report);
        }
        let Ok(branches) = advertised_branches(&git, &remote, report.head.len()) else {
            report.state = UpdateState::Offline;
            return Ok(report);
        };
        report.branches = branches;
        &upstream
    } else {
        &tracking
    };
    let Some(target) = report
        .branches
        .iter()
        .find(|b| b.name == *name)
        .map(|b| b.hash.clone())
    else {
        return Ok(report);
    };
    report.upstream = Some(upstream);
    report.target = Some(target.clone());
    if report.head == target {
        report.target_version = report.version.clone();
        report.state = UpdateState::Current;
        report.pending_count = Some(0);
        report.ahead_count = Some(0);
        return Ok(report);
    }
    // The advertised commit differs, even if the distance stays unknown.
    report.state = if own > 0 {
        UpdateState::Diverged
    } else {
        UpdateState::Available
    };
    let known = git
        .local(&["cat-file", "-e", &format!("{target}^{{commit}}")])
        .is_ok();
    let _ = if refresh && !known {
        scratch::compare_remote(&git, &mut report, &remote, &target)
    } else {
        compare(&git, &mut report, &target)
    };
    Ok(report)
}

fn default_remote(git: &Git<'_>, configured: &str) -> Option<String> {
    let remotes = git.local(&["remote"]).ok()?;
    let has = |name: &str| named(name) && remotes.lines().any(|remote| remote == name);
    [configured, "origin", remotes.trim_end()]
        .into_iter()
        .find(|name| has(name))
        .map(str::to_owned)
}

fn compare(git: &Git<'_>, report: &mut UpdateReport, target: &str) -> Result<(), ()> {
    report.target_version = version(git, target);
    let counts = git.local(&[
        "rev-list",
        "--left-right",
        "--count",
        &format!("{}...{target}", report.head),
        "--",
    ])?;
    let (left, right) = counts.trim().split_once('\t').ok_or(())?;
    let left: u32 = left.parse().map_err(|_| ())?;
    let right: u32 = right.parse().map_err(|_| ())?;
    if left > 0
        && right > 0
        && git.local(&["rev-parse", "--is-shallow-repository"])?.trim() == "true"
    {
        // A shallow boundary can hide the common ancestor or even a fast-forward.
        return Ok(());
    }
    if right > 0 {
        report.changes = log(git, "-50", &format!("{}..{target}", report.head))?;
    }
    report.ahead_count = Some(left);
    report.pending_count = Some(right);
    report.state = match (left, right, report.local_commits) {
        (0, _, _) => UpdateState::Available,
        (_, 0, Some(_)) => UpdateState::Ahead,
        (_, _, Some(_)) => UpdateState::Diverged,
        // The remote took commits back. There is nothing new to count.
        (_, 0, None) => {
            report.pending_count = None;
            UpdateState::Available
        }
        (_, _, None) => UpdateState::Available,
    };
    Ok(())
}

fn log(git: &Git<'_>, limit: &str, range: &str) -> Result<Vec<GitCommit>, ()> {
    git.local(&[
        "log",
        "--no-show-signature",
        "--no-decorate",
        "--format=%H%x09%cI%x09%s",
        limit,
        range,
        "--",
    ])?
    .lines()
    .map(|line| {
        let mut fields = line.splitn(3, '\t');
        Ok(GitCommit {
            hash: fields.next().ok_or(())?.to_owned(),
            committed_at: fields.next().ok_or(())?.to_owned(),
            message: fields
                .next()
                .ok_or(())?
                .chars()
                .filter(|c| !c.is_control())
                .take(500)
                .collect(),
        })
    })
    .collect()
}

fn version(git: &Git<'_>, hash: &str) -> Option<String> {
    let path = format!("{hash}:openpilot/common/version.h");
    let args = ["cat-file", "blob", &path];
    // Only the temporary partial clone may lazily request this single blob.
    let header = if git.scratch.is_some() {
        git.remote(&args)
    } else {
        git.local(&args)
    }
    .ok()?;
    header.lines().find_map(|line| {
        let mut fields = line.split_whitespace();
        if fields.next()? != "#define" || fields.next()? != "COMMA_VERSION" {
            return None;
        }
        let version = fields.next()?.strip_prefix('"')?.strip_suffix('"')?;
        (!version.is_empty() && version.len() <= 128).then(|| version.to_owned())
    })
}
