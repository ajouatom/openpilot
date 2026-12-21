//! Read the installed commit and its configured upstream. Only the apply path
//! may change the checkout. Remote comparisons have a private object store.
mod apply;
mod command;
mod history;
mod scratch;
pub(super) use apply::apply;
pub(super) use history::history;

use carrot_protocol::update::{GitBranch, GitCommit, UpdateReport, UpdateState};
use command::Git;
use std::{
    path::Path,
    time::{Duration, Instant},
};

const REFS: &str = "--format=%(refname)%09%(objectname)%09%(symref)%09%(HEAD)%09%(upstream:remotename)%09%(upstream:remoteref)%09%(upstream)";

pub(super) fn fingerprint(root: &Path) -> Result<String, ()> {
    // A misconfigured installation path must not discover a parent repository.
    if !root.join(".git").exists() {
        return Err(());
    }
    let git = Git {
        root,
        scratch: None,
        deadline: Instant::now() + Duration::from_secs(3),
    };
    let mut snapshot = git.local(&["rev-parse", "--is-shallow-repository", "HEAD"])?;
    snapshot.push_str(&git.local(&["for-each-ref", REFS, "refs/heads", "refs/remotes"])?);
    Ok(snapshot)
}

pub(super) fn read(root: &Path, refresh: bool, snapshot: &str) -> Result<UpdateReport, ()> {
    let mut lines = snapshot.lines();
    let shallow = lines.next().ok_or(())?.parse().map_err(|_| ())?;
    let head = lines.next().ok_or(())?.to_owned();
    let git = Git {
        root,
        scratch: None,
        deadline: Instant::now() + Duration::from_secs(20),
    };
    let mut report = UpdateReport {
        state: UpdateState::Detached,
        branch: None,
        upstream: None,
        version: version(&git, &head),
        target: None,
        target_version: None,
        pending_count: None,
        changes: Vec::new(),
        branches: Vec::new(),
        local_branches: Vec::new(),
        history: log(&git, "-200", &head)?,
        head,
        shallow,
        checked_at: None,
    };
    let mut tracking = None;
    for line in lines {
        let fields: Vec<_> = line.split('\t').collect();
        let [name, hash, symref, current, remote, merge, upstream] = fields.as_slice() else {
            return Err(());
        };
        if let Some(name) = name.strip_prefix("refs/remotes/")
            && symref.is_empty()
        {
            report.branches.push(GitBranch {
                name: name.to_owned(),
                hash: (*hash).to_owned(),
            });
        }
        if let Some(name) = name.strip_prefix("refs/heads/")
            && symref.is_empty()
        {
            report.local_branches.push(GitBranch {
                name: name.to_owned(),
                hash: (*hash).to_owned(),
            });
        }
        if *current == "*" {
            if *hash != report.head {
                return Err(());
            }
            report.state = UpdateState::NoUpstream;
            report.branch = name.strip_prefix("refs/heads/").map(str::to_owned);
            // branch.*.remote may itself be a path or a URL. Only accept a named remote.
            if !remote.is_empty()
                && !remote.starts_with(['.', '/', '-'])
                && !remote.contains([':', '@', '\\'])
                && upstream.starts_with("refs/remotes/")
                && let Some(branch) = merge.strip_prefix("refs/heads/")
            {
                report.upstream = Some(format!("{remote}/{branch}"));
                tracking = Some((*remote, *upstream));
            }
        }
    }
    let Some((remote, upstream)) = tracking else {
        // Resume is only possible when the branch contains the detached commit.
        if report.branch.is_none() {
            let refs = git.local(&[
                "for-each-ref",
                &format!("--contains={}", report.head),
                "--format=%(refname:strip=2)",
                "refs/heads",
            ])?;
            let containing: std::collections::HashSet<_> = refs.lines().collect();
            report
                .local_branches
                .retain(|b| containing.contains(b.name.as_str()));
        }
        return Ok(report);
    };
    let name = if refresh {
        if git.local(&["remote", "get-url", "--", remote]).is_err() {
            return Ok(report);
        }
        let Ok(output) = git.remote(&["ls-remote", "--heads", "--", remote]) else {
            report.state = UpdateState::Offline;
            return Ok(report);
        };
        report.branches = output
            .lines()
            .map(|line| {
                let (hash, name) = line.split_once("\trefs/heads/").ok_or(())?;
                if hash.len() != report.head.len() || !hash.bytes().all(|b| b.is_ascii_hexdigit()) {
                    return Err(());
                }
                Ok(GitBranch {
                    name: format!("{remote}/{name}"),
                    hash: hash.to_owned(),
                })
            })
            .collect::<Result<_, ()>>()?;
        report.upstream.as_deref().ok_or(())?
    } else {
        upstream.strip_prefix("refs/remotes/").ok_or(())?
    };
    let Some(target) = report
        .branches
        .iter()
        .find(|b| b.name == name)
        .map(|b| b.hash.clone())
    else {
        return Ok(report);
    };
    report.target = Some(target.clone());
    report.state = UpdateState::Incomplete;
    if report.head == target {
        report.target_version = report.version.clone();
        report.state = UpdateState::Current;
        report.pending_count = Some(0);
    } else if !refresh
        || git
            .local(&["cat-file", "-e", &format!("{target}^{{commit}}")])
            .is_ok()
    {
        compare(&git, &mut report, &target)?;
    } else {
        // We know the advertised SHA even if the target moves or the transfer fails.
        let _ = scratch::compare_remote(&git, &mut report, remote, &target);
    }
    Ok(report)
}

fn compare(git: &Git<'_>, report: &mut UpdateReport, target: &str) -> Result<(), ()> {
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
    let shallow = git.local(&["rev-parse", "--is-shallow-repository"])?;
    report.target_version = version(git, target);
    if left > 0 && right > 0 && shallow.trim() == "true" {
        // A shallow boundary can hide the common ancestor or even a fast-forward.
        return Ok(());
    }
    if right > 0 {
        report.changes = log(git, "-50", &format!("{}..{target}", report.head))?;
    }
    report.pending_count = Some(right);
    report.state = match (left, right) {
        (0, 0) => UpdateState::Current,
        (_, 0) => UpdateState::Ahead,
        (0, _) => UpdateState::Available,
        _ => UpdateState::Diverged,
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
