//! Nothing in this phase writes to the installed repository or holds its lock.
use super::{Checked, Git, GitAction, GitChange, GitOutcome};
use crate::update::git::{Fingerprint, fingerprint, repository_id, scratch::Scratch};
use std::path::Path;

const CANDIDATE: &str = "refs/heads/candidate";
const MAX_INSTALL_PACK: u64 = 256 * 1024 * 1024;

pub(super) struct Prepared {
    before: Fingerprint,
    source: Scratch,
}

fn available(path: &Path) -> Checked<u64> {
    let fs = rustix::fs::statvfs(path).map_err(|_| GitOutcome::Failed)?;
    Ok(fs.f_bavail.saturating_mul(fs.f_frsize))
}

pub(super) fn prepare(
    installed: &Git<'_>,
    request: &GitChange,
    repository: [u8; 32],
) -> Checked<Option<Prepared>> {
    if !matches!(request.action, GitAction::Install | GitAction::Switch) {
        return Ok(None);
    }
    let current = request.branch.as_deref().ok_or(GitOutcome::Conflict)?;
    let (remote, branch) = request
        .name
        .as_deref()
        .and_then(|n| n.split_once('/'))
        .ok_or(GitOutcome::Conflict)?;
    if remote.is_empty()
        || remote.starts_with(['.', '-'])
        || remote.contains([':', '@', '\\'])
        || !super::valid_branch(installed, branch)
        || repository_id(installed.root) != Ok(repository)
    {
        return Err(GitOutcome::Conflict);
    }
    let before = fingerprint(installed.root).map_err(|_| GitOutcome::Unknown)?;
    let head = &before.base.head;
    if head != &request.head
        || request.target.len() != head.len()
        || !request.target.bytes().all(|b| b.is_ascii_hexdigit())
        || super::super::position(installed.root) != Ok((head.clone(), request.branch.clone()))
    {
        return Err(GitOutcome::Conflict);
    }
    let local = if request.action == GitAction::Install {
        current
    } else {
        branch
    };
    let destination = format!("refs/heads/{local}");
    let existing = before.refs.lines().find_map(|line| {
        let (name, details) = line.split_once('\t')?;
        if name != destination {
            return None;
        }
        details.split_once('\t').map(|(hash, _)| hash)
    });
    let source = Scratch::new(installed, remote, head, before.base.shallow)
        .map_err(|_| GitOutcome::Failed)?;
    let git = source.git(installed);
    let path = Path::new(source.path().map_err(|_| GitOutcome::Failed)?);
    // Leave room for a second copy of the pack and for unpacking the worktree.
    let limit = MAX_INSTALL_PACK
        .min(available(path)? / 3)
        .min(available(installed.root)? / 3);
    if limit == 0 {
        return Err(GitOutcome::Failed);
    }
    let upstream = format!("refs/heads/{branch}");
    let refspec = format!("{upstream}:{CANDIDATE}");
    let mut args = vec![
        "-c",
        "fetch.unpackLimit=1",
        "fetch",
        "--no-tags",
        "--no-write-fetch-head",
        "--no-auto-maintenance",
        "--no-recurse-submodules",
    ];
    if let Some(old) = existing {
        if old != head {
            git.local(&["update-ref", "refs/heads/destination", old])
                .map_err(|_| GitOutcome::Failed)?;
        }
    } else if before.base.shallow
        && installed
            .local(&["cat-file", "-e", &request.target])
            .is_err()
    {
        // Never cut an existing branch's history to fit a depth bound.
        args.push("--depth=1");
    }
    args.extend(["--", "source", &refspec]);
    let download = git.prepare(&args, limit);
    if download.is_ok()
        && git
            .local(&["rev-parse", "--verify", CANDIDATE])
            .map_err(|_| GitOutcome::Failed)?
            .trim()
            != request.target
    {
        return Err(GitOutcome::Conflict);
    }
    // Only the named remote is consulted, once more, just before taking the lock.
    let advertised = installed
        .remote(&["ls-remote", "--heads", "--", remote, &upstream])
        .map_err(|_| GitOutcome::Offline)?;
    if !advertised
        .lines()
        .any(|l| l.split_once('\t') == Some((&request.target, &upstream)))
    {
        return Err(GitOutcome::Conflict);
    }
    // A reachable server advertising the same commit does not explain a
    // failed download. In particular a pack limit is not an offline state.
    download.map_err(|_| GitOutcome::Failed)?;
    Ok(Some(Prepared { before, source }))
}

impl Prepared {
    pub(super) fn verify(&self, root: &Path) -> Checked<()> {
        if fingerprint(root).map_err(|_| GitOutcome::Unknown)? != self.before {
            return Err(GitOutcome::Conflict);
        }
        Ok(())
    }

    pub(super) fn import(&self, checkout: &super::Checkout<'_>, target: &str) -> Checked<()> {
        let path = self.source.path().map_err(|_| GitOutcome::Failed)?;
        // No destination ref. A failed ancestry check must not publish a tracking tip.
        checkout
            .git
            .import(
                &[
                    "fetch",
                    "--no-tags",
                    "--no-write-fetch-head",
                    "--no-auto-maintenance",
                    "--no-recurse-submodules",
                    "--no-prune",
                    "--refmap=",
                    "--update-shallow",
                    "--",
                    path,
                    CANDIDATE,
                ],
                &checkout.lock,
            )
            .map_err(|_| GitOutcome::Failed)?;
        if checkout.local(&["cat-file", "-t", target])?.trim() != "commit" {
            return Err(GitOutcome::Conflict);
        }
        Ok(())
    }
}
