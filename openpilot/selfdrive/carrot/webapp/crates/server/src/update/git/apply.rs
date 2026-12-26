//! Check, download, check again, save, move. A refusal in the first check
//! costs no download, and a download is never thrown away.
mod prepare;
mod review;
use super::{
    Git, REFS,
    checkout::{Checked, Checkout, Record, valid_branch},
    command::Fault,
    named,
    origin::{INSTALLED, PREVIOUS, own_commits},
    position,
};
use crate::update::automatic::AutoPolicy;
use carrot_protocol::update::{GitAction, GitChange, GitOutcome, GitResult};
use std::{fs::File, path::Path, time::Duration};

/// A confirmed change with what the server knows about it.
#[derive(Clone, Copy)]
pub(in crate::update) struct Change<'a> {
    pub request: &'a GitChange,
    pub repository: [u8; 32],
    /// The distance to the target according to the last check.
    pub behind: Option<u32>,
    pub automatic: Option<AutoPolicy<'a>>,
}

/// With more commits missing, their history costs more than it is worth.
const HISTORY: u32 = 50;

#[derive(PartialEq)]
struct Upstream {
    remote: String,
    branch: String,
    tracking: String,
    /// The local branch does not follow it yet.
    repair: bool,
}

#[derive(PartialEq)]
struct Plan {
    record: Record,
    upstream: Option<Upstream>,
}

// Keep the native lock through the scheduler's last policy read.
pub(in crate::update) fn verified_checkout(
    root: &Path,
    lock_path: &Path,
    repository: [u8; 32],
    head: &str,
    branch: &str,
) -> Checked<File> {
    let repo = Checkout::open(git(root), lock_path)?;
    let now = position(root).map_err(|()| GitOutcome::Unknown)?;
    if super::repository_id(root) != Ok(repository)
        || !now.attached
        || now.head != head
        || now.branch.as_deref() != Some(branch)
    {
        return Err(GitOutcome::Conflict);
    }
    if repo.unfinished() || repo.changed()? {
        return Err(GitOutcome::Dirty);
    }
    Ok(repo.lock)
}

fn git(root: &Path) -> Git<'_> {
    // Each command has its own limit. This one only bounds the sum.
    Git::new(root, Duration::from_secs(3 * 3600))
}

/// Why this change needs the user, without downloading or changing anything.
pub(in crate::update) fn refusal(
    root: &Path,
    lock_path: &Path,
    request: &GitChange,
    repository: [u8; 32],
) -> Option<GitOutcome> {
    let check = || {
        let checkout = Checkout::open(git(root), lock_path)?;
        let plan = checkout.plan(request, repository)?;
        checkout.review(request, &plan)
    };
    check().err()
}

pub(in crate::update) fn apply(root: &Path, lock_path: &Path, change: Change<'_>) -> GitResult {
    let mut result = GitResult::new(GitOutcome::Unknown);
    let outcome = attempt(root, lock_path, change, &mut result.kept);
    if let Ok(now) = position(root) {
        result.outcome = match outcome {
            Ok(outcome) | Err(outcome) => outcome,
        };
        result.head = Some(now.head);
        result.branch = now.branch;
    }
    result
}

fn attempt(
    root: &Path,
    lock_path: &Path,
    change: Change<'_>,
    kept: &mut Option<String>,
) -> Checked<GitOutcome> {
    let request = change.request;
    let git = git(root);
    let checkout = Checkout::open(git, lock_path)?;
    let before = checkout.plan(request, change.repository)?;
    if request.action == GitAction::Cleanup {
        checkout.cleanup(&before.record)?;
        return Ok(GitOutcome::Unchanged);
    }
    checkout.review(request, &before)?;
    let Record {
        from, old, target, ..
    } = &before.record;
    let download = before
        .upstream
        .as_ref()
        .filter(|_| !checkout.has_history(target));
    drop(checkout);

    let source = match download {
        Some(upstream) => {
            let shallow = root
                .join(".git/shallow")
                .metadata()
                .is_ok_and(|m| m.len() > 0);
            Some(prepare::prepare(
                &git,
                &prepare::Request {
                    upstream,
                    head: from,
                    old: old.as_deref().filter(|old| old != from),
                    target,
                    shallow,
                    tip: request.action != GitAction::Install
                        && shallow
                        && change.behind.is_none_or(|n| n > HISTORY),
                },
            )?)
        }
        None => None,
    };

    let checkout = Checkout::open(git, lock_path)?;
    // Only a changed selection is a conflict. The job may have waited behind
    // a check, and someone may have used Git during the download.
    let plan = checkout.plan(request, change.repository)?;
    if plan != before {
        return Err(GitOutcome::Conflict);
    }
    check_policy(change.automatic)?;
    if let Some(source) = source {
        checkout.review(request, &plan)?;
        checkout.import(&source, target)?;
    }
    // Normal installs, including unattended ones, must be provable fast-forwards.
    // A shallow boundary, missing ancestry or remote rewind must never authorize a reset.
    if request.action == GitAction::Install
        && !checkout.git.is_ancestor(from, target, &checkout.lock)?
    {
        return Err(GitOutcome::Diverged);
    }
    let review = checkout.review(request, &plan)?;
    if request.action == GitAction::Recover {
        checkout.verify_official(&plan.record)?;
    }
    check_policy(change.automatic)?;
    let there = plan.record.from_branch == plan.record.branch && plan.record.from == *target;
    if there && !review.touched && !review.loses_something() {
        checkout.follow(&plan)?;
        checkout.retarget(request.action, &plan.record)?;
        return Ok(GitOutcome::Unchanged);
    }
    *kept = checkout.save(&plan, &review)?;
    checkout.follow(&plan)?;
    if *from != *target {
        checkout.run(&["update-ref", PREVIOUS, from])?;
    }
    checkout.advance(&plan.record)?;
    checkout.retarget(request.action, &plan.record)?;
    Ok(if there {
        GitOutcome::Unchanged
    } else {
        GitOutcome::Applied
    })
}

fn check_policy(automatic: Option<AutoPolicy<'_>>) -> Checked<()> {
    if let Some(policy) = automatic
        && (!crate::update::policy(policy.root, None)
            .map_err(|_| GitOutcome::Failed)?
            .auto_update_git_pull
            || !(policy.ready)())
    {
        return Err(GitOutcome::Conflict);
    }
    Ok(())
}

struct Branch {
    hash: String,
    upstream: String,
    tracking: String,
}

impl Checkout<'_> {
    fn branch(&self, name: &str) -> Checked<Option<Branch>> {
        let reference = format!("refs/heads/{name}");
        let refs = self.run(&["for-each-ref", REFS, &reference])?;
        for line in refs.lines() {
            let fields: Vec<_> = line.split('\t').collect();
            let [full, hash, symref, _, remote, merge, tracking] = fields.as_slice() else {
                return Err(GitOutcome::Failed);
            };
            if *full == reference {
                if !symref.is_empty() {
                    return Err(GitOutcome::Failed);
                }
                let branch = merge.strip_prefix("refs/heads/").unwrap_or_default();
                return Ok(Some(Branch {
                    hash: (*hash).into(),
                    upstream: format!("{remote}/{branch}"),
                    tracking: (*tracking).into(),
                }));
            }
        }
        Ok(None)
    }

    /// Whether a ref already holds this commit with everything it needs.
    fn has_history(&self, target: &str) -> bool {
        self.run(&[
            "for-each-ref",
            "--count=1",
            &format!("--contains={target}"),
            "--format=%(refname)",
            "refs/heads",
            "refs/remotes",
            "refs/carrot",
        ])
        .is_ok_and(|refs| !refs.is_empty())
    }

    fn plan(&self, request: &GitChange, repository: [u8; 32]) -> Checked<Plan> {
        // A new checkout or new remote at this path must not inherit a
        // previous acceptance.
        match super::repository_id(self.git.root) {
            Ok(current) if current == repository => {}
            Ok(_) => return Err(GitOutcome::Conflict),
            Err(()) => return Err(GitOutcome::Unknown),
        }
        let now = position(self.git.root).map_err(|()| GitOutcome::Unknown)?;
        let target = request.target.as_str();
        if now.head != request.head
            || now.branch != request.branch
            || target.len() != now.head.len()
            || !target.bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err(GitOutcome::Conflict);
        }
        let name = request.name.as_deref();
        let mut upstream = None;
        let (branch, old) = match request.action {
            GitAction::Cleanup | GitAction::Repair => {
                if name.is_some()
                    || target != now.head
                    || !now.attached
                        && (request.action == GitAction::Cleanup || now.branch.is_some())
                {
                    return Err(GitOutcome::Conflict);
                }
                (now.branch.clone(), Some(now.head.clone()))
            }
            GitAction::Recover => {
                let branch = name
                    .and_then(super::official::branch_name)
                    .filter(|branch| valid_branch(&self.git, branch))
                    .ok_or(GitOutcome::Conflict)?;
                super::official::verify_url(&self.git)?;
                let existing = self.branch(branch)?;
                if existing.is_none() {
                    self.check_name(branch)?;
                }
                upstream = Some(Upstream {
                    remote: super::official::URL.into(),
                    branch: branch.into(),
                    tracking: format!("refs/remotes/origin/{branch}"),
                    repair: true,
                });
                (Some(branch.to_owned()), existing.map(|b| b.hash))
            }
            GitAction::Install | GitAction::Switch => {
                let name = name.ok_or(GitOutcome::Conflict)?;
                let (remote, branch) = name.split_once('/').ok_or(GitOutcome::Conflict)?;
                if !named(remote) || !valid_branch(&self.git, branch) {
                    return Err(GitOutcome::Conflict);
                }
                // An install respects a differently named upstream. Only an
                // explicit switch selects a new local name.
                let local = if request.action == GitAction::Switch {
                    branch
                } else {
                    request.branch.as_deref().ok_or(GitOutcome::Conflict)?
                };
                let existing = self.branch(local)?;
                let followed = existing
                    .as_ref()
                    .filter(|b| b.tracking.starts_with("refs/remotes/"));
                if request.action != GitAction::Switch
                    && followed.is_some_and(|b| b.upstream != name)
                {
                    return Err(GitOutcome::Conflict);
                }
                if existing.is_none() {
                    self.check_name(local)?;
                }
                let followed = followed.filter(|b| b.upstream == name);
                upstream = Some(Upstream {
                    remote: remote.into(),
                    branch: branch.into(),
                    tracking: followed
                        .map_or_else(|| format!("refs/remotes/{name}"), |b| b.tracking.clone()),
                    repair: followed.is_none(),
                });
                (Some(local.to_owned()), existing.map(|b| b.hash))
            }
            GitAction::Restore if name.is_none() => {
                if !self.is_commit(target) || !self.offered(target, &now.head)? {
                    return Err(GitOutcome::Conflict);
                }
                (None, None)
            }
            GitAction::Resume => {
                let name = name.ok_or(GitOutcome::Conflict)?;
                if !valid_branch(&self.git, name) {
                    return Err(GitOutcome::Conflict);
                }
                let local = self.branch(name)?.ok_or(GitOutcome::Conflict)?;
                if local.hash != target {
                    return Err(GitOutcome::Conflict);
                }
                (Some(name.to_owned()), Some(local.hash))
            }
            GitAction::Restore => return Err(GitOutcome::Conflict),
        };
        Ok(Plan {
            record: Record {
                from: now.head,
                from_branch: now.branch.filter(|_| now.attached),
                branch,
                old,
                target: target.to_owned(),
            },
            upstream,
        })
    }

    /// Only the installed history and the version before it can be restored.
    fn offered(&self, target: &str, head: &str) -> Checked<bool> {
        if self.git.is_ancestor(target, head, &self.lock)? {
            return Ok(true);
        }
        Ok(self.is_commit(PREVIOUS) && self.git.is_ancestor(target, PREVIOUS, &self.lock)?)
    }

    /// Git cannot store `dev` next to `dev/x`. Never delete a local branch for it.
    fn check_name(&self, local: &str) -> Checked<()> {
        let refs = self.run(&["for-each-ref", "--format=%(refname:strip=2)", "refs/heads"])?;
        if refs.lines().any(|other| clash(other, local)) {
            return Err(GitOutcome::Failed);
        }
        Ok(())
    }

    /// Let the local branch follow the remote one, and note the new tip.
    fn follow(&self, plan: &Plan) -> Checked<()> {
        let (Some(upstream), Some(local)) = (&plan.upstream, &plan.record.branch) else {
            return Ok(());
        };
        let Upstream {
            remote,
            branch,
            tracking,
            repair,
        } = upstream;
        let remote = if remote == super::official::URL {
            self.run(&[
                "config",
                "--replace-all",
                "remote.origin.url",
                super::official::URL,
            ])?;
            self.run(&[
                "config",
                "--replace-all",
                "remote.origin.fetch",
                "+refs/heads/*:refs/remotes/origin/*",
            ])?;
            if self.run(&["remote", "get-url", "origin"])?.trim() != super::official::URL {
                return Err(GitOutcome::Conflict);
            }
            &String::from("origin")
        } else {
            remote
        };
        if *repair {
            let refs = self.run(&["for-each-ref", "--format=%(refname)", "refs/remotes"])?;
            let from = &plan.record.from;
            for stale in refs.lines().filter(|other| clash(other, tracking)) {
                // Its log may be the only proof that HEAD came from the remote.
                if own_commits(|args| self.run(args), self.git.root, from, &[])? == 0 {
                    self.run(&["update-ref", INSTALLED, from])?;
                }
                self.run(&["update-ref", "--no-deref", "-d", stale])?;
            }
            self.run(&["update-ref", INSTALLED, &plan.record.target])?;
            // A single-branch clone lacks a fetch mapping for this branch. Add
            // only this one, preserving every existing refspec.
            let specs = self
                .run(&["config", "--get-all", &format!("remote.{remote}.fetch")])
                .unwrap_or_default();
            let exact = format!("refs/heads/{branch}:{tracking}");
            let all = format!("refs/heads/*:refs/remotes/{remote}/*");
            if !specs.lines().any(|spec| {
                let spec = spec.trim_start_matches('+');
                spec == exact || spec == all
            }) {
                self.run(&["remote", "set-branches", "--add", "--", remote, branch])?;
            }
            for (key, value) in [
                ("remote", remote.clone()),
                ("merge", format!("refs/heads/{branch}")),
            ] {
                let key = format!("branch.{local}.{key}");
                self.run(&["config", "--replace-all", &key, &value])?;
            }
        }
        // Replace a symbolic ref itself. It must never redirect this write.
        self.run(&["update-ref", "--no-deref", tracking, &plan.record.target])?;
        Ok(())
    }
}

fn clash(a: &str, b: &str) -> bool {
    let below = |long: &str, short: &str| {
        long.strip_prefix(short)
            .is_some_and(|rest| rest.starts_with('/'))
    };
    below(a, b) || below(b, a)
}
