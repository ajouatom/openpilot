//! Serialize with the launcher and native updater. The lock is never removed or
//! explicitly unlocked: a surviving Git child retains its copy until it exits.
mod prepare;
mod remote;
use prepare::Prepared;

use super::Git;
use crate::update::automatic::AutoPolicy;
use carrot_protocol::update::{GitAction, GitChange, GitOutcome, GitResult};
use rustix::fs::{Mode, OFlags, open};
use std::{
    fs::File,
    path::Path,
    time::{Duration, Instant},
};

type Checked<T> = Result<T, GitOutcome>;
struct Checkout<'a> {
    git: Git<'a>,
    lock: File,
}

pub(super) fn checkout_lock(lock_path: &Path) -> Checked<File> {
    let fd = open(
        lock_path,
        OFlags::CREATE | OFlags::RDWR | OFlags::CLOEXEC | OFlags::NOFOLLOW | OFlags::NONBLOCK,
        Mode::from_raw_mode(0o600),
    )
    .map_err(|_| GitOutcome::Unknown)?;
    let lock = File::from(fd);
    if !lock.metadata().is_ok_and(|m| m.is_file()) {
        return Err(GitOutcome::Unknown);
    }
    carrot_platform::lock_exclusive(&lock, Duration::from_millis(500)).map_err(|e| {
        if e == rustix::io::Errno::WOULDBLOCK {
            GitOutcome::Busy
        } else {
            GitOutcome::Unknown
        }
    })?;
    Ok(lock)
}

// Keep the native lock through the scheduler's last policy read.
pub(in crate::update) fn verified_checkout(
    root: &Path,
    lock_path: &Path,
    repository: [u8; 32],
    head: &str,
    branch: &str,
) -> Checked<File> {
    let repo = Checkout {
        git: Git {
            root,
            scratch: None,
            deadline: Instant::now() + Duration::from_secs(6),
        },
        lock: checkout_lock(lock_path)?,
    };
    if super::repository_id(root) != Ok(repository) {
        return Err(GitOutcome::Conflict);
    }
    let (actual_head, actual_branch) = repo.position()?;
    if actual_head != head || actual_branch.as_deref() != Some(branch) {
        return Err(GitOutcome::Conflict);
    }
    repo.clean()?;
    Ok(repo.lock)
}

fn valid_branch(git: &Git<'_>, name: &str) -> bool {
    name != "@"
        && !name.contains("@{")
        && git.local(&["check-ref-format", "--branch", name]).is_ok()
}

pub(in crate::update) fn apply(
    root: &Path,
    lock_path: &Path,
    request: &GitChange,
    repository: [u8; 32],
    auto_policy: Option<AutoPolicy<'_>>,
) -> GitResult {
    let mut result = GitResult::new(GitOutcome::Unknown);
    let git = Git {
        root,
        scratch: None,
        deadline: Instant::now() + Duration::from_secs(150),
    };
    let prepared = prepare::prepare(&git, request, repository);
    let lock = match checkout_lock(lock_path) {
        Ok(file) => file,
        Err(reason) => return GitResult::new(reason),
    };
    if !root.join(".git").exists() {
        return result;
    }
    let mut repo = Checkout { git, lock };
    if repo.local(&["rev-parse", "--show-prefix"]).as_deref() != Ok("\n") {
        return result;
    }
    // The job may have waited behind a remote check. A new checkout or new
    // remote at this path must not inherit a previous acceptance.
    let expected = match super::repository_id(root) {
        Ok(current) if current == repository => {
            prepared.as_ref().map_err(|e| *e).and_then(|stage| {
                if let Some(stage) = stage {
                    stage.verify(root)?;
                }
                repo.change(request, stage.as_ref(), auto_policy)
            })
        }
        Ok(_) => Err(GitOutcome::Conflict),
        Err(()) => Err(GitOutcome::Unknown),
    };
    // Even a timed-out command can have updated the worktree or HEAD. Give
    // reconciliation an independent budget before releasing the shared lock.
    repo.git.deadline = Instant::now() + Duration::from_secs(6);
    let Ok((head, branch)) = repo.position() else {
        return result;
    };
    result.outcome = match expected {
        Err(reason) => reason,
        Ok(wanted) if head != request.target || branch != wanted => GitOutcome::Failed,
        Ok(_) if repo.clean().is_err() => GitOutcome::Failed,
        Ok(_) if head == request.head && branch == request.branch => GitOutcome::Unchanged,
        Ok(_) => GitOutcome::Applied,
    };
    result.head = Some(head);
    result.branch = branch;
    result
}

impl Checkout<'_> {
    fn local(&self, args: &[&str]) -> Checked<String> {
        self.git
            .locked(args, &self.lock)
            .map_err(|_| GitOutcome::Failed)
    }

    fn position(&self) -> Checked<(String, Option<String>)> {
        let head = self.local(&["rev-parse", "--verify", "HEAD^{commit}"])?;
        let branch = self.local(&["branch", "--show-current"])?;
        let branch = branch.trim_end();
        Ok((
            head.trim_end().to_owned(),
            (!branch.is_empty()).then(|| branch.to_owned()),
        ))
    }

    fn clean(&self) -> Checked<()> {
        let dir = self.local(&["rev-parse", "--absolute-git-dir"])?;
        let dir = Path::new(dir.trim_end());
        for name in [
            "index.lock",
            "HEAD.lock",
            "config.lock",
            "shallow.lock",
            "MERGE_HEAD",
            "CHERRY_PICK_HEAD",
            "REVERT_HEAD",
            "REBASE_HEAD",
            "BISECT_LOG",
            "rebase-apply",
            "rebase-merge",
            "sequencer",
        ] {
            // Recovery of a possibly abandoned lock belongs to the native updater.
            if dir
                .join(name)
                .symlink_metadata()
                .is_err_and(|e| e.kind() == std::io::ErrorKind::NotFound)
            {
                continue;
            }
            return Err(GitOutcome::Busy);
        }
        if !self
            .local(&[
                "status",
                "--porcelain=v1",
                "--untracked-files=no",
                "--ignore-submodules=none",
            ])?
            .is_empty()
        {
            return Err(GitOutcome::Dirty);
        }
        Ok(())
    }

    fn ancestor(&self, old: &str, new: &str) -> Checked<()> {
        if self
            .git
            .is_ancestor(old, new, &self.lock)
            .map_err(|_| GitOutcome::Failed)?
        {
            return Ok(());
        }
        if self
            .local(&["rev-parse", "--is-shallow-repository"])?
            .trim()
            == "true"
        {
            return Err(GitOutcome::Incomplete);
        }
        Err(GitOutcome::Diverged)
    }

    fn switch(&self, args: &[&str]) -> Checked<()> {
        self.switch_with_mapping(args, None)
    }

    fn switch_with_mapping(&self, args: &[&str], mapping: Option<&str>) -> Checked<()> {
        let mut command = Vec::new();
        if let Some(mapping) = mapping {
            command.extend(["-c", mapping]);
        }
        command.extend([
            "switch",
            "--no-recurse-submodules",
            "--no-overwrite-ignore",
            "--no-guess",
        ]);
        command.extend_from_slice(args);
        self.local(&command).map_err(|_| GitOutcome::Conflict)?;
        Ok(())
    }

    fn change(
        &self,
        request: &GitChange,
        prepared: Option<&Prepared>,
        auto_policy: Option<AutoPolicy<'_>>,
    ) -> Checked<Option<String>> {
        let (head, branch) = self.position()?;
        let target = request.target.as_str();
        if head != request.head
            || branch != request.branch
            || target.len() != head.len()
            || !target.bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err(GitOutcome::Conflict);
        }
        self.clean()?;
        let name = request.name.as_deref();
        match request.action {
            GitAction::Install | GitAction::Switch => self
                .update(
                    request,
                    name.ok_or(GitOutcome::Conflict)?,
                    prepared.ok_or(GitOutcome::Conflict)?,
                    auto_policy,
                )
                .map(Some),
            GitAction::Restore if name.is_none() && branch.is_some() => {
                if self.local(&["cat-file", "-t", target]).as_deref() != Ok("commit\n") {
                    return Err(GitOutcome::Conflict);
                }
                self.ancestor(target, &head)?;
                self.switch(&["--detach", target])?;
                Ok(None)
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
                if branch.as_deref() == Some(name) {
                    return Ok(branch);
                }
                // Only a detached commit needs containment. Switching between
                // existing branches leaves both tips intact, even if divergent.
                if branch.is_none() {
                    self.ancestor(&head, target)?;
                }
                // Git switch needs the short name. Reject ambiguous names (e.g.
                // a matching tag) even if the repository disables warnings.
                let reference = self
                    .local(&[
                        "-c",
                        "core.warnAmbiguousRefs=true",
                        "rev-parse",
                        "--verify",
                        "--symbolic-full-name",
                        "--end-of-options",
                        name,
                    ])
                    .map_err(|_| GitOutcome::Conflict)?;
                if reference != format!("refs/heads/{name}\n")
                    || self.position()? != (head, branch)
                    || self.branch(name)?.is_none_or(|b| b.hash != target)
                {
                    return Err(GitOutcome::Conflict);
                }
                self.clean()?;
                self.switch(&["--", name])?;
                Ok(Some(name.to_owned()))
            }
            _ => Err(GitOutcome::Conflict),
        }
    }
}
