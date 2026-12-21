//! Serialize with the launcher and native updater. The lock is never removed or
//! explicitly unlocked: a surviving Git child retains its copy until it exits.
mod remote;

use super::Git;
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

pub(in crate::update) fn apply(
    root: &Path,
    lock_path: &Path,
    request: &GitChange,
    repository: [u8; 32],
) -> GitResult {
    let mut result = GitResult {
        outcome: GitOutcome::Unknown,
        head: None,
        branch: None,
        job_id: None,
    };
    let Ok(fd) = open(
        lock_path,
        OFlags::CREATE | OFlags::RDWR | OFlags::CLOEXEC | OFlags::NOFOLLOW | OFlags::NONBLOCK,
        Mode::from_raw_mode(0o600),
    ) else {
        return result;
    };
    let lock = File::from(fd);
    if !lock.metadata().is_ok_and(|m| m.is_file()) || !root.join(".git").exists() {
        return result;
    }
    if let Err(error) = carrot_platform::lock_exclusive(&lock, Duration::from_millis(500)) {
        if error == rustix::io::Errno::WOULDBLOCK {
            result.outcome = GitOutcome::Busy;
        }
        return result;
    }
    let mut repo = Checkout {
        git: Git {
            root,
            scratch: None,
            deadline: Instant::now() + Duration::from_secs(150),
        },
        lock,
    };
    if repo.local(&["rev-parse", "--show-prefix"]).as_deref() != Ok("\n") {
        return result;
    }
    // The job may have waited behind a remote check. A new checkout or new
    // remote at this path must not inherit a previous acceptance.
    let expected = match super::repository_id(root) {
        Ok(current) if current == repository => repo.change(request),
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
            .locked(args, false, &self.lock)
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

    fn validate_branch(&self, name: &str) -> Checked<()> {
        if name == "@"
            || name.contains("@{")
            || self.local(&["check-ref-format", "--branch", name]).is_err()
        {
            return Err(GitOutcome::Conflict);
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
        let mut command = vec![
            "switch",
            "--no-recurse-submodules",
            "--no-overwrite-ignore",
            "--no-guess",
        ];
        command.extend_from_slice(args);
        self.local(&command).map_err(|_| GitOutcome::Conflict)?;
        Ok(())
    }

    fn change(&self, request: &GitChange) -> Checked<Option<String>> {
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
                .update(request, name.ok_or(GitOutcome::Conflict)?)
                .map(Some),
            GitAction::Restore if name.is_none() && branch.is_some() => {
                if self.local(&["cat-file", "-t", target]).as_deref() != Ok("commit\n") {
                    return Err(GitOutcome::Conflict);
                }
                self.ancestor(target, &head)?;
                self.switch(&["--detach", target])?;
                Ok(None)
            }
            GitAction::Resume if branch.is_none() => {
                let name = name.ok_or(GitOutcome::Conflict)?;
                self.validate_branch(name)?;
                let local = self.branch(name)?.ok_or(GitOutcome::Conflict)?;
                if local.hash != target {
                    return Err(GitOutcome::Conflict);
                }
                self.ancestor(&head, target)?;
                self.switch(&["--", name])?;
                Ok(Some(name.to_owned()))
            }
            _ => Err(GitOutcome::Conflict),
        }
    }
}
