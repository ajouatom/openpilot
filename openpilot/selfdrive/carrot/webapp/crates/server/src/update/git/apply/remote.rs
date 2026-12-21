use super::{Checked, Checkout, GitAction, GitChange, GitOutcome};
use crate::update::git::REFS;

#[derive(PartialEq)]
pub(super) struct Branch {
    pub hash: String,
    upstream: String,
    tracking: String,
}

impl Checkout<'_> {
    pub(super) fn branch(&self, name: &str) -> Checked<Option<Branch>> {
        let reference = format!("refs/heads/{name}");
        let refs = self.local(&["for-each-ref", REFS, &reference])?;
        for line in refs.lines() {
            let fields: Vec<_> = line.split('\t').collect();
            let [full, hash, symref, _, remote, merge, tracking] = fields.as_slice() else {
                return Err(GitOutcome::Failed);
            };
            if *full == reference {
                if !symref.is_empty() {
                    return Err(GitOutcome::Conflict);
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

    pub(super) fn update(&self, request: &GitChange, name: &str) -> Checked<String> {
        let (remote, branch) = name.split_once('/').ok_or(GitOutcome::Conflict)?;
        if remote.is_empty()
            || remote.starts_with(['.', '-'])
            || remote.contains([':', '@', '\\'])
            || self.local(&["remote", "get-url", "--", remote]).is_err()
        {
            return Err(GitOutcome::Conflict);
        }
        self.validate_branch(branch)?;
        let current = request.branch.as_deref().ok_or(GitOutcome::Conflict)?;
        // An install respects a differently named upstream. Only an explicit
        // switch selects a new local name.
        let local = if request.action == GitAction::Install {
            current
        } else {
            branch
        };
        let existing = self.branch(local)?;
        let tracking = match &existing {
            Some(b) if b.upstream == name && b.tracking.starts_with("refs/remotes/") => {
                b.tracking.clone()
            }
            None if request.action == GitAction::Switch => format!("refs/remotes/{name}"),
            _ => return Err(GitOutcome::Conflict),
        };
        let target = request.target.as_str();
        self.fetch(remote, branch, &tracking, target, existing.is_none())?;
        if let Some(b) = &existing {
            self.ancestor(&b.hash, target)?;
        }
        // A network transfer can take time. Recheck both sides before making
        // any change to the active checkout.
        self.clean()?;
        if self.position()? != (request.head.clone(), request.branch.clone())
            || self.branch(local)? != existing
        {
            return Err(GitOutcome::Conflict);
        }
        if let Some(b) = existing {
            if local != current {
                self.switch(&["--", local])?;
                if self.position()? != (b.hash.clone(), Some(local.to_owned())) {
                    return Err(GitOutcome::Conflict);
                }
            }
            if b.hash != target
                && self
                    .local(&[
                        "-c",
                        "submodule.recurse=false",
                        "merge",
                        "--ff-only",
                        "--no-autostash",
                        "--no-overwrite-ignore",
                        "--no-stat",
                        target,
                    ])
                    .is_err()
            {
                // A local file can block the second step of a branch change.
                // Return to the original branch only if neither tip has moved.
                if local != current
                    && self.clean().is_ok()
                    && self.position()? == (b.hash, Some(local.to_owned()))
                    && self
                        .branch(current)?
                        .is_some_and(|old| old.hash == request.head)
                {
                    self.switch(&["--", current])?;
                }
                return Err(GitOutcome::Conflict);
            }
        } else {
            // Single-branch clones lack a fetch mapping for the selected head.
            // Add only this branch, preserving every existing refspec.
            let specs = self.local(&["config", "--get-all", &format!("remote.{remote}.fetch")])?;
            let exact = format!("refs/heads/{branch}:{tracking}");
            let all = format!("refs/heads/*:refs/remotes/{remote}/*");
            if !specs.lines().any(|s| {
                let s = s.trim_start_matches('+');
                s == exact || s == all
            }) {
                self.local(&["remote", "set-branches", "--add", "--", remote, branch])?;
            }
            self.switch(&["-c", local, "--track", &tracking])?;
        }
        let installed = self.branch(local)?.ok_or(GitOutcome::Failed)?;
        if installed.upstream != name || installed.tracking != tracking || installed.hash != target
        {
            return Err(GitOutcome::Failed);
        }
        Ok(local.to_owned())
    }

    fn fetch(
        &self,
        remote: &str,
        branch: &str,
        tracking: &str,
        target: &str,
        new: bool,
    ) -> Checked<()> {
        let upstream = format!("refs/heads/{branch}");
        let advertised = self
            .git
            .locked(
                &["ls-remote", "--heads", "--", remote, &upstream],
                true,
                &self.lock,
            )
            .map_err(|_| GitOutcome::Offline)?;
        if !advertised
            .lines()
            .any(|l| l.split_once('\t') == Some((target, upstream.as_str())))
        {
            return Err(GitOutcome::Conflict);
        }
        // Never allow a symbolic tracking ref to redirect the fetch into a local branch.
        if self
            .local(&["symbolic-ref", "--quiet", "--no-recurse", tracking])
            .is_ok()
        {
            return Err(GitOutcome::Conflict);
        }
        let spec = format!("{upstream}:{tracking}");
        let mut args = vec![
            "fetch",
            "--no-tags",
            "--no-write-fetch-head",
            "--no-auto-maintenance",
            "--no-recurse-submodules",
            "--no-prune",
            "--refmap=",
        ];
        // A depth-limited fetch on an existing branch can sever the very
        // ancestry needed for --ff-only. Limit only a previously absent tip.
        if new
            && self
                .local(&["rev-parse", "--is-shallow-repository"])?
                .trim()
                == "true"
            && self.local(&["cat-file", "-e", target]).is_err()
        {
            args.push("--depth=1");
        }
        args.extend_from_slice(&["--", remote, &spec]);
        self.git
            .locked(&args, true, &self.lock)
            .map_err(|_| GitOutcome::Failed)?;
        if self
            .local(&["rev-parse", "--verify", &format!("{tracking}^{{commit}}")])?
            .trim()
            != target
        {
            return Err(GitOutcome::Conflict);
        }
        Ok(())
    }
}
