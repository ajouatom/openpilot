use super::{AutoPolicy, Checked, Checkout, GitAction, GitChange, GitOutcome, Prepared};
use crate::update::git::REFS;

#[derive(PartialEq)]
pub(super) struct Branch {
    pub hash: String,
    upstream: String,
    tracking: String,
}

fn check_policy(auto_policy: Option<AutoPolicy<'_>>) -> Checked<()> {
    if let Some(policy) = auto_policy
        && (!crate::update::policy(policy.root, None)
            .map_err(|_| GitOutcome::Failed)?
            .auto_update_git_pull
            || !(policy.ready)())
    {
        return Err(GitOutcome::Conflict);
    }
    Ok(())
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

    pub(super) fn update(
        &self,
        request: &GitChange,
        name: &str,
        prepared: &Prepared,
        auto_policy: Option<AutoPolicy<'_>>,
    ) -> Checked<String> {
        let (remote, branch) = name.split_once('/').ok_or(GitOutcome::Conflict)?;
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
        let prior = self.tracking_tip(&tracking)?;
        check_policy(auto_policy)?;
        prepared.import(self, target)?;
        if let Some(b) = &existing {
            self.ancestor(&b.hash, target)?;
        }
        // The local import can take time. Recheck before publishing any ref.
        self.clean()?;
        if self.position()? != (request.head.clone(), request.branch.clone())
            || self.branch(local)? != existing
        {
            return Err(GitOutcome::Conflict);
        }
        check_policy(auto_policy)?;
        self.local(&["update-ref", "--no-deref", &tracking, target, &prior])
            .map_err(|_| GitOutcome::Conflict)?;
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
                if local != current {
                    self.return_if_unchanged(request, local, &b.hash)?;
                }
                return Err(GitOutcome::Conflict);
            }
        } else {
            // Single-branch clones lack a fetch mapping for the selected head.
            // Add only this branch, preserving every existing refspec.
            let specs = self.local(&["config", "--get-all", &format!("remote.{remote}.fetch")])?;
            let exact = format!("refs/heads/{branch}:{tracking}");
            let all = format!("refs/heads/*:refs/remotes/{remote}/*");
            let add_mapping = !specs.lines().any(|s| {
                let s = s.trim_start_matches('+');
                s == exact || s == all
            });
            // Let switch check for conflicting local files before persisting
            // a fetch mapping in a single-branch clone.
            let mapping = format!("remote.{remote}.fetch=+{exact}");
            self.switch_with_mapping(
                &["-c", local, "--track", &tracking],
                add_mapping.then_some(&mapping),
            )?;
            if add_mapping
                && self
                    .local(&["remote", "set-branches", "--add", "--", remote, branch])
                    .is_err()
            {
                self.return_if_unchanged(request, local, target)?;
                return Err(GitOutcome::Failed);
            }
        }
        let installed = self.branch(local)?.ok_or(GitOutcome::Failed)?;
        if installed.upstream != name || installed.tracking != tracking || installed.hash != target
        {
            return Err(GitOutcome::Failed);
        }
        Ok(local.to_owned())
    }

    fn return_if_unchanged(&self, request: &GitChange, local: &str, expected: &str) -> Checked<()> {
        let current = request.branch.as_deref().ok_or(GitOutcome::Unknown)?;
        if self.clean().is_err()
            || self.position()? != (expected.to_owned(), Some(local.to_owned()))
            || self
                .branch(current)?
                .is_none_or(|old| old.hash != request.head)
        {
            return Err(GitOutcome::Unknown);
        }
        self.switch(&["--", current])?;
        if self.position()? != (request.head.clone(), request.branch.clone())
            || self.clean().is_err()
        {
            return Err(GitOutcome::Unknown);
        }
        Ok(())
    }

    fn tracking_tip(&self, tracking: &str) -> Checked<String> {
        // A symbolic tracking ref must never redirect an update into a local branch.
        if self
            .local(&["symbolic-ref", "--quiet", "--no-recurse", tracking])
            .is_ok()
        {
            return Err(GitOutcome::Conflict);
        }
        let refs = self.local(&[
            "for-each-ref",
            "--format=%(refname)%09%(objectname)",
            tracking,
        ])?;
        Ok(refs
            .lines()
            .filter_map(|line| line.split_once('\t'))
            .find_map(|(name, hash)| (name == tracking).then(|| hash.to_owned()))
            .unwrap_or_default())
    }
}
