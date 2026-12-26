//! Official recovery is separate from ordinary remote selection.
use super::{
    Git, advertised_branches,
    checkout::{Checked, Checkout, Record},
    position,
};
use carrot_protocol::{
    ErrorCode,
    update::{GitAction, GitBranch, GitOutcome},
};
use std::{fs, path::Path, time::Duration};

pub(in crate::update) const RECOVERY: &str = "carrot-official";
pub(super) const URL: &str = "https://github.com/ajouatom/openpilot.git";
pub(super) fn branch_name(name: &str) -> Option<&str> {
    let (remote, branch) = name.split_once('/')?;
    (remote == RECOVERY && !branch.is_empty()).then_some(branch)
}

pub(super) fn verify_url(git: &Git<'_>) -> Checked<()> {
    if git
        .local(&["ls-remote", "--get-url", "--", URL])
        .map_err(|_| GitOutcome::Failed)?
        .trim()
        != URL
    {
        return Err(GitOutcome::Conflict);
    }
    Ok(())
}

pub(in crate::update) fn recovery_branches(root: &Path) -> Result<Vec<GitBranch>, ErrorCode> {
    let now = position(root).map_err(|_| ErrorCode::Unavailable)?;
    let git = Git::new(root, Duration::from_secs(60));
    verify_url(&git).map_err(|_| ErrorCode::Conflict)?;
    let mut list =
        advertised_branches(&git, URL, now.head.len()).map_err(|_| ErrorCode::Unavailable)?;
    list.retain_mut(|row| {
        let Some(name) = row.name.strip_prefix(URL).and_then(|s| s.strip_prefix('/')) else {
            return false;
        };
        if name.starts_with('-') {
            return false;
        }
        row.name = format!("{RECOVERY}/{name}");
        true
    });
    list.sort_by_key(|b| branch_name(&b.name) != now.branch.as_deref());
    Ok(list)
}

impl Checkout<'_> {
    pub(super) fn verify_official(&self, record: &Record) -> Checked<()> {
        let name = record.branch.as_deref().ok_or(GitOutcome::Conflict)?;
        verify_url(&self.git)?;
        let reference = format!("refs/heads/{name}");
        let tip = self
            .git
            .remote(&["ls-remote", "--heads", "--", URL, &reference])
            .map_err(|_| GitOutcome::Offline)?;
        if tip.trim_end() != format!("{}\t{reference}", record.target) {
            return Err(GitOutcome::Conflict);
        }
        Ok(())
    }

    pub(super) fn retarget(&self, action: GitAction, record: &Record) -> Checked<()> {
        if !matches!(
            action,
            GitAction::Switch | GitAction::Recover | GitAction::Resume
        ) {
            return Ok(());
        }
        let branch = record.branch.as_deref().ok_or(GitOutcome::Conflict)?;
        if action == GitAction::Recover
            && self
                .run(&["rev-parse", "--verify", "@{upstream}^{commit}"])?
                .trim()
                != record.target
        {
            return Err(GitOutcome::Conflict);
        }
        // Only a device checkout (or its isolated mirror) owns sibling Params.
        if !self.git.root.ends_with("data/openpilot") {
            return Ok(());
        }
        let data = self.git.root.parent().ok_or(GitOutcome::Failed)?;
        let writer = carrot_platform::SettingsWriter::open(&data.join("params"), "d")
            .map_err(|_| GitOutcome::Failed)?;
        writer
            .set_updater_target(branch)
            .map_err(|_| GitOutcome::Failed)?;
        match fs::remove_file(data.join("safe_staging/finalized/.overlay_consistent")) {
            Ok(()) => Ok(()),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
            Err(_) => Err(GitOutcome::Failed),
        }
    }

    pub(super) fn cleanup(&self, record: &Record) -> Checked<()> {
        let current = record.from_branch.as_deref().ok_or(GitOutcome::Conflict)?;
        if self.run(&["remote"])?.trim().is_empty() || self.unfinished() {
            return Err(GitOutcome::Conflict);
        }
        self.git.fetch_prune(&self.lock)?;
        if self.run(&["symbolic-ref", "--short", "HEAD"])?.trim() != current
            || self.run(&["rev-parse", "HEAD"])?.trim() != record.from
        {
            return Err(GitOutcome::Conflict);
        }
        let used = self.run(&["worktree", "list", "--porcelain"])?;
        let heads = self.run(&[
            "for-each-ref",
            "--format=%(refname)%09%(objectname)%09%(symref)",
            "refs/heads",
        ])?;
        let mut remove = vec![];
        for line in heads.lines() {
            let mut parts = line.split('\t');
            let reference = parts.next().ok_or(GitOutcome::Failed)?;
            let tip = parts.next().ok_or(GitOutcome::Failed)?;
            let name = reference
                .strip_prefix("refs/heads/")
                .ok_or(GitOutcome::Failed)?;
            if name == current
                || parts.next() != Some("")
                || used
                    .lines()
                    .any(|s| s.strip_prefix("branch ") == Some(reference))
            {
                continue;
            }
            let contains = format!("--contains={tip}");
            if self
                .run(&[
                    "for-each-ref",
                    "--count=1",
                    "--format=%(refname)",
                    &contains,
                    "refs/remotes",
                ])?
                .trim()
                .is_empty()
            {
                self.run(&["update-ref", &format!("refs/carrot/sync/{tip}/{name}"), tip])?;
            }
            remove.push((name, tip));
        }
        for (name, tip) in remove {
            if self
                .run(&["rev-parse", "--verify", &format!("refs/heads/{name}")])?
                .trim()
                != tip
            {
                return Err(GitOutcome::Conflict);
            }
            self.run(&["branch", "-D", "--", name])?;
        }
        Ok(())
    }
}

#[test]
fn recovery_requires_an_explicit_official_branch() {
    assert_eq!(branch_name("carrot-official/topic/a"), Some("topic/a"));
    assert_eq!(branch_name("origin/topic"), None);
    assert_eq!(branch_name("carrot-official/"), None);
}

#[test]
fn branch_change_invalidates_old_staging_and_requires_params() {
    let root = std::env::temp_dir().join(format!("cw-target-{:016x}", getrandom::u64().unwrap()));
    let data = root.join("data");
    let repo = data.join("openpilot");
    let params = data.join("params/d");
    let marker = data.join("safe_staging/finalized/.overlay_consistent");
    fs::create_dir_all(marker.parent().unwrap()).unwrap();
    fs::write(&marker, b"ready").unwrap();
    let checkout = Checkout {
        git: Git::new(&repo, Duration::from_secs(5)),
        lock: fs::File::create(root.join("lock")).unwrap(),
    };
    let record = Record {
        from: "a".into(),
        from_branch: Some("old".into()),
        branch: Some("carrot-wip".into()),
        old: None,
        target: "b".into(),
    };
    assert!(checkout.retarget(GitAction::Switch, &record).is_err());
    fs::create_dir_all(&params).unwrap();
    checkout.retarget(GitAction::Restore, &record).unwrap();
    assert!(marker.exists());
    checkout.retarget(GitAction::Switch, &record).unwrap();
    assert!(!marker.exists());
    assert_eq!(
        fs::read_to_string(params.join("UpdaterTargetBranch")).unwrap(),
        "carrot-wip"
    );
    fs::remove_dir_all(root).unwrap();
}
