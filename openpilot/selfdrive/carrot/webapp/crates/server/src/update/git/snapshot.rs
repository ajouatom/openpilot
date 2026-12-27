//! A history walk depends on its source and ancestry. The status badge
//! additionally depends on the other branches and their tracking refs.
use super::{Git, REFS};
use sha2::{Digest, Sha256};
use std::{collections::HashSet, fs, os::unix::fs::MetadataExt, path::Path, time::Duration};

#[derive(PartialEq)]
pub(super) struct Base {
    pub head: String,
    pub branch: Option<String>,
    pub shallow: bool,
    pub identity: [u8; 32],
}

#[derive(PartialEq)]
pub(in crate::update) struct Fingerprint {
    pub(super) base: Base,
    pub(super) refs: String,
    pub(super) unverified: Unverified,
}

/// Address edits deliberately leave tracking refs untouched. Even after a
/// restart, neither the default namespace nor custom fetch destinations can
/// vouch for the new address. Only an explicit comparison supplies fresh tips.
#[derive(PartialEq)]
pub(super) struct Unverified {
    pub(super) remotes: HashSet<String>,
    destinations: Vec<String>,
}

impl Unverified {
    fn read(git: &Git<'_>) -> Result<Self, ()> {
        let config = git.local(&["config", "--null", "--list"])?;
        let fields = config.split_terminator('\0').filter_map(|entry| {
            let (key, value) = entry.split_once('\n').unwrap_or((entry, "true"));
            let (name, field) = key.strip_prefix("remote.")?.rsplit_once('.')?;
            Some((name, field, value))
        });
        let remotes: HashSet<_> = fields
            .clone()
            .filter(|(_, field, value)| {
                *field == "carrotrequirecheck" && value.eq_ignore_ascii_case("true")
            })
            .map(|(name, _, _)| name.to_owned())
            .collect();
        let destinations = fields
            .filter_map(|(name, field, value)| {
                if field != "fetch" || !remotes.contains(name) {
                    return None;
                }
                let dest = value.split_once(':')?.1.strip_prefix("refs/remotes/")?;
                dest.split_once('/')
                    .is_none_or(|(remote, _)| remote != name)
                    .then(|| dest.to_owned())
            })
            .collect();
        Ok(Self {
            remotes,
            destinations,
        })
    }

    pub(super) fn tracking_ref(&self, name: &str) -> bool {
        name.split_once('/')
            .is_some_and(|(remote, _)| self.remotes.contains(remote))
            || self
                .destinations
                .iter()
                .any(|dest| match dest.split_once('*') {
                    Some((prefix, suffix)) => name.starts_with(prefix) && name.ends_with(suffix),
                    None => name == dest,
                })
    }
}

pub(in crate::update) fn fingerprint(root: &Path) -> Result<Fingerprint, ()> {
    let git = reader(root)?;
    Ok(Fingerprint {
        base: Base::read(&git)?,
        refs: git.local(&["for-each-ref", REFS, "refs/heads", "refs/remotes"])?,
        unverified: Unverified::read(&git)?,
    })
}

pub(super) fn reader(root: &Path) -> Result<Git<'_>, ()> {
    // Never discover a parent repository if the configured checkout disappears.
    if !root.join(".git").exists() {
        return Err(());
    }
    Ok(Git::new(root, Duration::from_secs(3)))
}

// A retry must still identify the original checkout after the installation
// has moved HEAD, updated tracking refs or deepened a shallow repository.
pub(in crate::update) fn repository_id(root: &Path) -> Result<[u8; 32], ()> {
    let git = reader(root)?;
    let dir = root.join(".git").metadata().map_err(|_| ())?;
    let mut digest = Sha256::new();
    digest.update(dir.dev().to_le_bytes());
    digest.update(dir.ino().to_le_bytes());
    digest.update(git.local(&["remote", "-v"])?);
    Ok(digest.finalize().into())
}

#[derive(Clone, Debug, PartialEq)]
pub(in crate::update) struct Position {
    pub head: String,
    /// During an unfinished rebase or bisect, the branch it started from.
    pub branch: Option<String>,
    pub attached: bool,
}

pub(in crate::update) fn position(root: &Path) -> Result<Position, ()> {
    let git = reader(root)?;
    let raw = git.local(&["rev-parse", "HEAD", "--symbolic-full-name", "HEAD"])?;
    let (head, reference) = raw.trim_end().split_once('\n').ok_or(())?;
    let attached = reference != "HEAD";
    Ok(Position {
        head: head.to_owned(),
        branch: branch(&git, reference)?,
        attached,
    })
}

fn branch(git: &Git<'_>, reference: &str) -> Result<Option<String>, ()> {
    if reference != "HEAD" {
        let name = reference.strip_prefix("refs/heads/").ok_or(())?;
        return Ok(Some(name.to_owned()));
    }
    let started = [
        "rebase-merge/head-name",
        "rebase-apply/head-name",
        "BISECT_START",
    ]
    .iter()
    .find_map(|file| fs::read_to_string(git.root.join(".git").join(file)).ok());
    Ok(started.and_then(|name| {
        let name = name.trim_end();
        let name = name.strip_prefix("refs/heads/").unwrap_or(name);
        let reference = format!("refs/heads/{name}");
        git.local(&["rev-parse", "--verify", "--quiet", &reference])
            .is_ok()
            .then(|| name.to_owned())
    }))
}

impl Base {
    pub(super) fn capture(root: &Path) -> Result<Self, ()> {
        Self::read(&reader(root)?)
    }

    fn read(git: &Git<'_>) -> Result<Self, ()> {
        let position = git.local(&[
            "rev-parse",
            "--path-format=absolute",
            "--git-common-dir",
            "--is-shallow-repository",
            "HEAD",
            "--symbolic-full-name",
            "HEAD",
        ])?;
        let mut lines = position.lines();
        let dir = Path::new(lines.next().ok_or(())?);
        let shallow: bool = lines.next().ok_or(())?.parse().map_err(|_| ())?;
        let head = lines.next().ok_or(())?.to_owned();
        let branch = branch(git, lines.next().ok_or(())?)?;
        let metadata = dir.metadata().map_err(|_| ())?;
        // A replacement checkout or a deepened clone can retain the same HEAD.
        // Effective URLs participate in invalidation but never leave the server.
        let mut digest = Sha256::new();
        digest.update(metadata.dev().to_le_bytes());
        digest.update(metadata.ino().to_le_bytes());
        digest.update(&position);
        digest.update([0]);
        digest.update(git.local(&["remote", "-v"])?);
        if shallow {
            let mut boundaries = fs::File::open(dir.join("shallow")).map_err(|_| ())?;
            digest.update([0]);
            std::io::copy(&mut boundaries, &mut digest).map_err(|_| ())?;
        }
        Ok(Self {
            head,
            branch,
            shallow,
            identity: digest.finalize().into(),
        })
    }
}
