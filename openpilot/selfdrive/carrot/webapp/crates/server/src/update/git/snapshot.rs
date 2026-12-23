//! A history walk depends on its source and ancestry. The status badge
//! additionally depends on the other branches and their tracking refs.
use super::{Git, REFS};
use sha2::{Digest, Sha256};
use std::{
    collections::HashSet,
    fs,
    os::unix::fs::MetadataExt,
    path::Path,
    time::{Duration, Instant},
};

#[derive(PartialEq)]
pub(super) struct Base {
    pub head: String,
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
    Ok(Git {
        root,
        scratch: None,
        deadline: Instant::now() + Duration::from_secs(3),
    })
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

pub(in crate::update) fn position(root: &Path) -> Result<(String, Option<String>), ()> {
    let raw = reader(root)?.local(&["rev-parse", "HEAD", "--symbolic-full-name", "HEAD"])?;
    let (head, reference) = raw.trim_end().split_once('\n').ok_or(())?;
    let branch = match reference {
        "HEAD" => None,
        name => Some(name.strip_prefix("refs/heads/").ok_or(())?.to_owned()),
    };
    Ok((head.to_owned(), branch))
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
            shallow,
            identity: digest.finalize().into(),
        })
    }
}

/// Capture the exact bytes of a clean delivery tree without fetching history.
/// Preserve non-UTF-8 names, and reject hidden index differences before
/// treating the tree as evidence for an install.
#[cfg(all(target_os = "linux", feature = "candidate"))]
pub fn delivery_tree(root: &Path) -> std::io::Result<Vec<u8>> {
    let invalid = || std::io::Error::other("cannot confirm local web checkout");
    let git = reader(root).map_err(|_| invalid())?;
    let run = |args: &[&str], limit: usize| {
        let mut flags = vec![
            "--git-dir=.git",
            "--work-tree=.",
            "-c",
            "core.fsmonitor=false",
        ];
        flags.extend_from_slice(args);
        let mut output = Vec::new();
        git.local_stream(&flags, |chunk| {
            if output.len() + chunk.len() > limit {
                return Err(());
            }
            output.extend_from_slice(chunk);
            Ok(true)
        })
        .map_err(|_| invalid())?;
        Ok::<_, std::io::Error>(output)
    };
    let head = || run(&["rev-parse", "--verify", "HEAD^{commit}"], 41);
    let before = head()?;
    let commit = std::str::from_utf8(&before)
        .map_err(|_| invalid())?
        .trim_end();
    let limit = 8 * 1024 * 1024;
    let entries = run(&["ls-tree", "-r", "-z", "--full-tree", commit], limit)?;
    let index = run(&["ls-files", "-v", "-z"], limit)?;
    if index
        .split_inclusive(|&b| b == 0)
        .any(|entry| !entry.starts_with(b"H "))
    {
        return Err(invalid());
    }
    run(
        &[
            "status",
            "--porcelain=v1",
            "--untracked-files=no",
            "--ignore-submodules=none",
        ],
        0,
    )?;
    if head()? != before {
        return Err(invalid());
    }
    Ok(entries)
}
