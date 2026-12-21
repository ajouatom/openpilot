//! A history walk depends on its source and ancestry. The status badge
//! additionally depends on the other branches and their tracking refs.
use super::{Git, REFS};
use sha2::{Digest, Sha256};
use std::{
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
}

pub(in crate::update) fn fingerprint(root: &Path) -> Result<Fingerprint, ()> {
    let git = reader(root)?;
    Ok(Fingerprint {
        base: Base::read(&git)?,
        refs: git.local(&["for-each-ref", REFS, "refs/heads", "refs/remotes"])?,
    })
}

fn reader(root: &Path) -> Result<Git<'_>, ()> {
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
