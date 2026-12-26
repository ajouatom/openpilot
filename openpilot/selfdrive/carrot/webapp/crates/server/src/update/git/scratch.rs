use super::{Git, UpdateReport, command::Fault, compare};
use rustix::fs::{FlockOperation, flock};
use std::{
    fs::{self, File},
    os::unix::fs::DirBuilderExt,
    path::{Path, PathBuf},
};

/// Inside the Git directory: /tmp is memory on the device, and a finished pack
/// can be linked into the checkout without a second copy.
pub(super) const PREFIX: &str = "carrot-update-";

pub(super) struct Scratch {
    pub path: PathBuf,
    url: String,
    // Recovery removes the folders that nobody holds any more.
    _owner: File,
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

impl Scratch {
    pub fn git<'a>(&'a self, installed: &Git<'a>) -> Git<'a> {
        Git {
            scratch: Some((&self.path, self.url.trim_end())),
            ..*installed
        }
    }

    /// Only a private folder, without a repository in it.
    pub fn folder(root: &Path) -> Result<Self, Fault> {
        let nonce = getrandom::u64().map_err(|_| Fault::Other)?;
        let path = root.join(".git").join(format!("{PREFIX}{nonce:016x}"));
        fs::DirBuilder::new().mode(0o700).create(&path)?;
        let owner = File::open(&path)?;
        flock(&owner, FlockOperation::NonBlockingLockExclusive).map_err(|_| Fault::Other)?;
        Ok(Self {
            path,
            url: String::new(),
            _owner: owner,
        })
    }

    /// Reuse the installed objects and offer HEAD in the negotiation.
    pub fn new(
        installed: &Git<'_>,
        remote: &str,
        head: &str,
        shallow: bool,
    ) -> Result<Self, Fault> {
        let mut dir = Self::folder(installed.root)?;
        dir.url = if remote == super::official::URL {
            remote.into()
        } else {
            installed
                .local(&["remote", "get-url", "--", remote])
                .map_err(|()| Fault::Other)?
        };
        let git = dir.git(installed);
        let run = |args: &[&str]| git.local(args).map(drop).map_err(|()| Fault::Other);
        let format = if head.len() == 64 {
            "--object-format=sha256"
        } else {
            "--object-format=sha1"
        };
        let path = dir.path.to_str().ok_or(Fault::Other)?;
        run(&["init", "--quiet", "--bare", "--template=", format, path])?;
        // Even shallow markers, new packs and promisor settings stay private.
        let installed = installed.root.join(".git");
        let mut objects = installed.join("objects").into_os_string();
        objects.push("\n");
        fs::write(
            dir.path.join("objects/info/alternates"),
            objects.as_encoded_bytes(),
        )?;
        if shallow {
            fs::copy(installed.join("shallow"), dir.path.join("shallow"))?;
        }
        run(&["update-ref", "refs/heads/base", head])?;
        Ok(dir)
    }
}

pub(super) fn compare_remote(
    installed: &Git<'_>,
    report: &mut UpdateReport,
    remote: &str,
    target: &str,
) -> Result<(), ()> {
    let dir = Scratch::new(installed, remote, &report.head, report.shallow).map_err(|_| ())?;
    let git = dir.git(installed);
    git.compare(&[
        "-c",
        "fetch.unpackLimit=1",
        "fetch",
        "--progress",
        "--no-tags",
        "--no-write-fetch-head",
        "--no-auto-maintenance",
        "--no-recurse-submodules",
        "--depth=201",
        "--filter=blob:none",
        "source",
        target,
    ])?;
    compare(&git, report, target)
}
