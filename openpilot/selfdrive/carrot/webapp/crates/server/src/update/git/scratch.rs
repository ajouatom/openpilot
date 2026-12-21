use super::{Git, UpdateReport, compare};
use std::{env, fs, os::unix::fs::DirBuilderExt, path::PathBuf};

pub(super) struct Scratch {
    path: PathBuf,
    url: String,
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

impl Scratch {
    pub fn path(&self) -> Result<&str, ()> {
        self.path.to_str().ok_or(())
    }

    pub fn git<'a>(&'a self, installed: &Git<'a>) -> Git<'a> {
        Git {
            root: installed.root,
            scratch: Some((&self.path, self.url.trim_end())),
            deadline: installed.deadline,
        }
    }

    pub fn new(installed: &Git<'_>, remote: &str, head: &str, shallow: bool) -> Result<Self, ()> {
        let url = installed.local(&["remote", "get-url", "--", remote])?;
        let objects = installed.local(&[
            "rev-parse",
            "--path-format=absolute",
            "--git-path",
            "objects",
        ])?;
        let nonce = getrandom::u64().map_err(|_| ())?;
        let path = env::temp_dir()
            .canonicalize()
            .map_err(|_| ())?
            .join(format!("carrot-update-{nonce:016x}"));
        fs::DirBuilder::new()
            .mode(0o700)
            .create(&path)
            .map_err(|_| ())?;
        let dir = Scratch { path, url };
        let git = dir.git(installed);
        let format = if head.len() == 64 {
            "--object-format=sha256"
        } else {
            "--object-format=sha1"
        };
        git.local(&["init", "--bare", "--template=", format, dir.path()?])?;
        // Reuse installed objects and advertise HEAD as a negotiation tip. Even
        // shallow markers, new packs and changes to promisor config stay private.
        fs::write(dir.path.join("objects/info/alternates"), objects).map_err(|_| ())?;
        if shallow {
            let shallow = installed.local(&[
                "rev-parse",
                "--path-format=absolute",
                "--git-path",
                "shallow",
            ])?;
            fs::copy(shallow.trim_end(), dir.path.join("shallow")).map_err(|_| ())?;
        }
        git.local(&["update-ref", "refs/heads/base", head])?;
        Ok(dir)
    }
}

pub(super) fn compare_remote(
    installed: &Git<'_>,
    report: &mut UpdateReport,
    remote: &str,
    target: &str,
) -> Result<(), ()> {
    let dir = Scratch::new(installed, remote, &report.head, report.shallow)?;
    let git = dir.git(installed);
    git.remote(&[
        "-c",
        "fetch.unpackLimit=1",
        "fetch",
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
