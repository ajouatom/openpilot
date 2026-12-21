use super::{Git, UpdateReport, compare};
use std::{env, fs, os::unix::fs::DirBuilderExt, path::PathBuf};

struct Scratch(PathBuf);

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

pub(super) fn compare_remote(
    installed: &Git<'_>,
    report: &mut UpdateReport,
    remote: &str,
    target: &str,
) -> Result<(), ()> {
    let url = installed.local(&["remote", "get-url", "--", remote])?;
    let objects = installed.local(&[
        "rev-parse",
        "--path-format=absolute",
        "--git-path",
        "objects",
    ])?;
    let nonce = getrandom::u64().map_err(|_| ())?;
    let path = env::temp_dir().join(format!("carrot-update-{nonce:016x}"));
    fs::DirBuilder::new()
        .mode(0o700)
        .create(&path)
        .map_err(|_| ())?;
    let dir = Scratch(path);
    let git = Git {
        root: installed.root,
        scratch: Some((&dir.0, url.trim_end())),
        deadline: installed.deadline,
    };
    let format = if target.len() == 64 {
        "--object-format=sha256"
    } else {
        "--object-format=sha1"
    };
    git.local(&[
        "init",
        "--bare",
        "--template=",
        format,
        dir.0.to_str().ok_or(())?,
    ])?;
    // Reuse installed objects and advertise HEAD as a negotiation tip. Even
    // shallow markers, new packs and changes to promisor config stay private.
    fs::write(dir.0.join("objects/info/alternates"), objects).map_err(|_| ())?;
    if report.shallow {
        let shallow = installed.local(&[
            "rev-parse",
            "--path-format=absolute",
            "--git-path",
            "shallow",
        ])?;
        fs::copy(shallow.trim_end(), dir.0.join("shallow")).map_err(|_| ())?;
    }
    git.local(&["update-ref", "refs/heads/base", &report.head])?;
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
