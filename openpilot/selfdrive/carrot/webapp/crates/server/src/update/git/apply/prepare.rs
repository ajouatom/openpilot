//! Nothing in this phase changes the installed refs or files, or holds the lock.
use super::{Checked, Checkout, Fault, Git, GitOutcome, Upstream};
use crate::update::git::{origin::INSTALLED, scratch::Scratch};
use std::{
    collections::BTreeSet,
    fs::{self, File, OpenOptions},
    io::{self, ErrorKind, Write},
    path::Path,
};

const CANDIDATE: &str = "refs/heads/candidate";

/// What to download, and how much of the history.
pub(super) struct Request<'a> {
    pub upstream: &'a Upstream,
    pub head: &'a str,
    /// The current tip of the local branch, if it is not HEAD.
    pub old: Option<&'a str>,
    pub target: &'a str,
    pub shallow: bool,
    /// Only the target itself.
    pub tip: bool,
}

/// Leave room for the unpacked files.
fn limit(path: &Path) -> Checked<u64> {
    let fs = rustix::fs::statvfs(path).map_err(|_| GitOutcome::Failed)?;
    match fs.f_bavail.saturating_mul(fs.f_frsize) / 3 {
        0 => Err(GitOutcome::NoSpace),
        limit => Ok(limit),
    }
}

pub(super) fn prepare(installed: &Git<'_>, request: &Request<'_>) -> Checked<Scratch> {
    let Upstream { remote, branch, .. } = request.upstream;
    let reference = format!("refs/heads/{branch}");
    // The user confirmed this commit. Ask before downloading anything.
    let advertised = installed
        .remote(&["ls-remote", "--heads", "--", remote, &reference])
        .map_err(|()| GitOutcome::Offline)?;
    if !advertised
        .lines()
        .any(|l| l.split_once('\t') == Some((request.target, &reference)))
    {
        return Err(GitOutcome::Conflict);
    }
    let source = Scratch::new(installed, remote, request.head, request.shallow)?;
    let git = source.git(installed);
    if let Some(old) = request.old {
        git.local(&["update-ref", "refs/heads/destination", old])
            .map_err(|()| GitOutcome::Failed)?;
    }
    let refspec = format!("{}:{CANDIDATE}", request.target);
    let mut args = vec![
        "-c",
        "fetch.unpackLimit=1",
        "fetch",
        "--progress",
        "--no-tags",
        "--no-write-fetch-head",
        "--no-auto-maintenance",
        "--no-recurse-submodules",
    ];
    if request.tip {
        args.push("--depth=1");
    }
    args.extend(["--", "source", &refspec]);
    git.prepare(&args, limit(&source.path)?)?;
    Ok(source)
}

fn link(from: &Path, to: &Path) -> io::Result<()> {
    match fs::hard_link(from, to) {
        Ok(()) => Ok(()),
        Err(error) if error.kind() == ErrorKind::AlreadyExists => Ok(()),
        // Some file systems have no hard links.
        Err(_) => fs::copy(from, to)
            .and_then(|_| File::open(to)?.sync_all())
            .inspect_err(|_| {
                let _ = fs::remove_file(to);
            }),
    }
}

impl Checkout<'_> {
    /// Git checked the finished pack against the installed objects already.
    /// Take it over without reading it again.
    pub(super) fn import(&self, source: &Scratch, target: &str) -> Checked<()> {
        self.link_objects(&source.path).map_err(Fault::from)?;
        if !self.is_commit(target) {
            return Err(GitOutcome::Failed);
        }
        // This ref keeps the download even if the move has to wait for the user.
        self.run(&["update-ref", INSTALLED, target])?;
        Ok(())
    }

    fn link_objects(&self, source: &Path) -> io::Result<()> {
        let packs = self.dir().join("objects/pack");
        fs::create_dir_all(&packs)?;
        let mut files: Vec<_> = fs::read_dir(source.join("objects/pack"))?
            .flatten()
            .filter(|entry| entry.file_name().to_string_lossy().starts_with("pack-"))
            .map(|entry| entry.path())
            .collect();
        // Git looks for the index, so it has to come last.
        files.sort_by_key(|path| path.extension().is_some_and(|e| e == "idx"));
        for file in files {
            if let Some(name) = file.file_name() {
                link(&file, &packs.join(name))?;
            }
        }
        File::open(&packs)?.sync_all()?;
        self.add_boundaries(&source.join("shallow"))
    }

    /// Where the downloaded history ends. Git's own lock name keeps others out.
    fn add_boundaries(&self, source: &Path) -> io::Result<()> {
        let read = |path: &Path| match fs::read_to_string(path) {
            Err(error) if error.kind() == ErrorKind::NotFound => Ok(String::new()),
            result => result,
        };
        let shallow = self.dir().join("shallow");
        let (new, old) = (read(source)?, read(&shallow)?);
        let known: BTreeSet<_> = old.lines().collect();
        let all: BTreeSet<_> = known.iter().copied().chain(new.lines()).collect();
        if all == known {
            return Ok(());
        }
        let staged = self.dir().join("shallow.lock");
        let mut file = OpenOptions::new()
            .create_new(true)
            .write(true)
            .open(&staged)?;
        let result = (|| {
            for boundary in all {
                writeln!(file, "{boundary}")?;
            }
            file.sync_all()?;
            fs::rename(&staged, shallow)?;
            File::open(self.dir())?.sync_all()
        })();
        if result.is_err() {
            let _ = fs::remove_file(staged);
        }
        result
    }
}
