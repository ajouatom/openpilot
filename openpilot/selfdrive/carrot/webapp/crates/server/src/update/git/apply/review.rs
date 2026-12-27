//! What a move of the checkout would lose, and how to save it first.
use super::{Checked, Checkout, Git, GitChange, GitOutcome, Plan};
use crate::update::git::{checkout::TRACKED, origin::own_commits, scratch::Scratch};
use std::{
    collections::{HashMap, HashSet},
    ffi::{OsStr, OsString},
    fs,
    os::unix::ffi::{OsStrExt, OsStringExt},
    path::{Path, PathBuf},
};

const KEPT: &str = "refs/carrot/kept";
const KEEP: usize = 5;

/// Files that Git keeps while a command waits for the user.
const UNFINISHED: [&str; 11] = [
    "MERGE_HEAD",
    "CHERRY_PICK_HEAD",
    "REVERT_HEAD",
    "REBASE_HEAD",
    "BISECT_LOG",
    "BISECT_START",
    "BISECT_NAMES",
    "BISECT_TERMS",
    "rebase-apply",
    "rebase-merge",
    "sequencer",
];

#[derive(Default)]
pub(super) struct Review {
    /// Git sees a difference, even if it is only a file mode.
    pub touched: bool,
    edited: bool,
    /// The index holds another version than the file.
    staged: bool,
    /// Untracked files where the target has its own.
    in_the_way: Vec<OsString>,
    /// Commits that no ref would hold any more.
    own: Vec<String>,
}

/// One changed path of `git diff-index --raw -z`.
struct Entry<'a> {
    old: (&'a [u8], &'a [u8]),
    new: (&'a [u8], &'a [u8]),
    path: &'a [u8],
}

fn entries(raw: &[u8]) -> impl Iterator<Item = Entry<'_>> {
    let mut parts = raw.split(|&b| b == 0);
    std::iter::from_fn(move || {
        let mut fields = parts.next()?.strip_prefix(b":")?.split(|&b| b == b' ');
        let (old, new) = (fields.next()?, fields.next()?);
        Some(Entry {
            old: (old, fields.next()?),
            new: (new, fields.next()?),
            path: parts.next()?,
        })
    })
}

fn os(args: &[&str]) -> Vec<OsString> {
    args.iter().map(OsString::from).collect()
}

fn paths(raw: Vec<u8>) -> impl Iterator<Item = OsString> {
    raw.split(|&b| b == 0)
        .filter(|path| !path.is_empty())
        .map(|path| OsString::from_vec(path.to_vec()))
        .collect::<Vec<_>>()
        .into_iter()
}

impl Review {
    pub fn loses_something(&self) -> bool {
        self.edited || !self.in_the_way.is_empty() || !self.own.is_empty()
    }
}

impl Checkout<'_> {
    /// Refuse a move that would lose something the user did not agree to save.
    pub(super) fn review(&self, request: &GitChange, plan: &Plan) -> Checked<Review> {
        let mut review = Review::default();
        self.edits(plan, &mut review)?;
        let mut personal = false;
        if self.is_commit(&plan.record.target) {
            (review.in_the_way, personal) = self.in_the_way(&plan.record.target)?;
        }
        if (review.edited || personal) && !request.keep {
            return Err(GitOutcome::Dirty);
        }
        for (tip, kept) in self.abandoned(plan) {
            let mut kept = kept.to_vec();
            if self.is_commit(&plan.record.target) {
                kept.push(&plan.record.target);
            }
            if own_commits(|args| self.run(args), self.git.root, &tip, &kept)? == 0 {
                continue;
            }
            if !request.keep {
                return Err(GitOutcome::Diverged);
            }
            review.own.push(tip);
        }
        Ok(review)
    }

    /// Commits that the move takes HEAD or a branch away from, with the refs
    /// that would still hold them.
    fn abandoned(&self, plan: &Plan) -> Vec<(String, &'static [&'static str])> {
        let record = &plan.record;
        let mut tips: Vec<(String, &[&str])> = Vec::new();
        if record.from_branch.is_none() {
            tips.push((record.from.clone(), &["--branches"]));
        }
        tips.extend(record.old.clone().map(|tip| (tip, &[][..])));
        // An unfinished rebase also holds the tip it started from.
        for file in ["rebase-merge/orig-head", "rebase-apply/orig-head"] {
            if let Ok(tip) = fs::read_to_string(self.dir().join(file))
                && self.is_commit(tip.trim())
            {
                tips.push((tip.trim().to_owned(), &["--branches"]));
            }
        }
        tips
    }

    pub(super) fn unfinished(&self) -> bool {
        UNFINISHED
            .iter()
            .any(|name| self.dir().join(name).symlink_metadata().is_ok())
    }

    fn edits(&self, plan: &Plan, review: &mut Review) -> Checked<()> {
        review.edited = self.unfinished();
        review.touched = review.edited;
        if !self.changed()? {
            return Ok(());
        }
        review.touched = true;
        let work = Scratch::folder(self.git.root)?;
        let index = self.copy_index(&work)?;
        let draft = Git {
            index: Some(&index),
            ..self.git
        };
        // A file that already equals the new version, or the version another
        // tool fetched, is a half-applied update and not an edit.
        let theirs: Vec<&str> = [
            Some(plan.record.target.as_str()),
            plan.upstream.as_ref().map(|u| u.tracking.as_str()),
        ]
        .into_iter()
        .flatten()
        .filter(|name| self.is_commit(name))
        .collect();
        let edited = |git: &Git<'_>| -> Checked<bool> {
            let mut edited = self.differing(git, "HEAD")?;
            for commit in &theirs {
                if edited.is_empty() {
                    break;
                }
                let other = self.differing(git, commit)?;
                edited.retain(|path| other.contains(path));
            }
            Ok(!edited.is_empty())
        };
        review.staged = edited(&self.git)?;
        draft.locked(&[&["add", "--update"][..], &TRACKED].concat(), &self.lock)?;
        review.edited |= review.staged || edited(&draft)?;
        Ok(())
    }

    fn copy_index(&self, work: &Scratch) -> Checked<PathBuf> {
        let index = work.path.join("index");
        fs::copy(self.dir().join("index"), &index).map_err(super::Fault::from)?;
        Ok(index)
    }

    /// Paths whose content differs between an index and a commit. A different
    /// file mode alone is never the user's work.
    fn differing(&self, git: &Git<'_>, commit: &str) -> Checked<HashSet<Vec<u8>>> {
        let raw = git.bytes(
            &[
                "diff-index",
                "--cached",
                "--raw",
                "-z",
                "--no-renames",
                commit,
            ]
            .map(OsStr::new),
            &self.lock,
        )?;
        Ok(entries(&raw)
            .filter(|entry| {
                let regular = |mode: &[u8]| mode.starts_with(b"100");
                entry.old.1 != entry.new.1 || !regular(entry.old.0) || !regular(entry.new.0)
            })
            .map(|entry| entry.path.to_vec())
            .collect())
    }

    /// Untracked files that the target would replace, in both directions: a
    /// file where it has a folder, and a folder where it has a file. The flag
    /// tells whether any of them is not an ignored build output.
    fn in_the_way(&self, target: &str) -> Checked<(Vec<OsString>, bool)> {
        let raw = self.bytes(
            &[
                "diff-index",
                "--cached",
                "--raw",
                "-z",
                "--no-renames",
                target,
            ]
            .map(OsStr::new),
        )?;
        let root = self.git.root;
        let mut folders: HashMap<PathBuf, bool> = HashMap::new();
        let mut added = HashMap::new();
        let mut occupied = Vec::new();
        // The target has these paths, the index does not.
        for entry in entries(&raw).filter(|entry| entry.new.0 == b"000000") {
            let path = Path::new(OsStr::from_bytes(entry.path));
            let mut parents: Vec<_> = path.ancestors().skip(1).collect();
            parents.pop();
            let mut open = true;
            for parent in parents.into_iter().rev() {
                open = *folders.entry(parent.to_owned()).or_insert_with(|| {
                    match root.join(parent).symlink_metadata() {
                        Ok(meta) if meta.is_dir() => true,
                        Ok(_) => {
                            occupied.push(parent.to_owned());
                            false
                        }
                        Err(_) => false,
                    }
                });
                if !open {
                    break;
                }
            }
            if open && root.join(path).symlink_metadata().is_ok() {
                occupied.push(path.to_owned());
                added.insert(path.as_os_str().to_owned(), entry.old.1.to_vec());
            }
        }
        let list = |flags: &[&str]| -> Checked<Vec<OsString>> {
            let mut found = Vec::new();
            for chunk in occupied.chunks(200) {
                let mut args = os(&["ls-files", "--others", "-z"]);
                args.extend(os(flags));
                args.push("--".into());
                args.extend(chunk.iter().map(OsString::from));
                let args: Vec<_> = args.iter().map(OsString::as_os_str).collect();
                found.extend(paths(self.bytes(&args)?));
            }
            Ok(found)
        };
        if occupied.is_empty() {
            return Ok((Vec::new(), false));
        }
        let mut files = list(&[])?;
        files.retain(|path| {
            // An interrupted download may already have written this very file.
            added.get(path).is_none_or(|hash| {
                let args: [&OsStr; 3] = ["hash-object".as_ref(), "--".as_ref(), path];
                !root
                    .join(path)
                    .symlink_metadata()
                    .is_ok_and(|m| m.is_file())
                    || self
                        .bytes(&args)
                        .map_or(true, |found| found.trim_ascii() != hash)
            })
        });
        let personal = if files.is_empty() {
            false
        } else {
            let visible: HashSet<_> = list(&["--exclude-standard"])?.into_iter().collect();
            files.iter().any(|path| visible.contains(path))
        };
        Ok((files, personal))
    }

    /// One commit with everything the move would lose. Nothing has changed yet
    /// if this fails.
    pub(super) fn save(&self, plan: &Plan, review: &Review) -> Checked<Option<String>> {
        if !review.loses_something() {
            return Ok(None);
        }
        let work = Scratch::folder(self.git.root)?;
        let index = self.copy_index(&work)?;
        let draft = Git {
            index: Some(&index),
            ..self.git
        };
        let run = |args: &[&str]| -> Checked<String> {
            Ok(draft.locked(args, &self.lock)?.trim_end().to_owned())
        };
        let commit = |tree: &str, parents: &[String]| {
            let mut args = vec!["commit-tree", tree, "-m", "Saved by Carrot Web"];
            for parent in parents {
                args.extend(["-p", parent]);
            }
            run(&args)
        };
        let mut parents = vec![plan.record.from.clone()];
        parents.extend(review.own.iter().cloned());
        parents.retain(|tip| self.is_commit(tip));
        let mut seen = HashSet::new();
        parents.retain(|tip| seen.insert(tip.clone()));
        // An index with conflicts has no tree. The files still hold both sides.
        if review.staged
            && let Ok(tree) = run(&["write-tree"])
        {
            parents.push(commit(&tree, &parents[..parents.len().min(1)])?);
        }
        run(&[&["add", "--update"][..], &TRACKED].concat())?;
        for chunk in review.in_the_way.chunks(200) {
            // Git would only store a link to a nested repository.
            if chunk.iter().any(|path| path.as_bytes().ends_with(b"/")) {
                return Err(GitOutcome::Failed);
            }
            let mut args = os(&["add", "--force", "--"]);
            args.extend(chunk.iter().cloned());
            let args: Vec<_> = args.iter().map(OsString::as_os_str).collect();
            draft.bytes(&args, &self.lock)?;
        }
        let tree = run(&["write-tree"])?;
        let saved = commit(&tree, &parents)?;

        let mut numbers: Vec<u64> = self
            .run(&["for-each-ref", "--format=%(refname:strip=3)", KEPT])?
            .lines()
            .filter_map(|line| line.parse().ok())
            .collect();
        numbers.sort_unstable();
        let name = format!("{KEPT}/{}", numbers.last().map_or(1, |last| last + 1));
        self.run(&["update-ref", &name, &saved, ""])?;
        for old in numbers.iter().rev().skip(KEEP - 1) {
            let _ = self.run(&["update-ref", "-d", &format!("{KEPT}/{old}")]);
        }
        // The saved commit holds everything these pointed to.
        for name in UNFINISHED {
            let path = self.dir().join(name);
            let _ = fs::remove_file(&path).or_else(|_| fs::remove_dir_all(&path));
        }
        Ok(Some(name))
    }
}
