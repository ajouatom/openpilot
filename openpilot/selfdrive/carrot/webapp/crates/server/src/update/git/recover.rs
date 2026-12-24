//! Repair what a power cut or a killed Git left behind, so that a device
//! without a shell never needs one. Only under the shared checkout lock.
use super::{
    Git,
    checkout::{Checked, Checkout, checkout_lock},
    scratch::PREFIX,
};
use carrot_protocol::update::GitOutcome;
use rustix::fs::{FlockOperation, flock};
use std::{
    collections::HashMap,
    fs::{self, File, Metadata},
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

/// Before a read, without waiting for anyone. Writers report the reason.
pub(in crate::update) fn heal(root: &Path, lock_path: &Path) {
    if !root.join(".git").is_dir() {
        return;
    }
    if let Ok(lock) = checkout_lock(lock_path, Duration::ZERO) {
        let git = Git::new(root, Duration::from_secs(3600));
        let _ = recover(&Checkout { git, lock }, Duration::ZERO);
    }
}

pub(super) fn recover(checkout: &Checkout<'_>, wait: Duration) -> Checked<()> {
    remove_scratch(&checkout.dir());
    remove_leftovers(checkout, wait)?;
    checkout.finish()?;
    repair_tracking(checkout);
    repair_branches(checkout);
    checkout.readable_index("HEAD")
}

fn files(dir: &Path) -> impl Iterator<Item = (PathBuf, Metadata)> {
    fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|entry| Some((entry.path(), entry.metadata().ok()?)))
}

fn below(dir: PathBuf) -> Vec<(PathBuf, Metadata)> {
    let mut found = Vec::new();
    let mut pending = vec![dir];
    while let Some(dir) = pending.pop() {
        for (path, meta) in files(&dir) {
            if meta.is_dir() {
                pending.push(path);
            } else {
                found.push((path, meta));
            }
        }
    }
    found
}

fn name(path: &Path) -> &str {
    path.file_name().and_then(|n| n.to_str()).unwrap_or("")
}

fn remove_scratch(dir: &Path) {
    for (path, meta) in files(dir) {
        if meta.is_dir()
            && name(&path).starts_with(PREFIX)
            && File::open(&path)
                .is_ok_and(|dir| flock(&dir, FlockOperation::NonBlockingLockExclusive).is_ok())
        {
            let _ = fs::remove_dir_all(path);
        }
    }
}

type Leftover = (PathBuf, (u64, u64, i64, i64));

fn leftovers(dir: &Path) -> Vec<Leftover> {
    let objects = dir.join("objects");
    let lock = |path: &Path| name(path).ends_with(".lock");
    let mut found: Vec<_> = files(dir)
        .chain(files(&objects.join("info")))
        .chain(below(dir.join("refs")))
        .filter(|(path, _)| lock(path))
        .collect();
    found.extend(files(&objects.join("pack")).filter(|(path, _)| name(path).starts_with("tmp_")));
    for (path, meta) in files(&objects) {
        if meta.is_dir() && name(&path).len() == 2 {
            // Git renames an object only when it is complete, never empty.
            found.extend(
                files(&path)
                    .filter(|(path, meta)| name(path).starts_with("tmp_obj_") || meta.len() == 0),
            );
        }
    }
    found
        .into_iter()
        .filter(|(_, meta)| meta.is_file())
        .map(|(path, meta)| {
            let stat = (meta.ino(), meta.len(), meta.mtime(), meta.mtime_nsec());
            (path, stat)
        })
        .collect()
}

/// The clock can be wrong after a boot, so an age says nothing. Every writer of
/// ours holds the checkout lock. Only a command that someone started by hand
/// can still own one of these files.
fn remove_leftovers(checkout: &Checkout<'_>, wait: Duration) -> Checked<()> {
    let dir = checkout.dir();
    let started = Instant::now();
    loop {
        let found = leftovers(&dir);
        if found.is_empty() {
            return Ok(());
        }
        if !foreign_git(checkout.git.root) {
            std::thread::sleep(Duration::from_millis(50));
            if leftovers(&dir) == found && !foreign_git(checkout.git.root) {
                for (path, _) in found {
                    let _ = fs::remove_file(path);
                }
                return Ok(());
            }
        }
        if started.elapsed() >= wait {
            // Unfinished downloads only take space.
            return if found.iter().any(|(path, _)| name(path).ends_with(".lock")) {
                Err(GitOutcome::Busy)
            } else {
                Ok(())
            };
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn foreign_git(root: &Path) -> bool {
    let root = root.canonicalize().unwrap_or_else(|_| root.to_owned());
    let mut parents = HashMap::new();
    let mut running = Vec::new();
    for (path, _) in files(Path::new("/proc")) {
        let Ok(pid) = name(&path).parse::<u32>() else {
            continue;
        };
        // "pid (command) state parent group ..."
        let Ok(stat) = fs::read_to_string(path.join("stat")) else {
            continue;
        };
        let Some((command, rest)) = stat
            .split_once('(')
            .and_then(|(_, rest)| rest.rsplit_once(')'))
        else {
            continue;
        };
        let mut fields = rest.split_whitespace();
        let state = fields.next();
        let mut number = || fields.next().and_then(|value| value.parse::<u32>().ok());
        let (Some(parent), Some(group)) = (number(), number()) else {
            continue;
        };
        parents.insert(pid, parent);
        if state != Some("Z") && (command == "git" || command.starts_with("git-")) {
            running.push((path, group));
        }
    }
    running.into_iter().any(|(path, group)| {
        // Our runner starts each command in its own group. A terminal opened
        // from this server does not count as ours.
        parents.get(&group) != Some(&std::process::id())
            && match fs::read_link(path.join("cwd")) {
                Ok(cwd) => cwd.starts_with(&root),
                Err(error) => error.kind() == std::io::ErrorKind::PermissionDenied,
            }
    })
}

fn hash(text: &str) -> Option<&str> {
    let text = text.trim();
    (matches!(text.len(), 40 | 64) && text.bytes().all(|b| b.is_ascii_hexdigit())).then_some(text)
}

/// The next check or update writes the correct tip again.
fn repair_tracking(checkout: &Checkout<'_>) {
    let dir = checkout.dir();
    let refs = below(dir.join("refs/remotes"));
    let listed = checkout.run(&["for-each-ref", "--format=%(objecttype)", "refs/remotes"]);
    for (path, _) in refs {
        let text = fs::read_to_string(&path).unwrap_or_default();
        let broken = match hash(&text) {
            Some(hash) => listed.is_err() && !checkout.is_commit(hash),
            None => !text.starts_with("ref: refs/"),
        };
        if broken {
            let _ = fs::remove_file(path);
        }
    }
}

/// Git logs a new tip after it wrote the ref, so the last logged commit that
/// exists is where an empty branch was. HEAD has a log of its own.
fn repair_branches(checkout: &Checkout<'_>) {
    let dir = checkout.dir();
    for (path, _) in below(dir.join("refs/heads")) {
        if hash(&fs::read_to_string(&path).unwrap_or_default()).is_some() {
            continue;
        }
        let Some(reference) = path.strip_prefix(&dir).ok().and_then(Path::to_str) else {
            continue;
        };
        let head = fs::read_to_string(dir.join("HEAD")).unwrap_or_default();
        let mut logs = vec![dir.join("logs").join(reference)];
        if head.trim_end() == format!("ref: {reference}") {
            logs.push(dir.join("logs/HEAD"));
        }
        let tip = logs.iter().find_map(|log| {
            let log = fs::read(log).unwrap_or_default();
            String::from_utf8_lossy(&log)
                .lines()
                .rev()
                .take(20)
                .filter_map(|line| hash(line.split(' ').nth(1)?))
                .find(|tip| checkout.is_commit(tip))
                .map(str::to_owned)
        });
        // Packed refs may still hold an older tip.
        let _ = fs::remove_file(&path);
        if let Some(tip) = tip {
            let _ = checkout.run(&["update-ref", reference, &tip]);
        }
    }
}
