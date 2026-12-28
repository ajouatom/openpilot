//! Tell commits that came from a remote from commits made on this device.
use std::{collections::HashSet, fs, path::Path};

/// Every tip this server downloaded. Its log remembers the older ones.
pub(super) const INSTALLED: &str = "refs/carrot/installed";
/// The checkout before the last change.
pub(super) const PREVIOUS: &str = "refs/carrot/previous";

/// The logs still name a tip after the remote rewrote its branch, and after a
/// power cut emptied the tracking ref itself.
fn logged(root: &Path) -> HashSet<String> {
    let logs = root.join(".git/logs");
    let mut pending = vec![logs.join("refs/remotes"), logs.join(INSTALLED)];
    let mut hashes = HashSet::new();
    while let Some(path) = pending.pop() {
        if let Ok(entries) = fs::read_dir(&path) {
            pending.extend(entries.flatten().map(|entry| entry.path()));
        } else if let Ok(log) = fs::read(&path) {
            let log = String::from_utf8_lossy(&log);
            for line in log.lines().rev().take(200) {
                hashes.extend(
                    line.split(' ')
                        .take(2)
                        .filter(|hash| {
                            matches!(hash.len(), 40 | 64)
                                && hash.bytes().all(|b| b.is_ascii_hexdigit())
                                && hash.bytes().any(|b| b != b'0')
                        })
                        .map(str::to_owned),
                );
            }
        }
    }
    hashes
}

/// Count the commits up to `tip` that no remote is known to have offered.
/// `kept` names further refs or commits that keep them reachable anyway.
pub(super) fn own_commits<E>(
    run: impl Fn(&[&str]) -> Result<String, E>,
    root: &Path,
    tip: &str,
    kept: &[&str],
) -> Result<u32, E> {
    let logged = logged(root);
    let mut args = vec![
        "rev-list",
        "--count",
        "--ignore-missing",
        tip,
        "--not",
        "--glob=refs/remotes",
        // A glob without a wildcard only matches below the name.
        "--glob=refs/carrot/installe[d]",
    ];
    args.extend(kept);
    args.extend(logged.iter().take(4000).map(String::as_str));
    args.push("--");
    Ok(run(&args)?.trim().parse().unwrap_or(u32::MAX))
}
