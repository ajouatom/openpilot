//! Only edit the local Git configuration. Never resolve a transport, fetch,
//! prune old refs or change branch tracking as part of a remote edit.
use super::{Git, checkout::Checkout, repository_id, snapshot::reader};
use carrot_protocol::{
    ErrorCode::{self, Conflict, InvalidRequest, Unavailable},
    update::{GitOutcome, GitRemote, GitRemoteChange, GitRemotes},
};
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    fs::{self, File, OpenOptions},
    io::{self, ErrorKind},
    os::unix::fs::OpenOptionsExt,
    path::Path,
    time::Duration,
};

// The updater separates remote/branch at the first slash. Keep transport
// addresses and option-like strings out of this namespace.
fn named(name: &str) -> bool {
    !name.is_empty()
        && !name.starts_with(['.', '-'])
        && !name.contains(['/', '\\', ':', '@'])
        && !name.chars().any(|c| c.is_control() || c.is_whitespace())
}

// Only display addresses we would accept back. In particular, never expose
// local paths, URL credentials, query parameters or rewritten push addresses.
fn displayable(url: &str) -> bool {
    if url.contains(['?', '#', '\\']) || url.chars().any(|c| c.is_control() || c.is_whitespace()) {
        return false;
    }
    let (authority, path) = if let Some(rest) = url.strip_prefix("git@") {
        let Some(pair) = rest.split_once(':') else {
            return false;
        };
        pair
    } else {
        let rest = if let Some(rest) = url.strip_prefix("ssh://") {
            rest.strip_prefix("git@").unwrap_or(rest)
        } else if let Some(rest) = url.strip_prefix("https://") {
            rest
        } else {
            return false;
        };
        let Some(pair) = rest.split_once('/') else {
            return false;
        };
        pair
    };
    let Ok(host) = authority.parse::<axum::http::uri::Authority>() else {
        return false;
    };
    !host.host().is_empty()
        && !host.host().starts_with('-')
        && !authority.contains(['@', '%'])
        && (host.host() == authority || host.port_u16().is_some())
        && !path.trim_matches('/').is_empty()
}

pub(in crate::update) fn remotes(root: &Path) -> Result<GitRemotes, ErrorCode> {
    let git = reader(root).map_err(|_| Unavailable)?;
    let mut revision = Sha256::new();
    revision.update(repository_id(root).map_err(|_| Unavailable)?);
    // A rule can change a proposed URL without affecting any current remotes.
    // Bind that policy to the confirmation as well as the remote entries.
    let config = git
        .local(&["config", "--null", "--list"])
        .map_err(|_| Unavailable)?;
    let mut remotes = BTreeMap::new();
    let mut rewrites = false;
    for entry in config.split_terminator('\0') {
        let (key, value) = entry.split_once('\n').unwrap_or((entry, ""));
        let rewrite = key.starts_with("url.") && key.ends_with(".insteadof");
        if !rewrite && !key.starts_with("remote.") {
            continue;
        }
        revision.update(entry);
        revision.update([0]);
        rewrites |= rewrite;
        let Some(key) = key.strip_prefix("remote.") else {
            continue;
        };
        let Some((name, field)) = key.rsplit_once('.') else {
            continue;
        };
        if !named(name) {
            continue;
        }
        let url = remotes.entry(name).or_insert(None);
        if field == "url" && url.is_none() {
            *url = Some(value);
        }
    }
    Ok(GitRemotes {
        revision: format!("{:x}", revision.finalize()),
        remotes: remotes
            .into_iter()
            .map(|(name, url)| GitRemote {
                name: name.to_owned(),
                url: url
                    .filter(|v| {
                        displayable(v)
                            && (!rewrites
                                || git.local(&["remote", "get-url", "--", name])
                                    == Ok(format!("{v}\n")))
                    })
                    .map(str::to_owned),
            })
            .collect(),
    })
}

// A single-branch clone may require a branch that does not exist at the
// replacement address. Leave custom, inherited and multiple refspecs alone.
fn single_branch(git: &Git<'_>, name: &str) -> bool {
    let key = format!("remote.{name}.fetch");
    let Ok(spec) = git.local(&["config", "--null", "--get-all", &key]) else {
        return false;
    };
    let Some((branch, target)) = spec
        .strip_prefix("+refs/heads/")
        .and_then(|s| s.split_once(':'))
    else {
        return false;
    };
    !branch.is_empty()
        && !branch.contains('*')
        && target == format!("refs/remotes/{name}/{branch}\0")
        && git.local(&["config", "--local", "--null", "--get-all", &key]) == Ok(spec)
}

pub(in crate::update) fn save_remote(
    root: &Path,
    lock_path: &Path,
    request: GitRemoteChange,
) -> Result<(), ErrorCode> {
    let GitRemoteChange {
        name,
        url,
        expected,
    } = request;
    if !named(&name) || !displayable(&url) {
        return Err(InvalidRequest);
    }
    let checkout =
        Checkout::open(Git::new(root, Duration::from_secs(60)), lock_path).map_err(|reason| {
            match reason {
                GitOutcome::Busy => Conflict,
                _ => Unavailable,
            }
        })?;
    let git = reader(root).map_err(|_| Unavailable)?;
    if git.local(&["rev-parse", "--show-prefix"]).as_deref() != Ok("\n") {
        return Err(Unavailable);
    }
    git.local(&["check-ref-format", &format!("refs/remotes/{name}/HEAD")])
        .map_err(|_| InvalidRequest)?;
    let dir = git
        .local(&["rev-parse", "--path-format=absolute", "--git-common-dir"])
        .map_err(|_| Unavailable)?;
    let dir = Path::new(dir.strip_suffix('\n').ok_or(Unavailable)?);
    let config = dir.join("config");
    let staged = dir.join("config.lock");
    // Use Git's own lock name before comparing revisions. Git remote add
    // normally writes url and fetch separately; publish both in one rename.
    let mut file = OpenOptions::new()
        .create_new(true)
        .write(true)
        .mode(0o600)
        .open(&staged)
        .map_err(|e| {
            if e.kind() == ErrorKind::AlreadyExists {
                Conflict
            } else {
                Unavailable
            }
        })?;
    let result = (|| {
        let current = remotes(root)?;
        if current.revision != expected {
            return Err(Conflict);
        }
        // Git expands insteadOf locally. --get-url exits before any transport
        // is started, and the local command runner also denies all protocols.
        let effective = git
            .local(&["ls-remote", "--get-url", "--", &url])
            .map_err(|_| Unavailable)?;
        if effective != format!("{url}\n") {
            return Err(InvalidRequest);
        }
        let existing = current.remotes.iter().find(|r| r.name == name);
        if existing.is_some() {
            // Do not silently shadow an included URL or replace multiple
            // destinations when the user confirmed only one fetch address.
            let key = format!("remote.{name}.url");
            let urls = git
                .local(&["config", "--null", "--get-all", &key])
                .map_err(|_| Conflict)?;
            if urls.split_terminator('\0').count() != 1
                || git.local(&["config", "--local", "--null", "--get-all", &key]) != Ok(urls)
            {
                return Err(Conflict);
            }
        }
        let metadata = fs::symlink_metadata(&config).map_err(|_| Unavailable)?;
        if !metadata.is_file() {
            return Err(Unavailable);
        }
        io::copy(
            &mut File::open(&config).map_err(|_| Unavailable)?,
            &mut file,
        )
        .map_err(|_| Unavailable)?;
        let set = |field: &str, value: &str| {
            git.locked(
                &[
                    "config",
                    "--file",
                    staged.to_str().ok_or(Unavailable)?,
                    &format!("remote.{name}.{field}"),
                    value,
                ],
                &checkout.lock,
            )
            .map_err(|_| Unavailable)
        };
        if existing.and_then(|remote| remote.url.as_deref()) != Some(url.as_str()) {
            set("url", &url)?;
            if existing.is_none() || single_branch(&git, &name) {
                set("fetch", &format!("+refs/heads/*:refs/remotes/{name}/*"))?;
            }
            // The previous address's tracking refs can outlive a restart.
            set("carrotRequireCheck", "true")?;
        }
        let saved = File::open(&staged).map_err(|_| Unavailable)?;
        saved
            .set_permissions(metadata.permissions())
            .and_then(|()| saved.sync_all())
            .and_then(|()| fs::rename(&staged, &config))
            .map_err(|_| Unavailable)
    })();
    if result.is_err() {
        let _ = fs::remove_file(staged);
    }
    result?;
    // The rename released config.lock. A sync failure must not unlink the
    // next writer's lock or be mistaken for a durable save.
    File::open(dir)
        .and_then(|dir| dir.sync_all())
        .map_err(|_| Unavailable)
}
