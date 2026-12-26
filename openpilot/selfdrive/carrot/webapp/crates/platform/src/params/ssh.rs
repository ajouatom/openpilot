use super::{
    Params, ReadError, WriteError,
    storage::{lock, version},
};
use crate::transfer::Staged;
use rustix::fs::{AtFlags, unlinkat};
use std::{io::Write, time::UNIX_EPOCH};

const USER: &str = "GithubUsername";
const KEYS: &str = "GithubSshKeys";
const LEGACY: &str = "GithubSshKeysUpdatedAt";
const NAMES: [&str; 3] = [USER, KEYS, LEGACY];
const LIMIT: usize = 256 * 1024;

/// Internal material for the server's status summary. Do not log or serialize.
pub struct SshKeys {
    pub username: String,
    pub keys: String,
    pub revision: String,
    pub updated_at: Option<u64>,
}

// Preserve missing vs. present-but-empty for removal, rollback and revisions.
struct Snapshot {
    raw: [Option<Vec<u8>>; 3],
    revision: String,
    updated_at: Option<u64>,
}

impl Snapshot {
    fn read(params: &Params) -> Result<Self, ReadError> {
        let mut raw = [None, None, None];
        let mut tags = Vec::new();
        let mut updated_at = None;
        for (name, slot) in NAMES.into_iter().zip(&mut raw) {
            match params.value_with_metadata(name, LIMIT as u64) {
                Ok((bytes, meta)) => {
                    if name == KEYS {
                        updated_at = meta
                            .modified()?
                            .duration_since(UNIX_EPOCH)
                            .ok()
                            .and_then(|age| age.as_millis().try_into().ok());
                    }
                    tags.push(version(&meta, &bytes));
                    *slot = Some(bytes);
                }
                Err(ReadError::MissingKey) => tags.push("missing".into()),
                Err(error) => return Err(error),
            }
        }
        Ok(Self {
            raw,
            revision: tags.join("."),
            updated_at,
        })
    }

    fn values(&self) -> [Option<&[u8]>; 3] {
        self.raw.each_ref().map(Option::as_deref)
    }

    fn into_keys(self) -> Result<SshKeys, ReadError> {
        let [username, keys, _] = self.raw;
        let text = |value: Option<Vec<u8>>| {
            String::from_utf8(value.unwrap_or_default()).map_err(|_| ReadError::Malformed)
        };
        Ok(SshKeys {
            username: text(username)?,
            keys: text(keys)?,
            revision: self.revision,
            updated_at: self.updated_at,
        })
    }
}

struct Change<'a> {
    name: &'static str,
    next: Option<Staged<'a>>,
    original: Option<Staged<'a>>,
}

fn prepare<'a>(
    params: &'a Params,
    before: &Snapshot,
    after: [Option<&[u8]>; 3],
) -> Result<Vec<Change<'a>>, ReadError> {
    let stage = |name: &'static str, value: Option<&[u8]>| -> Result<_, ReadError> {
        let Some(bytes) = value else { return Ok(None) };
        let mut staged = Staged::for_batch(&params.1, name)?;
        staged.file.write_all(bytes)?;
        staged.file.sync_all()?;
        Ok(Some(staged))
    };
    let mut changes = Vec::new();
    for ((name, current), desired) in NAMES.into_iter().zip(before.values()).zip(after) {
        if current != desired {
            changes.push(Change {
                name,
                next: stage(name, desired)?,
                original: stage(name, current)?,
            });
        }
    }
    Ok(changes)
}

fn commit(
    params: &Params,
    mut changes: Vec<Change<'_>>,
    after: [Option<&[u8]>; 3],
) -> Result<SshKeys, ReadError> {
    let namespace = &params.0;
    let publish = |name: &str, staged: Option<Staged<'_>>| -> Result<(), ReadError> {
        if let Some(file) = staged {
            file.move_to(namespace)?;
        } else {
            unlinkat(&namespace.0, name, AtFlags::empty())?;
        }
        Ok(())
    };
    let mut applied = 0;
    let result = (|| {
        for change in &mut changes {
            publish(change.name, change.next.take())?;
            applied += 1;
        }
        namespace.0.sync_all()?;
        let saved = Snapshot::read(params)?;
        if saved.values() != after {
            return Err(ReadError::Io);
        }
        saved.into_keys()
    })();
    if result.is_err() {
        // Params has no multi-key rename. Restore only completed operations,
        // even if one rollback fails, with the native writer lock still held.
        for change in changes[..applied].iter_mut().rev() {
            let _ = publish(change.name, change.original.take());
        }
        let _ = namespace.0.sync_all();
    }
    result
}

impl Params {
    pub const SSH_KEYS_LIMIT: usize = LIMIT;

    pub fn valid_github_username(user: &str) -> bool {
        (1..=39).contains(&user.len())
            && !user.starts_with('-')
            && !user.ends_with('-')
            && user.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-')
    }

    pub fn ssh_keys(&self) -> Result<SshKeys, ReadError> {
        Snapshot::read(self)?.into_keys()
    }

    /// The caller validates the public key records before handing them to Params.
    pub fn save_ssh_keys(
        &self,
        expected: &str,
        replacement: Option<(&str, &str)>,
    ) -> Result<SshKeys, WriteError> {
        let after = match replacement {
            Some((user, keys)) => {
                if !Self::valid_github_username(user)
                    || keys.len() > LIMIT
                    || keys.trim().is_empty()
                    || keys.contains(['\r', '\0'])
                {
                    return Err(WriteError::Forbidden);
                }
                [Some(user.as_bytes()), Some(keys.as_bytes()), None]
            }
            None => [None, None, None],
        };
        let _guard = lock(&self.1)?;
        let current = Snapshot::read(self)?;
        if current.revision != expected {
            return Err(WriteError::Conflict);
        }
        let before = current.values();
        if before == after || (replacement.is_some() && before[..2] == after[..2]) {
            return Ok(current.into_keys()?);
        }
        let changes = prepare(self, &current, after)?;
        if Snapshot::read(self)?.revision != expected {
            return Err(WriteError::Conflict);
        }
        Ok(commit(self, changes, after)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        fs::{self, File},
        os::unix::fs::{PermissionsExt, symlink},
        path::PathBuf,
        time::Duration,
    };

    // The storage layer treats validated records as opaque. No real keys.
    const FIRST: (&str, &str) = ("fixture-a", "record-one\nrecord-two\n");
    const SECOND: (&str, &str) = ("fixture-b", "record-three\n");

    struct Trial(PathBuf);

    impl Trial {
        fn new() -> Self {
            let root =
                std::env::temp_dir().join(format!("carrot-ssh-{:016x}", getrandom::u64().unwrap()));
            fs::create_dir(&root).unwrap();
            fs::create_dir(root.join("d")).unwrap();
            Self(root)
        }

        fn params(&self) -> Params {
            Params::open(&self.0, "d").unwrap()
        }

        fn path(&self, name: &str) -> PathBuf {
            self.0.join("d").join(name)
        }
    }

    impl Drop for Trial {
        fn drop(&mut self) {
            fs::remove_dir_all(&self.0).unwrap();
        }
    }

    #[test]
    fn refresh_preserves_noop_mtime_and_detects_native_replacement() {
        let trial = Trial::new();
        let params = trial.params();
        let empty = params.ssh_keys().unwrap();
        assert!(empty.keys.is_empty() && empty.username.is_empty() && empty.updated_at.is_none());
        let added = params.save_ssh_keys(&empty.revision, Some(FIRST)).unwrap();
        assert!(added.keys == FIRST.1 && added.username == FIRST.0);
        assert!(!trial.path(LEGACY).exists());
        assert_eq!(
            fs::metadata(trial.path(KEYS)).unwrap().permissions().mode() & 0o777,
            0o600
        );
        assert!(matches!(
            params.save_ssh_keys(&empty.revision, None),
            Err(WriteError::Conflict)
        ));

        let stamp = 1_700_000_000_123;
        File::open(trial.path(KEYS))
            .unwrap()
            .set_modified(UNIX_EPOCH + Duration::from_millis(stamp))
            .unwrap();
        let current = params.ssh_keys().unwrap();
        let unchanged = params
            .save_ssh_keys(&current.revision, Some(FIRST))
            .unwrap();
        assert_eq!(unchanged.updated_at, Some(stamp));
        assert_eq!(unchanged.revision, current.revision);
        let changed = params
            .save_ssh_keys(&current.revision, Some(SECOND))
            .unwrap();
        assert!(changed.keys == SECOND.1 && changed.username == SECOND.0);
        fs::write(trial.path("native"), SECOND.1).unwrap();
        fs::rename(trial.path("native"), trial.path(KEYS)).unwrap();
        assert!(matches!(
            params.save_ssh_keys(&changed.revision, None),
            Err(WriteError::Conflict)
        ));
    }

    #[test]
    fn removes_partial_records_and_legacy_marker_without_creating_missing_keys() {
        let trial = Trial::new();
        let params = trial.params();
        for (name, value) in [
            (USER, FIRST.0),
            (KEYS, FIRST.1),
            (LEGACY, "123"),
            (USER, ""),
        ] {
            fs::write(trial.path(name), value).unwrap();
            let revision = params.ssh_keys().unwrap().revision;
            let cleared = params.save_ssh_keys(&revision, None).unwrap();
            assert!(
                cleared.username.is_empty()
                    && cleared.keys.is_empty()
                    && cleared.updated_at.is_none()
            );
            assert!(NAMES.iter().all(|name| !trial.path(name).exists()));
        }
        fs::write(trial.path(LEGACY), "123").unwrap();
        let revision = params.ssh_keys().unwrap().revision;
        params.save_ssh_keys(&revision, Some(FIRST)).unwrap();
        assert!(!trial.path(LEGACY).exists());
    }

    #[test]
    fn bounded_and_nofollow_checks_precede_publication() {
        let trial = Trial::new();
        let params = trial.params();
        fs::write(trial.path(USER), FIRST.0).unwrap();
        let revision = params.ssh_keys().unwrap().revision;
        assert!(matches!(
            params.save_ssh_keys(&revision, Some((FIRST.0, &"x".repeat(LIMIT + 1)))),
            Err(WriteError::Forbidden)
        ));
        symlink(USER, trial.path(KEYS)).unwrap();
        assert!(matches!(params.ssh_keys(), Err(ReadError::InvalidPath)));
        assert!(matches!(
            params.save_ssh_keys(&revision, Some(SECOND)),
            Err(WriteError::Unavailable)
        ));
        assert!(trial.path(KEYS).is_symlink());
        assert_eq!(fs::read_to_string(trial.path(USER)).unwrap(), FIRST.0);
    }

    #[test]
    fn failed_second_publish_rolls_back_the_first_and_cleans_staging() {
        let trial = Trial::new();
        let params = trial.params();
        fs::write(trial.path(USER), FIRST.0).unwrap();
        fs::write(trial.path(KEYS), FIRST.1).unwrap();
        let _guard = lock(&params.1).unwrap();
        let before = Snapshot::read(&params).unwrap();
        let after = [Some(SECOND.0.as_bytes()), Some(SECOND.1.as_bytes()), None];
        let changes = prepare(&params, &before, after).unwrap();
        // Lose the second staged replacement, producing a real rename error
        // even in test runners that can bypass filesystem permission checks.
        for entry in fs::read_dir(&trial.0).unwrap() {
            let path = entry.unwrap().path();
            if path.is_file() && fs::read(&path).unwrap() == SECOND.1.as_bytes() {
                fs::remove_file(path).unwrap();
            }
        }
        assert!(commit(&params, changes, after).is_err());
        assert!(Snapshot::read(&params).unwrap().values() == before.values());
        assert_eq!(fs::read_dir(&trial.0).unwrap().count(), 2); // namespace and .lock
    }
}
