#![cfg(unix)]

use carrot_platform::{
    BACKUP_FIELDS,
    MapboxKey::{Public, Secret},
    Params, ReadError, WriteError,
};
use std::{
    fs,
    os::unix::fs::{PermissionsExt, symlink},
    path::PathBuf,
};

struct Trial(PathBuf);

impl Trial {
    fn new() -> Self {
        let root =
            std::env::temp_dir().join(format!("carrot-mapbox-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        fs::create_dir(root.join("d")).unwrap();
        Self(root)
    }
}

impl Drop for Trial {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn keys_are_independent_masked_and_excluded_from_backup() {
    let trial = Trial::new();
    let params = Params::open(&trial.0, "d").unwrap();
    let public = params.mapbox_status(Public).unwrap();
    let secret = params.mapbox_status(Secret).unwrap();
    assert!(!public.configured && public.masked.is_empty());
    assert!(params.mapbox_token(Secret).unwrap().is_none());
    assert!(!trial.0.join(".lock").exists());
    assert_eq!(fs::read_dir(trial.0.join("d")).unwrap().count(), 0);

    for (key, name, prefix, initial) in [
        (Public, "MapboxPublicKey", "pk.", public),
        (Secret, "MapboxSecretKey", "sk.", secret),
    ] {
        assert!(
            !BACKUP_FIELDS
                .iter()
                .any(|f| f.name == name && !f.excluded())
        );
        let path = trial.0.join("d").join(name);
        let token = format!("{prefix}first-hidden-part-last");
        let saved = params
            .write_mapbox_token(key, &initial.revision, Some(&token))
            .unwrap();
        assert!(saved.configured);
        assert_eq!(saved.masked, format!("{prefix}first…last"));
        assert!(!format!("{saved:?}").contains("hidden-part"));
        assert_eq!(params.mapbox_status(key).unwrap(), saved);
        assert!(params.mapbox_token(key).unwrap().as_ref() == Some(&token));
        assert_eq!(fs::metadata(&path).unwrap().permissions().mode() & 0o077, 0);

        // A native replacement with identical content still supersedes the editor.
        let stage = trial.0.join("native");
        fs::write(&stage, token).unwrap();
        fs::rename(&stage, &path).unwrap();
        assert_eq!(
            params.write_mapbox_token(key, &saved.revision, None),
            Err(WriteError::Conflict)
        );
        let current = params.mapbox_status(key).unwrap();
        assert_eq!(current.masked, saved.masked);
        let cleared = params
            .write_mapbox_token(key, &current.revision, None)
            .unwrap();
        assert!(!cleared.configured && cleared.masked.is_empty());
        assert_ne!(cleared.revision, initial.revision);
        assert_eq!(fs::metadata(path).unwrap().len(), 0);
        assert!(params.mapbox_token(key).unwrap().is_none());
    }
}

#[test]
fn legacy_values_are_trimmed_and_unsafe_storage_is_never_overwritten() {
    let trial = Trial::new();
    let params = Params::open(&trial.0, "d").unwrap();
    let path = trial.0.join("d/MapboxSecretKey");
    for (value, masked) in [
        (" \n", ""),
        ("abc", "…"),
        (" sk.short\n", "sk.…"),
        ("한글", "…"),
    ] {
        fs::write(&path, value).unwrap();
        assert_eq!(params.mapbox_status(Secret).unwrap().masked, masked);
    }
    let revision = params.mapbox_status(Secret).unwrap().revision;
    for invalid in [
        "",
        "sk.short",
        "pk.wrong-key-for-this-slot",
        "sk.invalid whitespace",
    ] {
        assert_eq!(
            params.write_mapbox_token(Secret, &revision, Some(invalid)),
            Err(WriteError::Forbidden)
        );
    }
    fs::write(&path, [0xff]).unwrap();
    assert_eq!(params.mapbox_status(Secret), Err(ReadError::Malformed));
    fs::write(&path, [b'a'; 2049]).unwrap();
    assert_eq!(params.mapbox_status(Secret), Err(ReadError::TooLarge));
    fs::remove_file(&path).unwrap();
    symlink("unrelated", &path).unwrap();
    assert_eq!(params.mapbox_status(Secret), Err(ReadError::InvalidPath));
    assert_eq!(
        params.write_mapbox_token(Secret, &revision, None),
        Err(WriteError::Unavailable)
    );
    assert!(path.is_symlink());
}
