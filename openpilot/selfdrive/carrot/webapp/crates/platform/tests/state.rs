#![cfg(unix)]

use carrot_platform::{ReadError, StateFile, StateFiles};
use std::fs;
use std::os::unix::fs::symlink;
use std::path::PathBuf;

struct TempRoot(PathBuf);

impl TempRoot {
    fn new() -> Self {
        let path =
            std::env::temp_dir().join(format!("carrot-state-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }

    fn open(&self) -> StateFiles {
        StateFiles::open(&self.0).unwrap()
    }
}

impl Drop for TempRoot {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn missing_reads_create_nothing_and_each_file_has_a_bound() {
    let root = TempRoot::new();
    let dir = root.0.join("state");
    assert_eq!(StateFiles::open(&dir).err(), Some(ReadError::MissingFile));
    let state = root.open();
    assert!(state.favorites().unwrap().is_empty());
    assert_eq!(state.read(StateFile::Baseline), Ok(None));
    assert_eq!(state.read(StateFile::History), Ok(None));
    assert!(!dir.exists());
    for (file, name, limit) in [
        (StateFile::Favorites, "setting_favorites.json", 64 * 1024),
        (StateFile::Baseline, "fingerprint_baseline.json", 256 * 1024),
        (StateFile::History, "param_changes.jsonl", 2 * 1024 * 1024),
    ] {
        let bytes = vec![b'x'; limit];
        state.write(file, &bytes).unwrap();
        assert_eq!(state.read(file), Ok(Some(bytes.clone())));
        let too_big = vec![b'x'; limit + 1];
        assert_eq!(state.write(file, &too_big), Err(ReadError::TooLarge));
        assert_eq!(fs::read(dir.join(name)).unwrap(), bytes);
        fs::write(dir.join(name), &too_big).unwrap();
        assert_eq!(state.read(file), Err(ReadError::TooLarge));
        assert_eq!(state.write(file, b"{}"), Err(ReadError::TooLarge));
        assert_eq!(
            fs::metadata(dir.join(name)).unwrap().len(),
            (limit + 1) as u64
        );
    }
}

#[test]
fn legacy_favorites_keep_order_hidden_names_and_unknown_fields() {
    let root = TempRoot::new();
    let state = root.open();
    state.write(StateFile::Favorites, br#"{"favorites":["Hidden"," A ","","Hidden","B","A"],"future":1234567890123456789012345}"#).unwrap();
    assert_eq!(state.favorites().unwrap(), ["Hidden", "A", "B"]);
    assert_eq!(state.set_favorite("A", false).unwrap(), ["Hidden", "B"]);
    assert_eq!(state.set_favorite("C", true).unwrap(), ["Hidden", "B", "C"]);
    let saved = fs::read_to_string(root.0.join("state/setting_favorites.json")).unwrap();
    assert_eq!(
        saved,
        r#"{"favorites":["Hidden","B","C"],"future":1234567890123456789012345}"#
    );
}

#[test]
fn full_favorites_reject_additions_without_evicting_hidden_names() {
    let root = TempRoot::new();
    let state = root.open();
    let names: Vec<_> = (0..200).map(|i| i.to_string()).collect();
    let bytes = serde_json::to_vec(&serde_json::json!({"favorites": names})).unwrap();
    state.write(StateFile::Favorites, &bytes).unwrap();
    assert_eq!(
        state.set_favorite("new", true),
        Err(ReadError::InvalidPatch)
    );
    assert_eq!(state.read(StateFile::Favorites), Ok(Some(bytes)));
    assert_eq!(state.set_favorite("99", true).unwrap(), names);
    assert_eq!(state.set_favorite("99", false).unwrap().len(), 199);
    assert_eq!(state.set_favorite("new", true).unwrap().len(), 200);
}

#[test]
fn damaged_favorites_and_links_remain_untouched() {
    let root = TempRoot::new();
    let outside = TempRoot::new();
    let dir = root.0.join("state");
    symlink(&outside.0, &dir).unwrap();
    assert_eq!(
        root.open().set_favorite("A", true),
        Err(ReadError::InvalidPath)
    );
    assert_eq!(fs::read_dir(&outside.0).unwrap().count(), 0);
    fs::remove_file(&dir).unwrap();
    fs::create_dir(&dir).unwrap();
    let file = dir.join("setting_favorites.json");
    let state = root.open();
    for raw in [
        "{",
        "[]",
        "{}",
        r#"{"favorites":false}"#,
        r#"{"favorites":[42]}"#,
        r#"{"favorites":[],"favorites":[]}"#,
    ] {
        fs::write(&file, raw).unwrap();
        assert_eq!(state.set_favorite("A", true), Err(ReadError::Malformed));
        assert_eq!(fs::read_to_string(&file).unwrap(), raw);
    }
    fs::remove_file(&file).unwrap();
    let target = outside.0.join("target");
    fs::write(&target, "{}").unwrap();
    symlink(&target, &file).unwrap();
    assert_eq!(
        state.read(StateFile::Favorites),
        Err(ReadError::InvalidPath)
    );
    assert_eq!(
        state.write(StateFile::Favorites, b"[]"),
        Err(ReadError::InvalidPath)
    );
    assert!(file.is_symlink());
    assert_eq!(fs::read_to_string(target).unwrap(), "{}");
}

#[test]
fn concurrent_favorites_merge_across_sessions() {
    let root = TempRoot::new();
    let start = std::sync::Barrier::new(2);
    std::thread::scope(|scope| {
        for name in ["A", "B"] {
            let (start, root) = (&start, &root);
            scope.spawn(move || {
                start.wait();
                root.open().set_favorite(name, true).unwrap();
            });
        }
    });
    let mut saved = root.open().favorites().unwrap();
    saved.sort();
    assert_eq!(saved, ["A", "B"]);
}
