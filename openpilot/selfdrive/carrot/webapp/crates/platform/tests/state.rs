#![cfg(unix)]

use carrot_platform::{ReadError, StateFile, StateFiles, WebSettings};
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
    assert!(state.unit_indices().unwrap().is_empty());
    assert_eq!(state.read(StateFile::Baseline), Ok(None));
    assert_eq!(state.read(StateFile::History), Ok(None));
    assert!(!dir.exists());
    for (file, name, limit) in [
        (StateFile::Favorites, "setting_favorites.json", 64 * 1024),
        (StateFile::UnitIndices, "setting_unit_index.json", 64 * 1024),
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
fn an_empty_file_left_by_a_power_cut_counts_as_missing() {
    let root = TempRoot::new();
    let dir = root.0.join("state");
    fs::create_dir(&dir).unwrap();
    let state = root.open();
    for (file, name) in [
        (StateFile::Favorites, "setting_favorites.json"),
        (StateFile::UnitIndices, "setting_unit_index.json"),
        (StateFile::Profiles, "setting_profiles.json"),
        (StateFile::Intro, "intro.json"),
        (StateFile::Baseline, "fingerprint_baseline.json"),
        (StateFile::BeforeRestore, "params_before_restore.json"),
    ] {
        fs::write(dir.join(name), "").unwrap();
        assert_eq!(state.read(file), Ok(None), "{name}");
        // Still a sign that this device was used before.
        assert_eq!(state.exists(file), Ok(true), "{name}");
        state.write(file, b"{").unwrap();
        assert_eq!(state.read(file), Ok(Some(b"{".to_vec())), "{name}");
    }
    drop(state);

    let web = dir.join("web_settings.json");
    fs::write(&web, "").unwrap();
    let fresh = WebSettings::read_preferences(&root.0).unwrap();
    assert!(WebSettings::read_update_policy(&root.0).is_ok());
    assert!(!WebSettings::read_upload_preference(&root.0).unwrap());
    let patch = serde_json::Map::from_iter([("web_language".into(), "en".into())]);
    WebSettings::update(&root.0, &patch).unwrap();
    let saved = WebSettings::read_preferences(&root.0).unwrap();
    assert_eq!(saved["web_language"], "en");
    assert_eq!(saved.len(), fresh.len());

    fs::write(&web, "").unwrap();
    let target = WebSettings::read_upload_target(&root.0).unwrap();
    let address = Some("https://upload.example");
    WebSettings::save_upload_target(&root.0, &target.revision, address).unwrap();
    assert!(WebSettings::read_upload_preference(&root.0).unwrap());

    fs::write(&web, "").unwrap();
    let old = root.0.join("old");
    fs::create_dir(&old).unwrap();
    fs::write(old.join("web_settings.json"), r#"{"web_language":"ko"}"#).unwrap();
    assert_eq!(WebSettings::import_legacy(&root.0, &old), Ok(true));
    let saved = WebSettings::read_preferences(&root.0).unwrap();
    assert_eq!(saved["web_language"], "ko");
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

#[test]
fn unit_indices_compare_only_the_edited_key_and_preserve_hidden_entries() {
    let root = TempRoot::new();
    let file = StateFile::UnitIndices;
    root.open()
        .write(
            file,
            br#"{"units":{"Hidden":5,"A":0},"future":1234567890123456789012345}"#,
        )
        .unwrap();
    let start = std::sync::Barrier::new(2);
    std::thread::scope(|scope| {
        for (name, index) in [("A", 2), ("B", 3)] {
            let (start, root) = (&start, &root);
            scope.spawn(move || {
                start.wait();
                root.open().set_unit_index(name, index, 0).unwrap();
            });
        }
    });
    let state = root.open();
    let saved = state.read(file).unwrap();
    assert_eq!(
        state.set_unit_index("A", 4, 0),
        Err(ReadError::InvalidPatch)
    );
    assert_eq!(state.read(file).unwrap(), saved);
    let units = state.set_unit_index("A", 0, 2).unwrap();
    assert!(!units.contains_key("A"));
    assert_eq!(state.unit_indices().unwrap(), units);
    assert_eq!(
        fs::read_to_string(root.0.join("state/setting_unit_index.json")).unwrap(),
        r#"{"future":1234567890123456789012345,"unit_resets":["A"],"units":{"B":3,"Hidden":5}}"#
    );
}

#[test]
fn unit_indices_reject_damaged_files_and_full_maps_without_overwriting() {
    let root = TempRoot::new();
    let file = StateFile::UnitIndices;
    let state = root.open();
    for raw in [
        r#"{}"#,
        r#"{"units":[]}"#,
        r#"{"units":{"A":1,"A":2}}"#,
        r#"{"units":{"Hidden":6}}"#,
        r#"{"units":{"Hidden":true}}"#,
    ] {
        state.write(file, raw.as_bytes()).unwrap();
        assert_eq!(state.set_unit_index("A", 1, 0), Err(ReadError::Malformed));
        assert_eq!(state.read(file).unwrap().unwrap(), raw.as_bytes());
    }
    let units: std::collections::BTreeMap<_, _> = (0..400).map(|i| (i.to_string(), 1)).collect();
    let bytes = serde_json::to_vec(&serde_json::json!({"units": units})).unwrap();
    state.write(file, &bytes).unwrap();
    assert_eq!(state.set_unit_index("new", 1, 0), Err(ReadError::TooLarge));
    assert_eq!(
        state.set_unit_index("0", 6, 1),
        Err(ReadError::InvalidPatch)
    );
    assert_eq!(state.read(file), Ok(Some(bytes)));
    assert_eq!(state.set_unit_index("0", 5, 1).unwrap().len(), 400);
    assert_eq!(state.set_unit_index("0", 0, 5).unwrap().len(), 399);
    assert_eq!(state.set_unit_index("new", 1, 0).unwrap().len(), 400);
}

#[test]
fn a_damaged_history_is_linked_aside_without_changing_it() {
    use std::os::unix::fs::MetadataExt;
    let root = TempRoot::new();
    let state = root.open();
    assert_eq!(state.keep_damaged_history(), Err(ReadError::MissingFile));
    let live = root.0.join("state/param_changes.jsonl");
    fs::write(&live, "broken").unwrap();
    let inode = fs::metadata(&live).unwrap().ino();
    assert_eq!(
        StateFiles::read_only(&root.0)
            .unwrap()
            .keep_damaged_history(),
        Err(ReadError::PermissionDenied)
    );
    let name = state.keep_damaged_history().unwrap();
    assert_eq!(name, "param_changes.damaged-1.jsonl");
    // Power was lost before the live name was replaced.
    assert_eq!(state.keep_damaged_history().unwrap(), name);
    assert_eq!(fs::read(&live).unwrap(), b"broken");
    state.write(StateFile::History, b"new").unwrap();
    let kept = root.0.join("state").join(&name);
    assert_eq!(fs::read(&kept).unwrap(), b"broken");
    assert_eq!(fs::metadata(&kept).unwrap().ino(), inode);
    assert_eq!(
        state.read_damaged_history(Some(&name)),
        Ok(Some(b"broken".to_vec()))
    );
    assert_eq!(
        state.keep_damaged_history().unwrap(),
        "param_changes.damaged-2.jsonl"
    );
    for other in ["setting_profiles.json", "../state/param_changes.jsonl", ""] {
        assert_eq!(
            state.read_damaged_history(Some(other)),
            Err(ReadError::InvalidPath)
        );
    }
    // Neither the limit nor a symlink with the next name costs an older copy.
    symlink(&live, root.0.join("state/param_changes.damaged-3.jsonl")).unwrap();
    state.write(StateFile::History, b"third").unwrap();
    assert_eq!(
        state.keep_damaged_history().unwrap(),
        "param_changes.damaged-4.jsonl"
    );
    for number in 5..=50 {
        let path = format!("state/param_changes.damaged-{number}.jsonl");
        fs::write(root.0.join(path), "old").unwrap();
    }
    state.write(StateFile::History, b"full").unwrap();
    assert_eq!(state.keep_damaged_history(), Err(ReadError::TooLarge));
    assert_eq!(fs::read(&live).unwrap(), b"full");
    assert_eq!(fs::read(&kept).unwrap(), b"broken");
}
