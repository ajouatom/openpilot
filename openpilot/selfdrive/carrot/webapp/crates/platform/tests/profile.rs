#![cfg(unix)]

use carrot_platform::{BRIGHTNESS_KEY, Params, ProfileWriter, WriteError};
use std::cell::Cell;
use std::fs;
use std::os::unix::fs::symlink;
use std::path::PathBuf;

struct TempRoot(PathBuf);

impl TempRoot {
    fn new() -> Self {
        let root =
            std::env::temp_dir().join(format!("carrot-profile-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        let values = root.join(".tmp_ABC123");
        fs::create_dir(&values).unwrap();
        symlink(&values, root.join("d")).unwrap();
        fs::write(values.join(BRIGHTNESS_KEY), "37").unwrap();
        fs::write(values.join("StoppingAccel"), "-150").unwrap();
        fs::write(values.join("SoundLanguageSetting"), "auto").unwrap();
        Self(root)
    }
}

impl Drop for TempRoot {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn one_native_lock_covers_snapshot_partial_apply_and_readback() {
    let root = TempRoot::new();
    let writer = ProfileWriter::open(&root.0, "d").unwrap();
    let before = writer.params().brightness().unwrap();
    assert_eq!(
        Params::update_brightness(&root.0, "d", &before.version, 42, || true),
        Err(WriteError::Unavailable)
    );
    writer.put("StoppingAccel", "-125", || true).unwrap();
    assert_eq!(
        writer.put("Missing", "1", || true),
        Err(WriteError::Unavailable)
    );
    writer
        .put("SoundLanguageSetting", "main_ko", || true)
        .unwrap();
    assert_eq!(writer.params().setting_int("StoppingAccel"), Ok(-125));
    assert_eq!(
        writer
            .params()
            .setting_text("SoundLanguageSetting")
            .as_deref(),
        Ok("main_ko")
    );
    assert!(!root.0.join("d/Missing").exists());
    assert!(matches!(
        ProfileWriter::open(&root.0, "d"),
        Err(WriteError::Unavailable)
    ));
    drop(writer);
    Params::update_brightness(&root.0, "d", &before.version, 42, || true).unwrap();
}

#[test]
fn revoked_access_discards_the_staged_value() {
    let root = TempRoot::new();
    let writer = ProfileWriter::open(&root.0, "d").unwrap();
    let before = writer.params().brightness().unwrap();
    let first = Cell::new(true);
    assert_eq!(
        writer.put(BRIGHTNESS_KEY, "42", || first.replace(false)),
        Err(WriteError::Forbidden)
    );
    assert_eq!(writer.params().brightness(), Ok(before));
    assert_eq!(fs::read_dir(&root.0).unwrap().count(), 3); // namespace, d and .lock
}

#[test]
fn rejects_exclusions_unsafe_targets_and_malformed_values() {
    let root = TempRoot::new();
    let values = root.0.join("d");
    let writer = ProfileWriter::open(&root.0, "d").unwrap();
    for key in ["NNFF", "DriverMonitoringEnabled", "ModelVSignalDecel"] {
        fs::write(values.join(key), "0").unwrap();
        assert_eq!(writer.put(key, "1", || true), Err(WriteError::Forbidden));
        assert_eq!(fs::read_to_string(values.join(key)).unwrap(), "0");
    }
    symlink(BRIGHTNESS_KEY, values.join("Linked")).unwrap();
    fs::create_dir(values.join("Directory")).unwrap();
    fs::write(values.join("Malformed"), "1.5").unwrap();
    for key in ["Linked", "Directory", "Malformed"] {
        assert_eq!(writer.put(key, "1", || true), Err(WriteError::Unavailable));
    }
    assert!(values.join("Linked").is_symlink());
    assert_eq!(writer.params().show_custom_brightness(), Ok(37));
    for (key, value) in [
        ("../d/StoppingAccel", "1"),
        ("StoppingAccel", "1.5"),
        ("StoppingAccel", "9223372036854775808"),
        ("StoppingAccel", &"0".repeat(33)),
        ("SoundLanguageSetting", " "),
        ("SoundLanguageSetting", "auto\n"),
        ("SoundLanguageSetting", &"a".repeat(65)),
    ] {
        assert_eq!(writer.put(key, value, || true), Err(WriteError::Forbidden));
    }
    assert_eq!(writer.params().setting_int("StoppingAccel"), Ok(-150));
    assert_eq!(
        writer
            .params()
            .setting_text("SoundLanguageSetting")
            .as_deref(),
        Ok("auto")
    );
}
