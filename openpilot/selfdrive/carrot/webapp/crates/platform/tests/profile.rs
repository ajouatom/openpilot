#![cfg(unix)]

use carrot_platform::{BRIGHTNESS_KEY, Params, SettingsBatch, SettingsWriter, WriteError};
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
    let writer = SettingsWriter::open(&root.0, "d").unwrap();
    let before = writer.params().brightness().unwrap();
    assert_eq!(
        Params::update_brightness(&root.0, "d", &before.version, 42),
        Err(WriteError::Unavailable)
    );
    writer.put_setting("StoppingAccel", "-125").unwrap();
    assert_eq!(
        writer.put_setting("Missing", "1"),
        Err(WriteError::Unavailable)
    );
    writer
        .put_setting("SoundLanguageSetting", "main_ko")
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
        SettingsWriter::open(&root.0, "d"),
        Err(WriteError::Unavailable)
    ));
    drop(writer);
    Params::update_brightness(&root.0, "d", &before.version, 42).unwrap();
}

#[test]
fn rejects_exclusions_unsafe_targets_and_malformed_values() {
    let root = TempRoot::new();
    let values = root.0.join("d");
    let batch = SettingsBatch::open(&root.0, "d").unwrap();
    for key in [
        "NNFF",
        "DriverMonitoringEnabled",
        "ModelVSignalDecel",
        "CarrotResearchMode",
    ] {
        fs::write(values.join(key), "0").unwrap();
        let targets = [
            (BRIGHTNESS_KEY.into(), "42".into()),
            (key.to_owned(), "1".into()),
        ];
        assert!(matches!(
            batch.prepare_profile(&targets),
            Err(WriteError::Forbidden)
        ));
        assert_eq!(fs::read_to_string(values.join(key)).unwrap(), "0");
    }
    let writer = SettingsWriter::open(&root.0, "d").unwrap();
    symlink(BRIGHTNESS_KEY, values.join("Linked")).unwrap();
    fs::create_dir(values.join("Directory")).unwrap();
    fs::write(values.join("Malformed"), "1.5").unwrap();
    for key in ["Linked", "Directory", "Malformed"] {
        assert_eq!(writer.put_setting(key, "1"), Err(WriteError::Unavailable));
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
        assert_eq!(writer.put_setting(key, value), Err(WriteError::Forbidden));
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
