#![cfg(unix)]

use carrot_platform::{Params, ReadError, UploadKey, WebSettings};
use std::fs;
use std::os::unix::fs::{MetadataExt, PermissionsExt, symlink};
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

struct TempRoot(PathBuf);

impl TempRoot {
    fn new() -> Self {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let root = std::env::temp_dir().join(format!(
            "carrot-platform-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&root).unwrap();
        Self(root)
    }
}

impl Drop for TempRoot {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn follows_the_native_params_directory_link_and_rereads_keys() {
    let root = TempRoot::new();
    let values = root.0.join(".tmp_ABC123");
    fs::create_dir(&values).unwrap();
    symlink(&values, root.0.join("d")).unwrap();
    symlink(".tmp_ABC123", root.0.join("test-prefix")).unwrap();
    fs::write(values.join("IsMetric"), "1").unwrap();
    fs::write(values.join("ShowCustomBrightness"), "60").unwrap();

    let params = Params::open(&root.0, "d").unwrap();
    assert_eq!(params.is_metric(), Ok(true));
    assert_eq!(params.show_custom_brightness(), Ok(60));
    fs::write(root.0.join("new"), "0").unwrap();
    fs::rename(root.0.join("new"), values.join("IsMetric")).unwrap();
    assert_eq!(params.is_metric(), Ok(false));
    assert_eq!(
        Params::open(&root.0, "test-prefix").unwrap().is_metric(),
        Ok(false)
    );
    assert!(!root.0.join(".lock").exists());
}

#[test]
fn missing_or_invalid_values_never_become_defaults() {
    let root = TempRoot::new();
    assert_eq!(
        Params::open(&root.0, "d").err(),
        Some(ReadError::MissingFile)
    );
    assert_eq!(
        WebSettings::read(&root.0).err(),
        Some(ReadError::MissingFile)
    );
    assert_eq!(fs::read_dir(&root.0).unwrap().count(), 0);
    fs::create_dir(root.0.join("d")).unwrap();
    let params = Params::open(&root.0, "d").unwrap();
    assert_eq!(params.is_metric(), Err(ReadError::MissingKey));
    fs::write(root.0.join("d/IsMetric"), "true").unwrap();
    assert_eq!(params.is_metric(), Err(ReadError::Malformed));
    for bad in ["", "-1", "101", "60.0", "60x"] {
        fs::write(root.0.join("d/ShowCustomBrightness"), bad).unwrap();
        assert_eq!(params.show_custom_brightness(), Err(ReadError::Malformed));
    }
    fs::write(root.0.join("d/IsMetric"), [b'1'; 33]).unwrap();
    assert_eq!(params.is_metric(), Err(ReadError::TooLarge));
}

#[test]
fn reads_legacy_fields_without_modifying_the_file() {
    let root = TempRoot::new();
    fs::create_dir(root.0.join("state")).unwrap();
    let file = root.0.join("state/web_settings.json");
    let legacy = r#"{"web_language":"main_zh-CHT","toss_upload_url":" https://old.invalid/ ","future":{"keep":true}}"#;
    fs::write(&file, legacy).unwrap();
    let settings = WebSettings::read(&root.0).unwrap();
    assert_eq!(settings.language(), Ok("zh"));
    let upload = settings.upload_url().unwrap();
    assert_eq!(upload.key, UploadKey::TossUploadUrl);
    assert_eq!(upload.value, "https://old.invalid");
    assert_eq!(fs::read_to_string(&file).unwrap(), legacy);

    fs::write(
        &file,
        r#"{"web_upload_url":"https://new.invalid","toss_upload_url":"https://old.invalid"}"#,
    )
    .unwrap();
    let settings = WebSettings::read(&root.0).unwrap();
    let upload = settings.upload_url().unwrap();
    assert_eq!(upload.key, UploadKey::WebUploadUrl);
    assert_eq!(upload.value, "https://new.invalid");
    assert_eq!(settings.language(), Err(ReadError::MissingKey));
    fs::write(
        &file,
        r#"{"web_upload_url":null,"toss_upload_url":"https://old.invalid"}"#,
    )
    .unwrap();
    let settings = WebSettings::read(&root.0).unwrap();
    assert_eq!(settings.upload_url().err(), Some(ReadError::Malformed));
}

#[test]
fn rejects_broken_or_oversized_settings() {
    let root = TempRoot::new();
    fs::create_dir(root.0.join("state")).unwrap();
    let file = root.0.join("state/web_settings.json");
    for bad in ["{", "[]", "null", r#"{"broken":}"#] {
        fs::write(&file, bad).unwrap();
        assert_eq!(WebSettings::read(&root.0).err(), Some(ReadError::Malformed));
    }
    fs::write(&file, vec![b' '; 65537]).unwrap();
    assert_eq!(WebSettings::read(&root.0).err(), Some(ReadError::TooLarge));
}

#[test]
fn confines_prefixes_and_rejects_links_below_the_namespace() {
    let root = TempRoot::new();
    let outside = TempRoot::new();
    fs::write(outside.0.join("IsMetric"), "1").unwrap();
    symlink(&outside.0, root.0.join("escape")).unwrap();
    symlink("escape", root.0.join("chain")).unwrap();
    for prefix in ["", ".", "..", "d/..", "/tmp", "escape", "chain"] {
        assert_eq!(
            Params::open(&root.0, prefix).err(),
            Some(ReadError::InvalidPath)
        );
    }
    fs::create_dir(root.0.join("d")).unwrap();
    symlink(outside.0.join("IsMetric"), root.0.join("d/IsMetric")).unwrap();
    assert_eq!(
        Params::open(&root.0, "d").unwrap().is_metric(),
        Err(ReadError::InvalidPath)
    );
    symlink(&outside.0, root.0.join("state")).unwrap();
    assert_eq!(
        WebSettings::read(&root.0).err(),
        Some(ReadError::InvalidPath)
    );
}

#[test]
fn permission_errors_are_distinct_from_missing_data() {
    let root = TempRoot::new();
    if fs::metadata(&root.0).unwrap().uid() == 0 {
        eprintln!("Run as an unprivileged user to exercise mode 000");
        return;
    }
    fs::create_dir(root.0.join("d")).unwrap();
    fs::create_dir(root.0.join("state")).unwrap();
    for file in ["d/IsMetric", "state/web_settings.json"] {
        let path = root.0.join(file);
        fs::write(&path, "").unwrap();
        fs::set_permissions(&path, fs::Permissions::from_mode(0o000)).unwrap();
    }
    let params = Params::open(&root.0, "d").unwrap();
    assert_eq!(params.is_metric(), Err(ReadError::PermissionDenied));
    assert_eq!(
        WebSettings::read(&root.0).err(),
        Some(ReadError::PermissionDenied)
    );
}
