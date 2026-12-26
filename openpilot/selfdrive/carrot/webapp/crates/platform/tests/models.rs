#![cfg(unix)]

use carrot_platform::{
    ReadError,
    models::{ModelError, ModelFiles},
};
use rustix::time::{ClockId, clock_gettime};
use serde_json::{Value, json};
use std::{fs, os::unix::fs::symlink, path::PathBuf};

struct Fixture {
    root: PathBuf,
    models: PathBuf,
    catalog: PathBuf,
    files: ModelFiles,
}

impl Fixture {
    fn new() -> Self {
        let root =
            std::env::temp_dir().join(format!("carrot-models-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        let proc = root.join("proc/sys/kernel/random");
        fs::create_dir_all(&proc).unwrap();
        fs::write(proc.join("boot_id"), "test-boot\n").unwrap();
        let models = root.join("models");
        let catalog =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../../modeld/model_catalog");
        let files = ModelFiles::new(&root, &models, &catalog);
        Self {
            root,
            models,
            catalog,
            files,
        }
    }

    fn write(&self, name: &str, data: Value) {
        fs::write(self.models.join(name), data.to_string()).unwrap();
    }

    fn metadata(&self, name: &str) -> Value {
        serde_json::from_slice(&fs::read(self.catalog.join(name)).unwrap()).unwrap()
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.root).unwrap();
    }
}

#[test]
fn frozen_and_pending_choices_are_independent_and_retired_models_cannot_be_selected() {
    let fixture = Fixture::new();
    let files = &fixture.files;
    let defaults = files.library().unwrap();
    assert!(!fixture.models.exists());
    assert_eq!(defaults.internal.current, None);
    assert_eq!(defaults.external.current, None);
    assert_eq!(defaults.internal.pending, "cd210");
    assert_eq!(defaults.external.pending, "n16");
    assert!(
        defaults
            .internal
            .options
            .iter()
            .any(|m| m.id == "k-model" && m.noo)
    );
    assert!(
        defaults
            .external
            .options
            .iter()
            .any(|m| m.id == "springbock-noo-v8" && m.jetson_only && m.noo)
    );
    assert!(!defaults.external.options.iter().any(|m| m.id == "md-v3"));

    fs::create_dir(&fixture.models).unwrap();
    let boot = json!({"boot":"test-boot", "selected":"md-v3", "internal":"cd210", "internal_failed": true});
    fixture.write("boot-selection.json", boot.clone());
    fixture.write("selection.json", json!({"selected":"md-v3"}));
    assert_eq!(
        files.select(false, "md-v3", "n16").unwrap_err(),
        ModelError::Invalid
    );
    let changed = files.select(true, "scarab", "cd210").unwrap();
    assert_eq!(changed.external.pending, "n16");
    assert_eq!(changed.internal.pending, "scarab");
    assert_eq!(
        files.select(true, "k-model", "cd210").unwrap_err(),
        ModelError::Conflict
    );
    let both = files.select(false, "flip-flop", "n16").unwrap();
    assert_eq!(both.external.current.as_deref(), Some("md-v3"));
    assert_eq!(both.internal.current.as_deref(), Some("cd210"));
    assert!(both.internal_failed);
    assert_eq!(both.internal.pending, "scarab");
    assert_eq!(both.external.pending, "flip-flop");
    for (name, expected) in [
        ("boot-selection.json", boot),
        ("selection.json", json!({"selected":"flip-flop"})),
        ("internal-selection.json", json!({"selected":"scarab"})),
    ] {
        let bytes = fs::read(fixture.models.join(name)).unwrap();
        assert_eq!(serde_json::from_slice::<Value>(&bytes).unwrap(), expected);
    }
    fs::write(
        fixture.root.join("proc/sys/kernel/random/boot_id"),
        "next-boot",
    )
    .unwrap();
    let stale = files.library().unwrap();
    assert_eq!(stale.external.current, None);
    assert_eq!(stale.internal.current, None);
    assert!(!stale.internal_failed);
    assert_eq!(stale.internal.pending, "scarab");
    assert_eq!(stale.external.pending, "flip-flop");
}

#[test]
fn inventory_requires_this_boot_and_monotonic_freshness_and_part_is_never_complete() {
    let fixture = Fixture::new();
    fs::create_dir(&fixture.models).unwrap();
    let catalog = fixture.metadata("catalog.json");
    let model = &catalog["n16"];
    let spec = fixture.metadata(model["jetson_spec"].as_str().unwrap());
    let sha = spec["sha256"].as_str().unwrap();
    let filename = model["egpu"]["filename"].as_str().unwrap();
    let (stem, ext) = filename.rsplit_once('.').unwrap();
    let digest = model["egpu"]["sha256"].as_str().unwrap();
    let name = format!("{stem}-{}.{ext}", &digest[..16]);
    let part = fixture.models.join(format!("{name}.part"));
    let size = model["egpu"]["size"].as_u64().unwrap();
    // Sparse test file, no download.
    fs::File::create(&part).unwrap().set_len(size).unwrap();
    let now = clock_gettime(ClockId::Monotonic).tv_sec as f64;
    for (boot, updated, fresh) in [
        ("test-boot", now, true),
        ("old-boot", now, false),
        ("test-boot", now + 60.0, false),
        ("test-boot", now - 30.0, false),
    ] {
        fixture.write(
            "jetson-library.json",
            json!({"boot":boot,"updated":updated,"models":{(sha):0}}),
        );
        let library = fixture.files.library().unwrap();
        let choice = library
            .external
            .options
            .iter()
            .find(|m| m.id == "n16")
            .unwrap();
        assert_eq!(library.jetson_fresh, fresh);
        assert_eq!(choice.jetson_bytes, fresh.then_some(0));
        assert!(choice.noo);
        assert!(!choice.downloaded);
        assert_eq!(choice.partial_bytes, size);
    }
    fs::rename(part, fixture.models.join(name)).unwrap();
    let library = fixture.files.library().unwrap();
    let choice = library
        .external
        .options
        .iter()
        .find(|m| m.id == "n16")
        .unwrap();
    assert!(choice.downloaded);
    assert_eq!(choice.partial_bytes, 0);
}

#[test]
fn native_lock_contention_and_unsafe_destinations_do_not_replace_a_preference() {
    let fixture = Fixture::new();
    fs::create_dir(&fixture.models).unwrap();
    let lock = fs::File::create(fixture.models.join(".library.lock")).unwrap();
    carrot_platform::lock_exclusive(&lock, std::time::Duration::ZERO).unwrap();
    let save = || fixture.files.select(false, "springbock", "n16");
    assert!(matches!(save(), Err(ModelError::Read(_))));
    let path = fixture.models.join("selection.json");
    assert!(!path.exists());
    drop(lock);
    let target = fixture.root.join("other");
    fs::write(&target, b"{}").unwrap();
    symlink(&target, &path).unwrap();
    assert_eq!(
        save().unwrap_err(),
        ModelError::Read(ReadError::InvalidPath)
    );
    assert!(path.is_symlink());
    assert_eq!(fs::read(target).unwrap(), b"{}");
}
