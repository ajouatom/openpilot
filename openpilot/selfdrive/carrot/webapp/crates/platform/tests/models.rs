#![cfg(unix)]

use carrot_platform::{
    ReadError,
    models::{Kind, ModelError, ModelFiles},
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

fn repository() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(6)
        .unwrap()
        .into()
}

#[test]
fn choices_come_from_the_sources_that_the_drive_uses() {
    let library = Fixture::new().files.library().unwrap();
    let internal: Vec<_> = library.internal.options.iter().map(|m| &m.id).collect();
    // The index is the value of the setting, so the order is part of the contract.
    assert_eq!(
        internal,
        [
            "cd210", "cheddar", "popv2", "nd", "dtr6", "scarab", "k-model"
        ]
    );
    let source = repository().join("rust/crates/jetlink/src/jetson_pick.rs");
    let source = fs::read_to_string(source).unwrap();
    assert_eq!(library.jetson.options[0].id, "default");
    for choice in &library.jetson.options[1..] {
        assert!(source.contains(&format!("key: \"{}\"", choice.id)));
    }
}

#[test]
fn frozen_and_pending_choices_are_independent_and_retired_models_cannot_be_selected() {
    let mut fixture = Fixture::new();
    // The bundles decide which internal models can run.
    let repo = fixture.root.join("repo");
    let catalog = repo.join("openpilot/selfdrive/modeld/model_catalog");
    fs::create_dir_all(&catalog).unwrap();
    for file in fs::read_dir(&fixture.catalog).unwrap().flatten() {
        fs::copy(file.path(), catalog.join(file.file_name())).unwrap();
    }
    let scarab = repo.join("rust/bin/driving-models-scarab");
    fs::create_dir_all(&scarab).unwrap();
    fs::write(scarab.join("current.json"), "{}").unwrap();
    fixture.files = ModelFiles::new(&fixture.root, &fixture.models, &catalog);
    let params = fixture.root.join("data/params/d");
    fs::create_dir_all(&params).unwrap();
    fs::write(params.join("InternalDrivingModel"), "0").unwrap();

    let files = &fixture.files;
    let defaults = files.library().unwrap();
    assert!(!fixture.models.exists());
    assert_eq!(defaults.internal.current, None);
    assert_eq!(defaults.external.current, None);
    assert_eq!(defaults.internal.pending, "cd210");
    assert_eq!(defaults.external.pending, "n16");
    assert_eq!(defaults.jetson.pending, "default");
    assert!(
        defaults
            .internal
            .options
            .iter()
            .any(|m| m.id == "k-model" && m.noo && !m.downloaded)
    );
    assert!(!defaults.external.options.iter().any(|m| m.id == "md-v3"));

    fs::create_dir(&fixture.models).unwrap();
    let boot = json!({"boot":"test-boot", "selected":"md-v3"});
    fixture.write("boot-selection.json", boot.clone());
    fixture.write("selection.json", json!({"selected":"md-v3"}));
    fs::write(
        params.join("InternalDrivingModelStatus"),
        json!({"selected":"scarab","running":"cd210","error":"load: test"}).to_string(),
    )
    .unwrap();
    assert_eq!(
        files.select(Kind::External, "md-v3", "n16").unwrap_err(),
        ModelError::Invalid
    );
    // Not installed.
    assert_eq!(
        files
            .select(Kind::Internal, "k-model", "cd210")
            .unwrap_err(),
        ModelError::Invalid
    );
    let changed = files.select(Kind::Internal, "scarab", "cd210").unwrap();
    assert_eq!(changed.external.pending, "n16");
    assert_eq!(changed.internal.pending, "scarab");
    assert_eq!(
        fs::read_to_string(params.join("InternalDrivingModel")).unwrap(),
        "5"
    );
    assert_eq!(
        files.select(Kind::Internal, "cd210", "cd210").unwrap_err(),
        ModelError::Conflict
    );
    let jetson = files
        .select(Kind::Jetson, "ls2-nav-v2-a0", "default")
        .unwrap();
    assert_eq!(jetson.jetson.pending, "ls2-nav-v2-a0");
    assert_eq!(
        fs::read_to_string(fixture.root.join("data/jetlink/orin-model")).unwrap(),
        "ls2-nav-v2-a0"
    );
    assert_eq!(
        files
            .select(Kind::Jetson, "unknown", "ls2-nav-v2-a0")
            .unwrap_err(),
        ModelError::Invalid
    );
    let both = files.select(Kind::External, "flip-flop", "n16").unwrap();
    assert_eq!(both.external.current.as_deref(), Some("md-v3"));
    assert_eq!(both.internal.current.as_deref(), Some("cd210"));
    assert!(both.internal_failed);
    assert_eq!(both.internal.pending, "scarab");
    assert_eq!(both.external.pending, "flip-flop");
    for (name, expected) in [
        ("boot-selection.json", boot),
        ("selection.json", json!({"selected":"flip-flop"})),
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
    let save = || fixture.files.select(Kind::External, "flip-flop", "n16");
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
