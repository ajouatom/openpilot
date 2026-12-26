use super::*;
use serde_json::{Value, json};
use std::{
    fs,
    os::unix::fs::{MetadataExt, symlink},
};

const PAYLOAD: &str = "old-aaaaaaaaaaaaaaaa.pkl";

fn fixture(check: impl FnOnce(&ModelFiles, &Params, &Path)) {
    let root = std::env::temp_dir().join(format!("retire-{:016x}", getrandom::u64().unwrap()));
    fs::create_dir(&root).unwrap();
    let files = ModelFiles::new(&root, &root.join("models"), &root.join("catalog"));
    let compiled = files.models.join("precompiled").join("a".repeat(64));
    let boot = root.join("proc/sys/kernel/random");
    for dir in [
        root.join("d"),
        root.join("tmp"),
        boot.clone(),
        files.catalog.clone(),
        compiled.join("runtime/src"),
    ] {
        fs::create_dir_all(dir).unwrap();
    }
    fs::write(boot.join("boot_id"), "current").unwrap();
    fs::write(root.join("d/IsOffroad"), "1").unwrap();
    fs::write(root.join("d/IsOnroad"), "0").unwrap();
    let params = Params::open(&root, "d").unwrap();
    let entry = |sha: &str, retired| {
        json!({
            "name":"model", "jetson_spec":"shared.json", "retired":retired,
            "egpu":{"filename":"old.pkl","size":1,"model_id":"model","sha256":sha.repeat(64)}
        })
    };
    fs::write(
        files.catalog.join("catalog.json"),
        json!({
            (DEFAULT_EXTERNAL):entry("b", false), "old":entry("a", true)
        })
        .to_string(),
    )
    .unwrap();
    for path in [
        files.models.join(PAYLOAD),
        files.models.join(format!("{PAYLOAD}.part")),
        files.models.join("old-bbbbbbbbbbbbbbbb.pkl"),
        compiled.join("runtime/src/sample.py"),
    ] {
        fs::write(path, "x").unwrap();
    }
    check(&files, &params, &compiled);
    fs::remove_dir_all(root).unwrap();
}

#[test]
fn exact_retirement_preserves_siblings_and_merges_the_queue_once() {
    fixture(|files, params, compiled| {
        let queue = files.models.join(QUEUE);
        fs::write(&queue, br#"{"models":["z","a"]}"#).unwrap();
        fs::hard_link(files.models.join(PAYLOAD), compiled.join("model.pkl")).unwrap();
        assert_eq!(files.reconcile_retired(params), Ok(1));
        assert!(!compiled.exists());
        assert!(!files.models.join(PAYLOAD).exists());
        assert!(!files.models.join(format!("{PAYLOAD}.part")).exists());
        assert_eq!(
            fs::read(files.models.join("old-bbbbbbbbbbbbbbbb.pkl")).unwrap(),
            b"x"
        );
        let saved: Value = serde_json::from_slice(&fs::read(&queue).unwrap()).unwrap();
        assert_eq!(saved, json!({"models":["a","old","z"]}));
        let original = fs::File::open(&queue).unwrap();
        assert_eq!(files.reconcile_retired(params), Ok(0));
        assert_eq!(
            fs::metadata(&queue).unwrap().ino(),
            original.metadata().unwrap().ino()
        );
    });
}

#[test]
fn both_offroad_flags_and_both_locks_are_required() {
    fixture(|files, params, _| {
        for (key, wrong, right) in [("IsOffroad", "0", "1"), ("IsOnroad", "1", "0")] {
            let path = files.root.join("d").join(key);
            fs::write(&path, wrong).unwrap();
            assert_eq!(files.reconcile_retired(params), Ok(0));
            fs::remove_file(&path).unwrap();
            assert_eq!(files.reconcile_retired(params), Ok(0));
            fs::write(path, right).unwrap();
        }
        assert!(!files.models.join(".library.lock").exists());
        for path in [
            files.models.join(".library.lock"),
            files.root.join("tmp/big_model_update.lock"),
        ] {
            let lock = File::create(path).unwrap();
            lock_exclusive(&lock, Duration::ZERO).unwrap();
            assert_eq!(files.reconcile_retired(params), Ok(0));
        }
        assert!(!files.models.join(QUEUE).exists());
        assert!(files.models.join(PAYLOAD).exists());
        assert_eq!(files.reconcile_retired(params), Ok(1));
    });
}

#[test]
fn selection_boot_and_installer_rollback_protect_retired_payloads() {
    fixture(|files, params, _| {
        for (name, value) in [
            (EXTERNAL_FILE, json!({"selected":"old"})),
            ("state.json", json!({"active":{"sha256":"a".repeat(64)}})),
            ("state.json", json!({"previous":{"sha256":"a".repeat(64)}})),
            (
                "boot-selection.json",
                json!({"selected":"old","boot":"current"}),
            ),
        ] {
            let path = files.models.join(name);
            fs::write(&path, value.to_string()).unwrap();
            assert_eq!(files.reconcile_retired(params), Ok(0));
            fs::remove_file(path).unwrap();
        }
        assert!(files.models.join(PAYLOAD).exists());
        assert!(!files.models.join(QUEUE).exists());
        fs::write(
            files.models.join("boot-selection.json"),
            br#"{"selected":"old","boot":"stale"}"#,
        )
        .unwrap();
        assert_eq!(files.reconcile_retired(params), Ok(1));
    });
}

#[test]
fn malformed_queue_nested_links_and_excessive_depth_fail_before_delete() {
    fixture(|files, params, compiled| {
        let queue = files.models.join(QUEUE);
        fs::write(&queue, b"{").unwrap();
        assert_eq!(files.reconcile_retired(params), Err(ReadError::Malformed));
        assert_eq!(fs::read(&queue).unwrap(), b"{");
        fs::remove_file(&queue).unwrap();
        let link = compiled.join("runtime/src/link");
        symlink(files.catalog.clone(), &link).unwrap();
        assert_eq!(files.reconcile_retired(params), Err(ReadError::InvalidPath));
        fs::remove_file(link).unwrap();
        fs::create_dir_all(compiled.join("x/".repeat(MAX_DEPTH))).unwrap();
        assert_eq!(files.reconcile_retired(params), Err(ReadError::TooLarge));
        assert!(files.models.join(PAYLOAD).exists());
        assert!(compiled.join("runtime/src/sample.py").exists());
        assert!(files.catalog.join("catalog.json").exists());
        assert!(!queue.exists());
    });
}
