use super::*;
use std::{fs, os::unix::fs::MetadataExt};

const BOOT: &str = "proc/sys/kernel/random/boot_id";
const PAYLOAD: &str = "model-aaaaaaaaaaaaaaaa.pkl";

fn fixture(check: impl FnOnce(&ModelFiles, &Path, &str)) {
    let root = std::env::temp_dir().join(format!("egpu-{:016x}", getrandom::u64().unwrap()));
    let files = ModelFiles::new(&root, &root.join("models"), &root.join("catalog"));
    let sha = "a".repeat(64);
    let dir = files.models.join("precompiled").join(&sha);
    fs::create_dir_all(&dir).unwrap();
    fs::create_dir(&files.catalog).unwrap();
    fs::create_dir_all(root.join(BOOT).parent().unwrap()).unwrap();
    fs::write(root.join(BOOT), "one\n").unwrap();
    let model = json!({
        "model_id": "test", "sha256": sha, "filename": "model.pkl", "size": 3,
        "url": "https://example.org/model.pkl"
    });
    let mut other = model.clone();
    other["sha256"] = json!("b".repeat(64));
    let catalog = json!({
        (super::super::DEFAULT_EXTERNAL):{"name":"Payload","egpu":model,"jetson_spec":"test.json"},
        "variant":{"name":"Variant","egpu":model,"jetson_spec":"variant.json"},
        "other":{"name":"Other","egpu":other,"jetson_spec":"test.json"}
    });
    fs::write(files.catalog.join("catalog.json"), catalog.to_string()).unwrap();
    fs::write(
        files.models.join("boot-selection.json"),
        br#"{"boot":"one","selected":"other"}"#,
    )
    .unwrap();
    fs::write(
        files.models.join("state.json"),
        json!({"active":model}).to_string(),
    )
    .unwrap();
    fs::write(files.models.join(PAYLOAD), b"abc").unwrap();
    fs::write(
        dir.join("installed.json"),
        json!({"pickle":{"sha256":sha},"runtime":{"sha256":"c".repeat(64)}}).to_string(),
    )
    .unwrap();
    fs::write(dir.join("rejected"), &sha).unwrap();
    fs::write(dir.join("validated"), "keep").unwrap();
    let failure = json!({
        "pickle_sha256": sha, "rejected": true, "phase": "inference",
        "error": "/secret", "boot_id": "old"
    });
    fs::write(dir.join("last_failure.json"), failure.to_string()).unwrap();
    check(&files, &dir, &sha);
    fs::remove_dir_all(root).unwrap();
}

#[test]
fn report_keeps_matching_evidence_across_boot_and_delivery_changes() {
    fixture(|files, dir, sha| {
        let path = dir.join("last_failure.json");
        let failure = json!({
            "pickle_sha256": sha, "phase": "load", "error": "load failed",
            "boot_id": "old", "worker": {"stage": "load_model"}, "rejected": false
        });
        let mut saved = failure.clone();
        saved["unrelated"] = json!("not part of report");
        let original = saved.to_string() + "\n";
        fs::write(&path, &original).unwrap();
        fs::remove_file(dir.join("rejected")).unwrap();
        fs::write(files.root.join(BOOT), "two").unwrap();
        fs::write(
            files.models.join("status.json"),
            json!({"schema_version":1,"state":"downloading","sha256":"b".repeat(64)}).to_string(),
        )
        .unwrap();
        let restarted = ModelFiles::new(&files.root, &files.models, &files.catalog);
        assert_eq!(
            restarted.egpu_report().unwrap(),
            json!({"model_id":"test","sha256":sha,"failure":failure})
        );
        assert_eq!(fs::read_to_string(path).unwrap(), original);
        assert!(!dir.join(REQUEST).exists() && !files.models.join(".library.lock").exists());
    });
}

#[test]
fn report_rejects_stale_incomplete_or_unbounded_evidence() {
    fixture(|files, dir, sha| {
        let path = dir.join("last_failure.json");
        for failure in [
            json!({"pickle_sha256":"b".repeat(64),"error":"old"}),
            json!({"pickle_sha256":sha,"error":false}),
        ] {
            fs::write(&path, failure.to_string()).unwrap();
            assert_eq!(files.egpu_report(), Err(ReadError::MissingFile));
        }
        fs::write(&path, vec![b' '; 32769]).unwrap();
        assert_eq!(files.egpu_report(), Err(ReadError::TooLarge));
        let good = json!({"pickle_sha256":sha,"error":"failed"});
        fs::write(&path, good.to_string()).unwrap();
        let stale = json!({"pickle":{"sha256":sha},"model_sha256":"b".repeat(64)});
        fs::write(dir.join("installed.json"), stale.to_string()).unwrap();
        assert_eq!(files.egpu_report(), Err(ReadError::MissingFile));
        fs::write(
            dir.join("installed.json"),
            json!({"pickle":{"sha256":sha}}).to_string(),
        )
        .unwrap();
        fs::remove_file(files.models.join(PAYLOAD)).unwrap();
        assert_eq!(files.egpu_report(), Err(ReadError::MissingFile));
    });
}

#[test]
fn retry_targets_the_pending_payload_even_when_the_selection_changes() {
    fixture(|files, dir, _| {
        let key = files.egpu().unwrap().retry_key.unwrap();
        let path = files.models.join("selection.json");
        fs::write(&path, br#"{"selected":"other"}"#).unwrap();
        assert_eq!(files.request_retry(&key), Err(ModelError::Conflict));
        assert!(!dir.join(REQUEST).exists());
        fs::write(path, br#"{"selected":"variant"}"#).unwrap();
        files.request_retry(&key).unwrap();
        assert!(files.egpu().unwrap().retry_pending);
        let path = files.models.join("state.json");
        let mut state: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        state["previous"] = json!({"filename":"missing"});
        fs::write(path, state.to_string()).unwrap();
        assert!(files.egpu().unwrap().retry_key.is_none());
    });
}

#[test]
fn delivery_does_not_borrow_previous_diagnostics_or_promote_a_partial() {
    fixture(|files, dir, sha| {
        let key = files.egpu().unwrap().retry_key.unwrap();
        let path = files.models.join("status.json");
        let mut delivery = json!({
            "schema_version": 1, "sha256": "b".repeat(64), "state": "downloading",
            "downloaded_bytes": 2, "total_bytes": 3
        });
        fs::write(&path, delivery.to_string()).unwrap();
        let status = files.egpu().unwrap();
        assert_eq!(status.model.as_deref(), Some("Other"));
        assert_eq!(status.downloaded_bytes, Some(2));
        assert!(!status.blocked && status.failure_phase.is_none());
        assert_eq!(files.request_retry(&key), Err(ModelError::Conflict));
        delivery["sha256"] = json!(sha);
        fs::write(&path, delivery.to_string()).unwrap();
        assert_eq!(files.request_retry(&key), Err(ModelError::Conflict));
        let partial = files.models.join(format!("{PAYLOAD}.part"));
        fs::rename(files.models.join(PAYLOAD), &partial).unwrap();
        delivery["state"] = json!("waiting_for_network");
        fs::write(&path, delivery.to_string()).unwrap();
        let waiting = files.egpu().unwrap();
        assert_eq!(waiting.phase.as_deref(), Some("waiting_for_network"));
        assert_eq!(waiting.downloaded_bytes, Some(2));
        // A fresh host only reads the existing downloader's resumed progress.
        let resumed = ModelFiles::new(&files.root, &files.models, &files.catalog);
        delivery["state"] = json!("downloading");
        delivery["downloaded_bytes"] = json!(3);
        fs::write(&path, delivery.to_string()).unwrap();
        assert_eq!(resumed.egpu().unwrap().downloaded_bytes, Some(3));
        delivery["state"] = json!("installed");
        fs::write(path, delivery.to_string()).unwrap();
        let status = files.egpu().unwrap();
        assert!(status.phase.is_none() && status.retry_key.is_none());
        assert_eq!(fs::read(partial).unwrap(), b"abc");
        assert!(!dir.join(REQUEST).exists());
    });
}

#[test]
fn retry_binds_raw_failure_and_boot_and_keeps_the_pending_request() {
    fixture(|files, dir, sha| {
        let first = files.egpu().unwrap();
        assert_eq!(first.model.as_deref(), Some("Payload"));
        assert_eq!(first.failure_phase.as_deref(), Some("inference"));
        assert!(!format!("{first:?}").contains("/secret"));
        let key = first.retry_key.unwrap();
        let path = dir.join("last_failure.json");
        let raw = fs::read_to_string(&path).unwrap() + "\n";
        fs::write(&path, &raw).unwrap();
        assert_eq!(files.request_retry(&key), Err(ModelError::Conflict));
        let key = files.egpu().unwrap().retry_key.unwrap();
        fs::write(files.root.join(BOOT), "two").unwrap();
        assert_eq!(files.request_retry(&key), Err(ModelError::Conflict));
        let request = dir.join(REQUEST);
        assert!(!request.exists());
        let key = files.egpu().unwrap().retry_key.unwrap();
        files.request_retry(&key).unwrap();
        let before = fs::metadata(&request).unwrap().ino();
        files.request_retry(&key).unwrap();
        fs::write(files.root.join(BOOT), "three").unwrap();
        assert!(files.egpu().unwrap().retry_pending);
        assert_eq!(files.request_retry(&key), Err(ModelError::Conflict));
        assert_eq!(before, fs::metadata(&request).unwrap().ino());
        let saved: Value = serde_json::from_slice(&fs::read(request).unwrap()).unwrap();
        assert_eq!(
            saved,
            json!({"boot_id":"two","binding":{
                "pickle_sha256":sha,"runtime_sha256":"c".repeat(64),
                "failure_sha256":format!("{:x}", Sha256::digest(raw.as_bytes()))
            }})
        );
        assert_eq!(fs::read_to_string(dir.join("rejected")).unwrap(), sha);
        assert_eq!(fs::read_to_string(dir.join("validated")).unwrap(), "keep");
        let wrong = json!({
            "pickle_sha256": "b".repeat(64), "rejected": true,
            "phase": "load", "boot_id": "three"
        });
        fs::write(path, wrong.to_string()).unwrap();
        let unrelated = files.egpu().unwrap();
        assert!(unrelated.blocked && !unrelated.retry_pending);
        assert!(unrelated.retry_key.is_none() && unrelated.failure_phase.is_none());
    });
}

#[test]
fn status_explains_waiting_recovery_and_blocking() {
    fixture(|files, dir, sha| {
        let first = files.egpu().unwrap();
        assert_eq!(first.block, Some(Block::Verify));
        assert!(first.recovery.is_none() && first.runtime_error.is_none());

        let failure = dir.join("last_failure.json");
        let mut value: Value = serde_json::from_slice(&fs::read(&failure).unwrap()).unwrap();
        value["classification"] = json!("device_restart_required");
        value["boot_id"] = json!("one");
        value["error"] = json!("libusb_bulk_transfer: Operation timed out");
        fs::write(&failure, value.to_string()).unwrap();
        let status = files.egpu().unwrap();
        assert_eq!(status.block, Some(Block::Restart));
        assert_eq!(status.runtime_error, Some("usb"));
        fs::remove_file(&failure).unwrap();
        let status = files.egpu().unwrap();
        assert_eq!(status.block, Some(Block::Unknown));
        fs::remove_file(dir.join("rejected")).unwrap();
        assert!(files.egpu().unwrap().block.is_none());

        let path = files.models.join(STATUS);
        let mut delivery = json!({
            "schema_version":1, "state":"waiting_for_network", "sha256":sha, "error_code":"dns",
            "retry_in_seconds":30, "updated_at":wall_time() - 10.0, "detail":"/secret"
        });
        fs::write(&path, delivery.to_string()).unwrap();
        let status = files.egpu().unwrap();
        assert_eq!(status.error, Some("dns"));
        assert!((15..=20).contains(&status.retry_seconds.unwrap()));
        assert!(!format!("{status:?}").contains("/secret"));
        // A clock step must not invent a countdown.
        delivery["updated_at"] = json!(wall_time() + 500.0);
        delivery["error_code"] = json!("something new");
        fs::write(&path, delivery.to_string()).unwrap();
        let status = files.egpu().unwrap();
        assert!(status.error.is_none() && status.retry_seconds.is_none());
        fs::remove_file(&path).unwrap();

        let shm = files.root.join("dev/shm");
        fs::create_dir_all(&shm).unwrap();
        let report = shm.join("carrot-egpu-recovery.json");
        let mut record = json!({
            "state":"waiting", "reason":"", "attempts":1, "limit":3,
            "updated":monotonic(), "retry_in_seconds":20
        });
        fs::write(&report, record.to_string()).unwrap();
        let recovery = files.egpu().unwrap().recovery.unwrap();
        assert_eq!((recovery.state, recovery.reason), ("waiting", None));
        assert_eq!((recovery.attempts, recovery.limit), (Some(1), Some(3)));
        assert_eq!(recovery.retry_seconds, Some(20));
        record["state"] = json!("stopped");
        record["reason"] = json!("attempts_exhausted");
        fs::write(&report, record.to_string()).unwrap();
        let recovery = files.egpu().unwrap().recovery.unwrap();
        assert_eq!(recovery.reason, Some("attempts_exhausted"));
        record["updated"] = json!(monotonic() - 3.5);
        fs::write(&report, record.to_string()).unwrap();
        assert!(files.egpu().unwrap().recovery.is_none());
    });
}

#[test]
fn retry_rechecks_recovery_and_installed_runtime() {
    fixture(|files, dir, sha| {
        let key = files.egpu().unwrap().retry_key.unwrap();
        let shm = files.root.join("dev/shm");
        fs::create_dir_all(&shm).unwrap();
        let recovery = shm.join("carrot-egpu-recovery.json");
        let mut record = json!({"state": "recovering", "updated": monotonic()});
        fs::write(&recovery, record.to_string()).unwrap();
        assert_eq!(files.request_retry(&key), Err(ModelError::Conflict));
        record["updated"] = json!(monotonic() - 4.0);
        fs::write(recovery, record.to_string()).unwrap();
        assert_eq!(files.egpu().unwrap().retry_key.as_ref(), Some(&key));
        let changed = json!({"pickle": {"sha256": sha}, "runtime": {"sha256":"d".repeat(64)}});
        fs::write(dir.join("installed.json"), changed.to_string()).unwrap();
        assert_eq!(files.request_retry(&key), Err(ModelError::Conflict));
        assert!(!dir.join(REQUEST).exists());
    });
}

#[test]
fn compile_handoff_binds_selection_boot_and_delivery_and_preserves_start() {
    fixture(|files, dir, sha| {
        let status = files.models.join(STATUS);
        assert_eq!(files.compile_revision(), Err(ModelError::Conflict));
        fs::remove_file(dir.join("rejected")).unwrap();
        let first = files.compile_revision().unwrap();
        assert!(!status.exists() && !files.models.join(".library.lock").exists());
        let selection = files.models.join("selection.json");
        fs::write(&selection, br#"{"selected":"other"}"#).unwrap();
        assert_eq!(files.prepare_compile(&first), Err(ModelError::Conflict));
        fs::remove_file(selection).unwrap();
        fs::write(files.root.join(BOOT), "two").unwrap();
        assert_eq!(files.prepare_compile(&first), Err(ModelError::Conflict));
        assert!(!status.exists());
        let original = files.compile_revision().unwrap();
        let new_file = files.models.join("replacement");
        fs::copy(files.models.join(PAYLOAD), &new_file).unwrap();
        fs::rename(new_file, files.models.join(PAYLOAD)).unwrap();
        assert_eq!(files.prepare_compile(&original), Err(ModelError::Conflict));
        let current = files.compile_revision().unwrap();
        let waiting = json!({
            "schema_version":1, "state":"waiting_for_ignition", "sha256":sha, "started_at":12.5,
            "detail":"previous", "retry_count":1
        });
        fs::write(&status, waiting.to_string()).unwrap();
        assert_eq!(files.prepare_compile(&current), Err(ModelError::Conflict));
        assert_eq!(fs::read_to_string(&status).unwrap(), waiting.to_string());
        let revision = files.compile_revision().unwrap();
        files.prepare_compile(&revision).unwrap();
        let saved: Value = serde_json::from_slice(&fs::read(&status).unwrap()).unwrap();
        assert!(saved["updated_at"].as_f64().unwrap() > 12.5);
        assert_eq!(
            saved,
            json!({
                "schema_version":1, "state":"waiting_for_ignition", "sha256":sha, "model_id":"test",
                "started_at":12.5, "updated_at":saved["updated_at"], "downloaded_bytes":3, "total_bytes":3,
                "detail":"restart requested; compilation will begin during boot"
            })
        );
        assert_eq!(files.prepare_compile(&revision), Err(ModelError::Conflict));
        assert_eq!(fs::read_to_string(dir.join("validated")).unwrap(), "keep");
        assert!(!dir.join(REQUEST).exists());
    });
}

#[test]
fn compile_refuses_busy_rejected_recovering_or_incomplete_models() {
    fixture(|files, dir, sha| {
        fs::remove_file(dir.join("rejected")).unwrap();
        let status = files.models.join(STATUS);
        let mut record = json!({"schema_version":1, "sha256":sha, "state":"ready"});
        for phase in BUSY {
            record["state"] = json!(phase);
            fs::write(&status, record.to_string()).unwrap();
            assert_eq!(files.compile_revision(), Err(ModelError::Conflict));
        }
        record["state"] = json!("error");
        record["error_code"] = json!("rejected");
        fs::write(&status, record.to_string()).unwrap();
        assert_eq!(files.compile_revision(), Err(ModelError::Conflict));
        record["error_code"] = json!("install");
        record["sha256"] = json!("b".repeat(64));
        fs::write(&status, record.to_string()).unwrap();
        assert_eq!(files.compile_revision(), Err(ModelError::Conflict));
        record["sha256"] = json!(sha);
        fs::write(&status, record.to_string()).unwrap();
        let revision = files.compile_revision().unwrap();
        let shm = files.root.join("dev/shm");
        fs::create_dir_all(&shm).unwrap();
        let recovery = shm.join("carrot-egpu-recovery.json");
        for state in ["ready", "stopped"] {
            fs::write(
                &recovery,
                json!({"state":state, "updated":monotonic()}).to_string(),
            )
            .unwrap();
            assert_eq!(files.prepare_compile(&revision), Err(ModelError::Conflict));
        }
        fs::remove_file(recovery).unwrap();
        fs::write(dir.join("rejected"), b"").unwrap();
        assert_eq!(files.prepare_compile(&revision), Err(ModelError::Conflict));
        fs::remove_file(dir.join("rejected")).unwrap();
        fs::write(files.models.join(PAYLOAD), b"ab").unwrap();
        assert_eq!(files.prepare_compile(&revision), Err(ModelError::Conflict));
        assert_eq!(fs::read_to_string(status).unwrap(), record.to_string());
    });
}

#[test]
fn compile_checks_runtime_files_even_when_delivery_claims_success() {
    fixture(|files, dir, sha| {
        fs::remove_file(dir.join("rejected")).unwrap();
        let status = files.models.join(STATUS);
        let mut record = json!({"schema_version":1, "sha256":sha, "state":"compiled"});
        fs::write(&status, record.to_string()).unwrap();
        let revision = files.compile_revision().unwrap();
        let runtime = "runtime-cccccccccccccccc";
        let info = json!({
            "model_sha256":sha, "format":"comma-generic-onnx", "pickle":{"sha256":sha,"size":3},
            "runtime":{"sha256":"c".repeat(64)}, "runtime_directory":runtime
        });
        fs::write(dir.join("installed.json"), info.to_string()).unwrap();
        fs::write(dir.join("model.pkl"), b"abc").unwrap();
        let runtime = dir.join(runtime);
        fs::create_dir_all(runtime.join("tinygrad")).unwrap();
        fs::write(runtime.join("tinygrad/__init__.py"), b"").unwrap();
        fs::create_dir_all(runtime.join("examples/openpilot")).unwrap();
        fs::write(runtime.join("examples/openpilot/compile_warp.py"), b"").unwrap();
        assert_eq!(files.prepare_compile(&revision), Err(ModelError::Conflict));
        record["state"] = json!("error");
        fs::write(&status, record.to_string()).unwrap();
        files
            .prepare_compile(&files.compile_revision().unwrap())
            .unwrap();
        assert_eq!(
            files.egpu().unwrap().phase.as_deref(),
            Some("waiting_for_ignition")
        );
    });
}

#[test]
fn compile_rechecks_legacy_local_artifacts_before_publish() {
    fixture(|files, dir, _| {
        fs::remove_file(dir.join("rejected")).unwrap();
        for path in [
            files.models.join("state.json"),
            files.catalog.join("catalog.json"),
        ] {
            let contents = fs::read_to_string(&path).unwrap();
            fs::write(path, contents.replace("model.pkl", "model.onnx")).unwrap();
        }
        fs::rename(
            files.models.join(PAYLOAD),
            files.models.join("model-aaaaaaaaaaaaaaaa.onnx"),
        )
        .unwrap();
        let revision = files.compile_revision().unwrap();
        let compiled = files
            .catalog
            .parent()
            .unwrap()
            .join("models/big_driving_aaaaaaaaaaaaaaaa_tinygrad.pkl.chunkmanifest");
        fs::write(compiled, b"1").unwrap();
        assert_eq!(files.prepare_compile(&revision), Err(ModelError::Conflict));
        assert!(!files.models.join(STATUS).exists());
    });
}
