#![cfg(unix)]

use carrot_platform::transfer::{Transfer, TransferError};
use carrot_platform::{
    BRIGHTNESS_KEY, Destination, Params, ReadError, UploadKey, VehicleContext, WebSettings,
    WriteError,
};
use rustix::fs::{FlockOperation, flock};
use serde_json::{Map, Value, json};
use std::fs;
use std::io::ErrorKind;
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
fn file_transfer_checks_limits_identity_and_paths_before_publishing() {
    let root = TempRoot::new();
    let source = root.0.join("source");
    let bytes = vec![7; 150_000];
    fs::write(&source, &bytes).unwrap();
    symlink("source", root.0.join("link")).unwrap();
    let len = bytes.len() as u64;
    let open = || Transfer::open(&root.0, "source", len).unwrap();
    for name in ["link", "../source", "."] {
        assert!(matches!(
            Transfer::open(&root.0, name, len),
            Err(TransferError::Source(ReadError::InvalidPath))
        ));
    }
    assert!(matches!(
        Transfer::open(&root.0, "source", len - 1),
        Err(TransferError::TooLarge)
    ));
    assert_eq!(
        open().save_new(&root.0, "../copy", |_| true),
        Err(TransferError::Io(ErrorKind::InvalidInput))
    );

    let mut replaced = false;
    let result = open().save_new(&root.0, "copy", |p| {
        if !replaced && p.copied > 0 && p.copied < p.total {
            fs::rename(&source, root.0.join("old")).unwrap();
            fs::write(&source, &bytes).unwrap();
            replaced = true;
        }
        true
    });
    assert!(replaced);
    assert_eq!(result, Err(TransferError::Changed));
    assert_eq!(fs::read_dir(&root.0).unwrap().count(), 3);
    assert!(!root.0.join("copy").exists());

    // An in-place write can keep the original inode and byte length.
    let snapshot = open();
    let file = fs::File::options().write(true).open(&source).unwrap();
    file.set_modified(std::time::SystemTime::UNIX_EPOCH)
        .unwrap();
    assert_eq!(
        snapshot.save_new(&root.0, "copy", |_| true),
        Err(TransferError::Changed)
    );

    let mut progress = Vec::new();
    open()
        .save_new(&root.0, "copy", |p| {
            assert_eq!(p.total, len);
            progress.push(p.copied);
            true
        })
        .unwrap();
    assert!(progress.is_sorted());
    assert_eq!(progress.last(), Some(&len));
    assert_eq!(fs::read(root.0.join("copy")).unwrap(), bytes);
    assert_eq!(fs::read(root.0.join("old")).unwrap(), bytes);
}

#[test]
fn incomplete_or_cancelled_bodies_leave_no_temporary_files_or_overwrites() {
    let root = TempRoot::new();
    let destination = root.0.join("backup");
    fs::write(&destination, b"original").unwrap();
    let body = |len| Transfer::incoming(&b"test"[..], len, 5);
    assert!(matches!(body(6), Err(TransferError::TooLarge)));
    for len in [0, 3, 5] {
        assert_eq!(
            body(len).unwrap().save_new(&root.0, "backup", |_| true),
            Err(TransferError::LengthMismatch)
        );
    }
    assert_eq!(
        body(4).unwrap().save_new(&root.0, "backup", |_| true),
        Err(TransferError::Io(ErrorKind::AlreadyExists))
    );
    assert_eq!(
        body(4)
            .unwrap()
            .save_new(&root.0, "new", |p| p.copied < p.total),
        Err(TransferError::Cancelled)
    );
    assert_eq!(fs::read(destination).unwrap(), b"original");
    assert_eq!(fs::read_dir(&root.0).unwrap().count(), 1);
}

#[test]
fn navi_reads_cluster_mode_and_publishes_transient_requests() {
    let root = TempRoot::new();
    let values = root.0.join(".tmp_ABC123");
    fs::create_dir(&values).unwrap();
    symlink(&values, root.0.join("d")).unwrap();
    let params = Params::open(&root.0, "d").unwrap();
    let cluster = values.join("ClusterHud");
    assert!(params.navi_stream_allowed());
    assert!(!cluster.exists());
    for (raw, allowed) in [("1", false), ("0", true), ("2", true), ("bad", false)] {
        fs::write(&cluster, raw).unwrap();
        assert_eq!(params.navi_stream_allowed(), allowed);
    }
    fs::remove_file(&cluster).unwrap();
    symlink("missing", &cluster).unwrap();
    assert!(!params.navi_stream_allowed());

    let bootstrap = values.join("CarrotNaviWebBootstrapRequest");
    params.request_navi_bootstrap().unwrap();
    let first = fs::read_to_string(&bootstrap).unwrap();
    params.request_navi_bootstrap().unwrap();
    let second = fs::read_to_string(&bootstrap).unwrap();
    assert!(!first.is_empty() && !second.is_empty());
    assert_ne!(first, second);
    for active in [false, true, false] {
        params.set_navi_hud_profile(active).unwrap();
        assert_eq!(
            params.setting_int("CarrotNaviHudMapProfile"),
            Ok(i64::from(active))
        );
    }
    assert!(root.0.join(".lock").is_file());
    assert_eq!(fs::read_dir(&values).unwrap().count(), 3);
}

fn destination_root() -> (TempRoot, Params) {
    let root = TempRoot::new();
    fs::create_dir(root.0.join("d")).unwrap();
    let params = Params::open(&root.0, "d").unwrap();
    (root, params)
}

#[test]
fn destination_is_session_only_and_conflicts_cover_the_entire_route() {
    let (disk, params) = destination_root();
    let (ram, memory) = destination_root();
    let persistent = disk.0.join("d/NavDestination");
    let waypoints = disk.0.join("d/NavDestinationWaypoints");
    let temporary = ram.0.join("d/NavDestinationTemporary");
    let read = || params.destination(&memory).unwrap();
    let initial = read();
    assert!(initial.destination.is_none() && !initial.has_waypoints);
    assert!(!disk.0.join(".lock").exists() && !ram.0.join(".lock").exists());

    fs::write(&persistent, r#"{"latitude":"37.5","longitude":127}"#).unwrap();
    fs::write(&temporary, "").unwrap();
    let fallback = read();
    assert_eq!(
        fallback.destination.unwrap().place_name,
        "37.50000, 127.00000"
    );
    for name in ["null", "17", r#""   ""#] {
        fs::write(
            &temporary,
            format!(r#"{{"latitude":34,"longitude":121,"place_name":{name}}}"#),
        )
        .unwrap();
        assert_eq!(
            read().destination.unwrap().place_name,
            "34.00000, 121.00000"
        );
    }
    fs::write(
        &temporary,
        r#"{"latitude":34,"longitude":121,"place_name":"기존"}"#,
    )
    .unwrap();
    let old = read();
    assert_ne!(old.revision, fallback.revision);
    assert_eq!(old.destination.as_ref().unwrap().place_name, "기존");
    fs::write(&waypoints, "[[127,37]]").unwrap();
    let route = read();
    assert_ne!(route.revision, old.revision);
    assert!(route.has_waypoints);
    // Even a same-byte native replacement of the shadowed key is a new revision.
    let stage = disk.0.join("native");
    fs::copy(&persistent, &stage).unwrap();
    fs::rename(stage, &persistent).unwrap();
    for stale in [fallback.revision, old.revision, route.revision] {
        assert_eq!(
            params.write_destination(&memory, &stale, None),
            Err(WriteError::Conflict)
        );
    }
    let new = Destination {
        latitude: -85.05112878,
        longitude: 180.0,
        place_name: "역".repeat(Destination::PLACE_NAME_LIMIT),
    };
    let saved = params
        .write_destination(&memory, &read().revision, Some(new.clone()))
        .unwrap();
    assert_eq!(saved, read());
    assert_eq!(saved.destination, Some(new));
    assert!(!saved.has_waypoints);
    assert!(fs::read(&persistent).unwrap().is_empty() && fs::read(&waypoints).unwrap().is_empty());
    assert!(!disk.0.join("d/NavDestinationTemporary").exists());
    assert_eq!(
        fs::metadata(&temporary).unwrap().permissions().mode() & 0o077,
        0
    );
    let cleared = params
        .write_destination(&memory, &saved.revision, None)
        .unwrap();
    assert!(cleared.destination.is_none() && !temporary.exists());
    assert_eq!(read(), cleared);
}

#[test]
fn malformed_temporary_destination_masks_fallback_but_can_be_cleared() {
    let (disk, params) = destination_root();
    let (ram, memory) = destination_root();
    let temporary = ram.0.join("d/NavDestinationTemporary");
    fs::write(
        disk.0.join("d/NavDestination"),
        r#"{"latitude":37,"longitude":127}"#,
    )
    .unwrap();
    for invalid in [
        "bad",
        "[]",
        r#"{"latitude":86,"longitude":0}"#,
        r#"{"latitude":"NaN","longitude":1}"#,
    ] {
        fs::write(&temporary, invalid).unwrap();
        let state = params.destination(&memory).unwrap();
        assert!(state.destination.is_none() && state.invalid_destination);
    }
    let revision = params.destination(&memory).unwrap().revision;
    for (latitude, longitude, name) in [
        (f64::NAN, 0.0, "x"),
        (0.0, f64::INFINITY, "x"),
        (85.1, 0.0, "x"),
        (0.0, -181.0, "x"),
        (0.0, 1.0, " "),
        (0.0, 1.0, "a\nb"),
        (0.0, 1.0, "External Navi"),
        (0.0, 1.0, &"역".repeat(257)),
    ] {
        let invalid = Destination {
            latitude,
            longitude,
            place_name: name.into(),
        };
        assert_eq!(
            params.write_destination(&memory, &revision, Some(invalid)),
            Err(WriteError::Forbidden)
        );
    }
    let saved = params.write_destination(&memory, &revision, None).unwrap();
    assert!(saved.destination.is_none() && !temporary.exists());
}

#[test]
fn unsafe_destination_storage_and_late_publish_failure_preserve_existing_values() {
    let (disk, params) = destination_root();
    let (ram, memory) = destination_root();
    let persistent = disk.0.join("d/NavDestination");
    let waypoints = disk.0.join("d/NavDestinationWaypoints");
    let temporary = ram.0.join("d/NavDestinationTemporary");
    let raw = r#"{"latitude":37,"longitude":127}"#;
    fs::write(&persistent, raw).unwrap();
    let revision = params.destination(&memory).unwrap().revision;
    symlink(&persistent, &temporary).unwrap();
    assert_eq!(params.destination(&memory), Err(ReadError::InvalidPath));
    assert_eq!(
        params.write_destination(&memory, &revision, None),
        Err(WriteError::Unavailable)
    );
    assert!(temporary.is_symlink());
    fs::remove_file(&temporary).unwrap();
    fs::write(&waypoints, vec![b'a'; 65537]).unwrap();
    assert_eq!(params.destination(&memory), Err(ReadError::TooLarge));
    fs::remove_file(&waypoints).unwrap();
    // Staging at the RAM root still works, but the final rename into the
    // now unlinked, pinned namespace must fail after both disk changes.
    fs::remove_dir(ram.0.join("d")).unwrap();
    let new = Destination {
        latitude: 35.0,
        longitude: 128.0,
        place_name: "역".into(),
    };
    assert_eq!(
        params.write_destination(&memory, &revision, Some(new)),
        Err(WriteError::Unavailable)
    );
    assert_eq!(fs::read_to_string(persistent).unwrap(), raw);
    assert!(!waypoints.exists());
    assert_eq!(fs::read_dir(&disk.0).unwrap().count(), 2); // .lock and d
    assert_eq!(fs::read_dir(&ram.0).unwrap().count(), 1); // .lock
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
fn brightness_replaces_the_native_file_and_versions_same_value_replacements() {
    let root = TempRoot::new();
    let values = root.0.join(".tmp_ABC123");
    fs::create_dir(&values).unwrap();
    symlink(&values, root.0.join("d")).unwrap();
    let file = values.join(BRIGHTNESS_KEY);
    fs::write(&file, "37").unwrap();
    let params = Params::open(&root.0, "d").unwrap();
    let previous = params.brightness().unwrap();
    assert_eq!(previous.value, 37);
    assert!(!root.0.join(".lock").exists());

    // A native writer has committed the same bytes since the client's read.
    let temp = root.0.join("native");
    fs::write(&temp, "37").unwrap();
    fs::rename(temp, &file).unwrap();
    let current = params.brightness().unwrap();
    assert_ne!(previous.version, current.version);
    let update = |version: &str| Params::update_brightness(&root.0, "d", version, 65);
    assert_eq!(update(&previous.version), Err(WriteError::Conflict));
    assert_eq!(params.brightness().unwrap(), current);

    let original = fs::File::open(&file).unwrap();
    let saved = update(&current.version).unwrap();
    assert_ne!(
        original.metadata().unwrap().ino(),
        file.metadata().unwrap().ino()
    );
    assert_eq!(file.metadata().unwrap().mode() & 0o077, 0);
    assert_eq!(fs::read_to_string(file).unwrap(), "65");
    assert_eq!(saved.value, 65);
    assert_eq!(params.brightness(), Ok(saved));
    assert_eq!(fs::read_dir(values).unwrap().count(), 1);
}

#[test]
fn brightness_respects_native_lock() {
    let root = TempRoot::new();
    let values = root.0.join("d");
    fs::create_dir(&values).unwrap();
    fs::write(values.join(BRIGHTNESS_KEY), "60").unwrap();
    let params = Params::open(&root.0, "d").unwrap();
    let before = params.brightness().unwrap();
    let lock = fs::File::create(root.0.join(".lock")).unwrap();
    flock(&lock, FlockOperation::LockExclusive).unwrap();
    assert_eq!(
        Params::update_brightness(&root.0, "d", &before.version, 80),
        Err(WriteError::Unavailable)
    );
    assert_eq!(params.brightness(), Ok(before));
}

#[test]
fn brightness_never_initializes_missing_or_replaces_invalid_or_linked_values() {
    let root = TempRoot::new();
    let values = root.0.join("d");
    fs::create_dir(&values).unwrap();
    let file = values.join(BRIGHTNESS_KEY);
    let update = |version: &str| Params::update_brightness(&root.0, "d", version, 65);
    assert_eq!(update("missing"), Err(WriteError::Unavailable));
    assert!(!file.exists());
    fs::write(&file, "101").unwrap();
    assert_eq!(update("invalid"), Err(WriteError::Unavailable));
    assert_eq!(fs::read_to_string(&file).unwrap(), "101");
    let other = root.0.join("other");
    fs::write(&other, "80").unwrap();
    fs::remove_file(&file).unwrap();
    symlink(&other, &file).unwrap();
    assert_eq!(update("linked"), Err(WriteError::Unavailable));
    assert!(file.is_symlink());
    fs::remove_file(&file).unwrap();
    fs::write(&file, "20").unwrap();
    let before = Params::open(&root.0, "d").unwrap().brightness().unwrap();
    fs::remove_file(root.0.join(".lock")).unwrap();
    symlink(&other, root.0.join(".lock")).unwrap();
    assert_eq!(update(&before.version), Err(WriteError::Unavailable));
    assert_eq!(fs::read_to_string(file).unwrap(), "20");
    assert_eq!(fs::read_to_string(other).unwrap(), "80");
}

#[test]
fn concurrent_brightness_updates_have_one_winner_per_version() {
    let root = TempRoot::new();
    fs::create_dir(root.0.join("d")).unwrap();
    fs::write(root.0.join("d").join(BRIGHTNESS_KEY), "60").unwrap();
    let params = Params::open(&root.0, "d").unwrap();
    let before = params.brightness().unwrap();
    let start = std::sync::Barrier::new(2);
    let update = |value| {
        start.wait();
        Params::update_brightness(&root.0, "d", &before.version, value)
    };
    let (winner, loser) = std::thread::scope(|scope| {
        let other = scope.spawn(|| update(0));
        let local = update(100);
        match (local, other.join().unwrap()) {
            (Ok(saved), Err(error)) | (Err(error), Ok(saved)) => (saved, error),
            results => panic!("expected one successful write, got {results:?}"),
        }
    });
    assert!(matches!(
        loser,
        WriteError::Conflict | WriteError::Unavailable
    ));
    assert!(matches!(winner.value, 0 | 100));
    assert_eq!(params.brightness(), Ok(winner));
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
fn reads_bounded_settings_with_no_path_traversal_or_implicit_defaults() {
    let root = TempRoot::new();
    let values = root.0.join("d");
    fs::create_dir(&values).unwrap();
    let params = Params::open(&root.0, "d").unwrap();
    let key = "StoppingAccel";
    let language = "SoundLanguageSetting";
    assert_eq!(params.setting_int(key), Err(ReadError::MissingKey));
    assert_eq!(params.setting_text(language), Err(ReadError::MissingKey));
    assert_eq!(fs::read_dir(&values).unwrap().count(), 0);
    fs::write(values.join(key), "-150").unwrap();
    fs::write(values.join(language), "main_ko").unwrap();
    assert_eq!(params.setting_int(key), Ok(-150));
    assert_eq!(params.setting_text(language).as_deref(), Ok("main_ko"));
    assert_eq!(params.setting_text(key), Err(ReadError::InvalidPath));
    for bad in [
        "",
        ".",
        "..",
        "../StoppingAccel",
        "/etc/passwd",
        "a/b",
        "a\\b",
        "a\0",
        "a-b",
    ] {
        assert_eq!(params.setting_int(bad), Err(ReadError::InvalidPath));
    }
    symlink(key, values.join("Linked")).unwrap();
    assert_eq!(params.setting_int("Linked"), Err(ReadError::InvalidPath));
    for bad in ["", "10.1", "4x", "9223372036854775808"] {
        fs::write(values.join(key), bad).unwrap();
        assert_eq!(params.setting_int(key), Err(ReadError::Malformed));
    }
    fs::write(values.join(language), [0xff]).unwrap();
    assert_eq!(params.setting_text(language), Err(ReadError::Malformed));
    fs::write(values.join(key), [b'0'; 33]).unwrap();
    fs::write(values.join(language), [b'a'; 65]).unwrap();
    assert_eq!(params.setting_int(key), Err(ReadError::TooLarge));
    assert_eq!(params.setting_text(language), Err(ReadError::TooLarge));
}

#[test]
fn damaged_or_missing_vehicle_data_only_allows_family_and_supported_gap_fallbacks() {
    let root = TempRoot::new();
    let values = root.0.join("d");
    fs::create_dir(&values).unwrap();
    let params = Params::open(&root.0, "d").unwrap();
    assert_eq!(
        params.vehicle_context(),
        VehicleContext {
            brand: String::new(),
            ray_pedal_control: false,
            max_gap_levels: 3,
        }
    );
    let cp = values.join("CarParamsPersistent");
    fs::write(&cp, b"broken").unwrap();
    let maximum = values.join("LongitudinalPersonalityMax");
    fs::write(&maximum, "4").unwrap();
    for name in [" kia_ray_ev ", "HYUNDAI IONIQ", "Genesis"] {
        fs::write(values.join("CarName"), name).unwrap();
        assert_eq!(
            params.vehicle_context(),
            VehicleContext {
                brand: "hyundai".into(),
                ray_pedal_control: false,
                max_gap_levels: 4,
            }
        );
    }
    fs::write(values.join("CarName"), "TOYOTA").unwrap();
    fs::write(cp, vec![0; 512 * 1024 + 1]).unwrap();
    for value in ["bad", "2", "3", "5"] {
        fs::write(&maximum, value).unwrap();
        let context = params.vehicle_context();
        assert_eq!(context.brand, "");
        assert_eq!(context.max_gap_levels, 3);
    }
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
    let values = root.0.join("d");
    fs::write(values.join(BRIGHTNESS_KEY), "60").unwrap();
    let before = params.brightness().unwrap();
    fs::set_permissions(&values, fs::Permissions::from_mode(0o500)).unwrap();
    let result = Params::update_brightness(&root.0, "d", &before.version, 80);
    fs::set_permissions(&values, fs::Permissions::from_mode(0o700)).unwrap();
    assert_eq!(result, Err(WriteError::Unavailable));
    assert_eq!(params.brightness(), Ok(before));
    assert_eq!(fs::read_dir(&root.0).unwrap().count(), 3); // d, state and .lock
    assert_eq!(
        WebSettings::read(&root.0).err(),
        Some(ReadError::PermissionDenied)
    );
    let patch = json!({"web_language":"ko"});
    assert_eq!(
        WebSettings::update(&root.0, patch.as_object().unwrap()).err(),
        Some(ReadError::PermissionDenied)
    );
    let state = root.0.join("state");
    let file = state.join("web_settings.json");
    fs::set_permissions(&file, fs::Permissions::from_mode(0o600)).unwrap();
    fs::write(&file, "{}").unwrap();
    fs::set_permissions(&state, fs::Permissions::from_mode(0o500)).unwrap();
    let result = WebSettings::update(&root.0, patch.as_object().unwrap());
    fs::set_permissions(&state, fs::Permissions::from_mode(0o700)).unwrap();
    assert_eq!(result.err(), Some(ReadError::PermissionDenied));
    assert_eq!(fs::read_to_string(file).unwrap(), "{}");
}

#[test]
fn fresh_preferences_are_read_only_until_the_first_patch() {
    let root = TempRoot::new();
    assert_eq!(
        WebSettings::read_preferences(&root.0.join("missing")),
        Err(ReadError::MissingFile)
    );
    let mut defaults = WebSettings::read_preferences(&root.0).unwrap();
    assert_eq!(
        Value::Object(defaults.clone()),
        json!({
            "web_language":"", "web_sound_enabled":false, "web_sound_volume":"1.00",
            "vision_display_mode":"normal", "replay_hud_visible":false, "replay_insights_tab":"events",
            "drive_hud_visible":true,
            "carrot_navi_horizontal_mode":"area_1", "carrot_navi_split_ratio":"0.70",
            "carrot_navi_horizontal_area_1":"vision", "carrot_navi_horizontal_area_2":"navigation",
            "carrot_navi_vertical_mode":"area_1", "carrot_navi_vertical_split_ratio":"0.50",
            "carrot_navi_vertical_area_1":"vision", "carrot_navi_vertical_area_2":"navigation",
            "support_permission_mode":"approve_each", "support_ttl_seconds":"1800",
            "support_command_timeout_seconds":"30"
        })
    );
    assert!(!root.0.join("state").exists());
    let patch = json!({
        "web_language":"ko", "web_sound_enabled":true, "web_sound_volume":"0.45",
        "vision_display_mode":"crop", "replay_hud_visible":true, "replay_insights_tab":"graphs",
        "support_permission_mode":"allow_all", "support_ttl_seconds":"3600"
    });
    let updated = WebSettings::update(&root.0, patch.as_object().unwrap()).unwrap();
    defaults.extend(patch.as_object().unwrap().clone());
    assert_eq!(updated.preferences().unwrap(), defaults);
    assert_eq!(WebSettings::read_preferences(&root.0).unwrap(), defaults);
    let file = root.0.join("state/web_settings.json");
    let saved: Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
    assert_eq!(saved["carrot_navi_horizontal_mode"], "area_1");
    assert_eq!(saved["carrot_navi_vertical_mode"], "area_1");
    assert_eq!(file.metadata().unwrap().mode() & 0o077, 0);
    assert_eq!(fs::read_dir(root.0.join("state")).unwrap().count(), 1);
}

#[test]
fn legacy_import_and_partial_update_keep_private_data_and_split_layout() {
    let root = TempRoot::new();
    let legacy = TempRoot::new();
    let source = legacy.0.join("web_settings.json");
    let file = root.0.join("state/web_settings.json");
    let raw = r#"{
        "web_language":"main_zh-CHS","toss_upload_url":" https://old.invalid/ ",
        "web_sound_enabled":"yes","web_sound_volume":0.5,"replay_hud_visible":1,
        "vision_display_mode":" FIT ","replay_insights_tab":"Advanced",
        "future":{"id":12345678901234567890123456,"fraction":0.000000000123456789123},
        "support_permission_mode":"approve_each"
    }"#;
    assert_eq!(WebSettings::import_legacy(&root.0, &legacy.0), Ok(false));
    fs::write(&source, raw).unwrap();
    assert_eq!(WebSettings::import_legacy(&root.0, &legacy.0), Ok(true));
    assert_eq!(fs::read_to_string(&file).unwrap(), raw);
    assert_eq!(
        Value::Object(WebSettings::read_preferences(&root.0).unwrap()),
        json!({
            "web_language":"zh", "web_sound_enabled":true, "web_sound_volume":"0.50",
            "vision_display_mode":"fit", "replay_hud_visible":true, "replay_insights_tab":"advanced",
            "drive_hud_visible":true,
            "carrot_navi_horizontal_mode":"split", "carrot_navi_split_ratio":"0.70",
            "carrot_navi_horizontal_area_1":"vision", "carrot_navi_horizontal_area_2":"navigation",
            "carrot_navi_vertical_mode":"split", "carrot_navi_vertical_split_ratio":"0.50",
            "carrot_navi_vertical_area_1":"vision", "carrot_navi_vertical_area_2":"navigation",
            "support_permission_mode":"approve_each", "support_ttl_seconds":"1800",
            "support_command_timeout_seconds":"30"
        })
    );
    let patch = json!({"web_sound_enabled":false});
    let original = fs::File::open(&file).unwrap();
    let updated = WebSettings::update(&root.0, patch.as_object().unwrap()).unwrap();
    assert_ne!(
        original.metadata().unwrap().ino(),
        file.metadata().unwrap().ino()
    );
    assert_eq!(updated.upload_url().unwrap().key, UploadKey::TossUploadUrl);
    let saved = fs::read_to_string(&file).unwrap();
    assert!(
        saved.contains(r#"{"id":12345678901234567890123456,"fraction":0.000000000123456789123}"#)
    );
    let mut expected: Value = serde_json::from_str(raw).unwrap();
    expected["web_sound_enabled"] = false.into();
    assert_eq!(serde_json::from_str::<Value>(&saved).unwrap(), expected);
    assert_eq!(fs::read_to_string(&source).unwrap(), raw);
    assert_eq!(WebSettings::import_legacy(&root.0, &legacy.0), Ok(false));
    assert_eq!(fs::read_to_string(&file).unwrap(), saved);
}

#[test]
fn drive_layout_swaps_are_atomic_and_preserve_unrelated_raw_fields() {
    let root = TempRoot::new();
    let file = root.0.join("state/web_settings.json");
    fs::create_dir(root.0.join("state")).unwrap();
    fs::write(
        &file,
        r#"{"carrot_navi_vertical_split_ratio":"0.624","private":123.0000}"#,
    )
    .unwrap();
    let update = |patch: Value| WebSettings::update(&root.0, patch.as_object().unwrap());
    let swap = json!({
        "carrot_navi_horizontal_mode": "split",
        "carrot_navi_horizontal_area_1": "navigation",
        "carrot_navi_horizontal_area_2": "vision",
        "carrot_navi_split_ratio": "0.45",
        "drive_hud_visible": false
    });
    update(swap.clone()).unwrap();
    let saved = fs::read_to_string(&file).unwrap();
    assert!(saved.contains(r#""private":123.0000"#));
    assert!(saved.contains(r#""carrot_navi_vertical_split_ratio":"0.624""#));
    assert!(!saved.contains("carrot_navi_vertical_mode"));
    let current = WebSettings::read_preferences(&root.0).unwrap();
    for (key, value) in swap.as_object().unwrap() {
        assert_eq!(current.get(key), Some(value));
    }
    assert_eq!(current["carrot_navi_vertical_split_ratio"], "0.60");
    assert_eq!(current["carrot_navi_vertical_mode"], "split");
    assert_eq!(current["replay_hud_visible"], false);
    let collision = json!({"carrot_navi_horizontal_area_2":"navigation", "drive_hud_visible":true});
    assert_eq!(update(collision).err(), Some(ReadError::InvalidPatch));
    assert_eq!(fs::read_to_string(&file).unwrap(), saved);
    update(json!({"carrot_navi_horizontal_area_2":"drive_insights"})).unwrap();
    update(json!({"carrot_navi_horizontal_area_2":"vision"})).unwrap();
    assert_eq!(WebSettings::read_preferences(&root.0).unwrap(), current);
}

#[test]
fn invalid_or_private_patch_never_changes_storage() {
    let root = TempRoot::new();
    for patch in [
        json!({}),
        json!({"web_language":"main_ko"}),
        json!({"web_language":null}),
        json!({"web_sound_enabled":1}),
        json!({"web_sound_volume":0.5}),
        json!({"web_sound_volume":"0.5"}),
        json!({"web_sound_volume":"1.01"}),
        json!({"web_sound_volume":"-0.00"}),
        json!({"vision_display_mode":"other"}),
        json!({"replay_hud_visible":"true"}),
        json!({"replay_insights_tab":"secret"}),
        json!({"drive_hud_visible":"false"}),
        json!({"mini_hud_enabled":true}),
        json!({"carrot_navi_vertical_mode":"area_3"}),
        json!({"carrot_navi_horizontal_area_1":"mapbox"}),
        json!({"carrot_navi_vertical_area_1":"vision","carrot_navi_vertical_area_2":"vision"}),
        json!({"carrot_navi_split_ratio":"0.71"}),
        json!({"carrot_navi_split_ratio":"0.54"}),
        json!({"carrot_navi_vertical_split_ratio":0.5}),
        json!({"web_language":"en","web_upload_url":"https://new.invalid"}),
        json!({"toss_upload_url":"https://old.invalid"}),
        json!({"auto_update_git_pull":true}),
    ] {
        assert_eq!(
            WebSettings::update(&root.0, patch.as_object().unwrap()).err(),
            Some(ReadError::InvalidPatch)
        );
    }
    assert!(!root.0.join("state").exists());
}

#[test]
fn damaged_files_and_links_are_never_replaced_or_imported() {
    let root = TempRoot::new();
    let legacy = TempRoot::new();
    let source = legacy.0.join("web_settings.json");
    let state = root.0.join("state");
    let file = state.join("web_settings.json");
    let patch = Map::from_iter([("web_language".into(), "en".into())]);
    fs::create_dir(&state).unwrap();
    for raw in [
        "{",
        "[]",
        "{} false",
        r#"{"k":1,"k":2}"#,
        r#"{"web_sound_volume":null}"#,
    ] {
        fs::write(&source, raw).unwrap();
        assert_eq!(
            WebSettings::import_legacy(&root.0, &legacy.0),
            Err(ReadError::Malformed)
        );
        assert!(!file.exists());
        fs::write(&file, raw).unwrap();
        assert_eq!(
            WebSettings::update(&root.0, &patch).err(),
            Some(ReadError::Malformed)
        );
        assert_eq!(fs::read_to_string(&file).unwrap(), raw);
        fs::remove_file(&file).unwrap();
    }
    let full = format!(r#"{{"id":"{}"}}"#, "a".repeat(65527));
    fs::write(&file, &full).unwrap();
    assert_eq!(
        WebSettings::update(&root.0, &patch).err(),
        Some(ReadError::TooLarge)
    );
    assert_eq!(fs::read_to_string(&file).unwrap(), full);
    fs::remove_file(&file).unwrap();
    fs::write(&source, "{}").unwrap();
    symlink(&source, &file).unwrap();
    assert_eq!(
        WebSettings::update(&root.0, &patch).err(),
        Some(ReadError::InvalidPath)
    );
    assert_eq!(
        WebSettings::import_legacy(&root.0, &legacy.0),
        Err(ReadError::InvalidPath)
    );
    assert!(file.is_symlink());
    fs::remove_file(&file).unwrap();
    fs::remove_dir(&state).unwrap();
    symlink(&legacy.0, &state).unwrap();
    assert_eq!(
        WebSettings::update(&root.0, &patch).err(),
        Some(ReadError::InvalidPath)
    );
    assert_eq!(fs::read_to_string(&source).unwrap(), "{}");
}

#[test]
fn concurrent_updates_merge_disjoint_fields() {
    let root = TempRoot::new();
    let start = std::sync::Barrier::new(4);
    std::thread::scope(|scope| {
        for (key, expected, value) in [
            ("auto_update_git_pull", json!(false), json!(true)),
            ("auto_update_reboot", json!("off"), json!("park")),
        ] {
            let (start, root) = (&start, &root.0);
            scope.spawn(move || {
                start.wait();
                WebSettings::patch_update_policy(root, key, expected, value).unwrap();
            });
        }
        for patch in [
            json!({"web_language":"ko"}),
            json!({"replay_hud_visible":true}),
        ] {
            let (start, root) = (&start, &root.0);
            scope.spawn(move || {
                start.wait();
                WebSettings::update(root, patch.as_object().unwrap()).unwrap();
            });
        }
    });
    let saved = WebSettings::read_preferences(&root.0).unwrap();
    assert_eq!(saved["web_language"], "ko");
    assert_eq!(saved["replay_hud_visible"], true);
    let policy = WebSettings::read_update_policy(&root.0).unwrap();
    assert_eq!(policy["auto_update_git_pull"], true);
    assert_eq!(policy["auto_update_reboot"], "park");
}

#[test]
fn policy_compares_normalized_values_and_preserves_untouched_raw_fields() {
    let root = TempRoot::new();
    let file = root.0.join("state/web_settings.json");
    let reboot = |expected: &str, value: &str| {
        WebSettings::patch_update_policy(
            &root.0,
            "auto_update_reboot",
            json!(expected),
            json!(value),
        )
    };
    assert_eq!(reboot("park", "off").err(), Some(WriteError::Conflict));
    assert!(!file.exists());
    fs::create_dir(root.0.join("state")).unwrap();
    let legacy = r#"{"auto_update_git_pull":" YES ","auto_update_reboot":" PARK ","private":[ 1.300e+02, "a\u0062" ]}"#;
    fs::write(&file, legacy).unwrap();
    let saved = reboot("park", "disengaged")
        .unwrap()
        .update_policy()
        .unwrap();
    assert_eq!(saved["auto_update_git_pull"], true);
    assert_eq!(saved["auto_update_reboot"], "disengaged");
    let raw = fs::read_to_string(&file).unwrap();
    assert!(raw.contains(r#""auto_update_git_pull":" YES ""#));
    assert!(raw.contains(r#"[ 1.300e+02, "a\u0062" ]"#));
    assert_eq!(reboot("park", "off").err(), Some(WriteError::Conflict));
    assert_eq!(fs::read_to_string(file).unwrap(), raw);
}

#[test]
fn a_parked_position_stays_usable_but_an_old_fix_is_unknown_while_driving() {
    let (ram, memory) = destination_root();
    assert!(memory.last_position(false).is_none());
    let path = ram.0.join("d/LastGPSPosition");
    fs::write(
        &path,
        r#"{"latitude":37.5663,"longitude":126.9779,"bearing":12.5}"#,
    )
    .unwrap();
    let here = memory.last_position(true).unwrap();
    let station = Destination {
        latitude: 37.5547,
        longitude: 126.9707,
        place_name: "역".into(),
    };
    assert!((station.distance_m(&here) - 1437.0).abs() < 5.0);
    assert_eq!(here.distance_m(&here), 0.0);
    let old = std::time::SystemTime::now() - std::time::Duration::from_secs(120);
    fs::File::options()
        .write(true)
        .open(&path)
        .unwrap()
        .set_modified(old)
        .unwrap();
    assert!(memory.last_position(true).is_none());
    assert_eq!(memory.last_position(false), Some(here));
    for invalid in ["", "{}", r#"{"latitude":91,"longitude":0}"#] {
        fs::write(&path, invalid).unwrap();
        assert!(memory.last_position(false).is_none());
    }
}
