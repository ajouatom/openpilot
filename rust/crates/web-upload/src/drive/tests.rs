//! The scenarios of `server/tests/test_drive_upload.py`, run against the local fake Drive.
use super::{
    config_path,
    fixture::{Fixture, State},
    Drive,
};
use crate::{Error, LocalFiles, Observer, Progress};
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};

fn fake(configure: impl FnOnce(&mut State)) -> Fixture {
    let mut state = State::default();
    configure(&mut state);
    Fixture::new(state)
}
fn segment(root: &Path, name: &str) -> PathBuf {
    let folder = root.join(name);
    fs::create_dir(&folder).unwrap();
    fs::write(folder.join("rlog.zst"), b"0123456789").unwrap();
    fs::write(folder.join("qcamera.ts"), b"abcde").unwrap();
    folder
}
fn upload(
    drive: &Drive,
    folder: &Path,
    segment: &str,
    observer: &mut Observer<'_>,
) -> Result<bool, Error> {
    let names = ["rlog.zst".to_owned(), "qcamera.ts".to_owned()];
    let (route, _) = segment.rsplit_once("--").unwrap();
    drive.upload_folder(
        LocalFiles {
            folder,
            names: &names,
        },
        route,
        segment,
        observer,
    )
}

#[test]
fn upload_makes_route_folders_and_resumes_after_a_failed_chunk() {
    let fake = fake(|state| state.fail_puts = 1);
    let root = tempfile::tempdir().unwrap();
    let folder = segment(root.path(), "r1--0");
    let mut seen = BTreeMap::new();
    let mut progress = |event: Progress<'_>| {
        seen.insert(event.filename.to_owned(), event.sent);
        Ok(())
    };
    let mut observer = Observer {
        cancel: None,
        progress: Some(&mut progress),
    };
    assert!(upload(&fake.client(), &folder, "r1--0", &mut observer).unwrap());
    let segment = fake.path(&["openpilot", "r1", "r1--0"]).unwrap();
    assert_eq!(
        fake.contents(&segment),
        BTreeMap::from([
            ("qcamera.ts".to_owned(), b"abcde".to_vec()),
            ("rlog.zst".to_owned(), b"0123456789".to_vec()),
        ])
    );
    assert_eq!(
        seen,
        BTreeMap::from([("qcamera.ts".to_owned(), 5), ("rlog.zst".to_owned(), 10)])
    );
}

#[test]
fn same_name_and_size_is_skipped() {
    let fake = fake(|_| {});
    let root = tempfile::tempdir().unwrap();
    let folder = segment(root.path(), "r1--0");
    upload(&fake.client(), &folder, "r1--0", &mut Observer::default()).unwrap();
    let puts = fake.state().puts;
    upload(&fake.client(), &folder, "r1--0", &mut Observer::default()).unwrap();
    assert_eq!(fake.state().puts, puts);
    // different size: replaced in place
    fs::write(folder.join("rlog.zst"), b"changed!!!!!").unwrap();
    upload(&fake.client(), &folder, "r1--0", &mut Observer::default()).unwrap();
    let segment = fake.path(&["openpilot", "r1", "r1--0"]).unwrap();
    let files: Vec<Vec<u8>> = fake
        .state()
        .items
        .iter()
        .filter(|item| item.parent == segment && item.name == "rlog.zst")
        .map(|item| item.data.clone())
        .collect();
    assert_eq!(files, [b"changed!!!!!".to_vec()]);
}

#[test]
fn parallel_segments_share_one_route_folder() {
    let fake = fake(|_| {});
    let root = tempfile::tempdir().unwrap();
    let folders = [
        (segment(root.path(), "r1--0"), "r1--0"),
        (segment(root.path(), "r1--1"), "r1--1"),
    ];
    let drive = fake.client();
    std::thread::scope(|scope| {
        for (folder, name) in &folders {
            let drive = &drive;
            scope.spawn(move || upload(drive, folder, name, &mut Observer::default()).unwrap());
        }
    });
    let count = |name: &str| {
        let state = fake.state();
        let found = state
            .items
            .iter()
            .filter(|item| item.folder && item.name == name);
        found.count()
    };
    assert_eq!((count("r1"), count("openpilot")), (1, 1));
    assert!(fake.path(&["openpilot", "r1", "r1--1"]).is_some());
}

#[test]
fn bad_refresh_token_names_the_fix() {
    let fake = fake(|state| state.bad_refresh_token = true);
    let root = tempfile::tempdir().unwrap();
    let folder = segment(root.path(), "r1--0");
    let error = upload(&fake.client(), &folder, "r1--0", &mut Observer::default()).unwrap_err();
    assert_eq!(
        error.to_string(),
        "Google token refresh failed (400 invalid_grant); issue a new refresh token"
    );
}

#[test]
fn config_needs_all_three_values() {
    let root = tempfile::tempdir().unwrap();
    let path = root.path().join("google_drive.json");
    assert!(Drive::load(&path).is_none());
    fs::write(&path, r#"{"client_id": "c", "client_secret": "s"}"#).unwrap();
    assert!(Drive::load(&path).is_none());
    fs::write(
        &path,
        r#"{"client_id": "c", "client_secret": "s", "refresh_token": "r"}"#,
    )
    .unwrap();
    assert!(Drive::load(&path).is_some());
    // CARROT_GOOGLE_DRIVE_CONFIG moves the file; unset or blank keeps the default
    let default = Path::new("/data/carrot/google_drive.json");
    assert_eq!(config_path(None), default);
    assert_eq!(config_path(Some(" ")), default);
    assert_eq!(
        config_path(Some(" /tmp/drive.json\n")),
        Path::new("/tmp/drive.json")
    );
}

#[test]
fn expired_access_token_is_refreshed_once() {
    let fake = fake(|state| state.expired_tokens = 1);
    let root = tempfile::tempdir().unwrap();
    let folder = segment(root.path(), "r1--0");
    assert!(upload(&fake.client(), &folder, "r1--0", &mut Observer::default()).unwrap());
    assert_eq!(fake.state().token_requests, 2);
}

#[test]
fn expired_upload_session_is_restarted_once() {
    let root = tempfile::tempdir().unwrap();
    let folder = segment(root.path(), "r1--0");
    let once = fake(|state| state.expire_sessions = 1);
    assert!(upload(&once.client(), &folder, "r1--0", &mut Observer::default()).unwrap());
    let segment = once.path(&["openpilot", "r1", "r1--0"]).unwrap();
    assert_eq!(once.contents(&segment)["rlog.zst"], b"0123456789");

    let twice = fake(|state| state.expire_sessions = 2);
    let error = upload(&twice.client(), &folder, "r1--0", &mut Observer::default()).unwrap_err();
    assert_eq!(
        error.to_string(),
        "Drive upload session for rlog.zst kept expiring"
    );
}

#[test]
fn cancel_stops_before_the_next_chunk() {
    let fake = fake(|_| {});
    let root = tempfile::tempdir().unwrap();
    let folder = segment(root.path(), "r1--0");
    let mut cancel = || true;
    let mut observer = Observer {
        cancel: Some(&mut cancel),
        progress: None,
    };
    let error = upload(&fake.client(), &folder, "r1--0", &mut observer).unwrap_err();
    assert!(matches!(error, Error::Canceled));
    assert_eq!(fake.state().puts, 0);
}
