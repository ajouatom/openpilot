use super::*;
use std::{fs, path::PathBuf};

struct Trial(PathBuf);

impl Trial {
    fn new() -> Self {
        let root =
            std::env::temp_dir().join(format!("carrot-intro-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        fs::create_dir(root.join("d")).unwrap();
        Self(root)
    }
}

impl Drop for Trial {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn use_manager_defaults_until_an_explicit_setup_has_started() {
    let trial = Trial::new();
    let params = Params::open(&trial.0, "d").unwrap();
    let files = StateFiles::read_only(&trial.0).unwrap();
    let read = || state(&files, &params).unwrap();
    let defaults = read();
    // SteerActuatorDelay is displayed with a different catalog default.
    fs::write(trial.0.join("d/SteerActuatorDelay"), "0").unwrap();
    let initialized = read();
    assert!(initialized.should_show);
    assert_ne!(initialized.revision, defaults.revision);
    fs::write(trial.0.join("d/SteerActuatorDelay"), "30").unwrap();
    assert_eq!(read().reason, "setting_changed");
    assert!(!trial.0.join("state").exists());
    assert!(!trial.0.join(".lock").exists());

    let writer = StateFiles::open(&trial.0).unwrap();
    record(&writer, IN_PROGRESS, false).unwrap();
    fs::write(trial.0.join("d/CarSelected3"), "Kia EV6 2022-24").unwrap();
    let pending = read();
    assert!(pending.should_show && !pending.completed);
    assert_eq!(pending.completed_at, 0);
    fs::write(trial.0.join("d/CanfdHDA2"), "1").unwrap();
    assert_ne!(pending.revision, read().revision);
}

#[test]
fn reject_damaged_markers_and_retain_unknown_fields_verbatim() {
    let trial = Trial::new();
    let files = StateFiles::open(&trial.0).unwrap();
    for invalid in [
        r#"{"completed":true,"version":2}"#,
        r#"{"completed":false,"completed":true}"#,
        r#"{"completed":"false"}"#,
        r#"{"completed":false,"completedAt":-1}"#,
    ] {
        files.write(StateFile::Intro, invalid.as_bytes()).unwrap();
        assert_eq!(record(&files, "skipped", true), Err(Unavailable));
        assert_eq!(
            files.read(StateFile::Intro).unwrap().unwrap(),
            invalid.as_bytes()
        );
    }
    files
        .write(
            StateFile::Intro,
            br#"{"completed":false,"opaque":123456789012345678901234567890}"#,
        )
        .unwrap();
    record(&files, "skipped", true).unwrap();
    let (marker, fields) = load(&files).unwrap();
    assert!(marker.completed && marker.completed_at > 0);
    assert_eq!(marker.reason, "skipped");
    assert_eq!(fields["opaque"].get(), "123456789012345678901234567890");
}
