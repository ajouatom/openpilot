use super::*;
use crate::car_capnp::car_params;
use capnp::{message::Builder, serialize::write_message_to_words};
use std::{fs, os::unix::fs::symlink, path::PathBuf};

struct Trial(PathBuf);

impl Trial {
    fn new() -> Self {
        let root =
            std::env::temp_dir().join(format!("carrot-vehicle-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        fs::create_dir(root.join("d")).unwrap();
        Self(root)
    }

    fn file(&self, key: &str) -> PathBuf {
        self.0.join("d").join(key)
    }

    fn params(&self) -> Params {
        Params::open(&self.0, "d").unwrap()
    }

    fn save(&self, version: &str) -> Result<VehicleSelection, WriteError> {
        Params::select_vehicle(&self.0, "d", version, "Kia EV6 2022-24")
    }
}

impl Drop for Trial {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn first_selection_is_versioned_and_does_not_change_the_fingerprint() {
    let trial = Trial::new();
    let params = trial.params();
    let first = params.vehicle_selection().unwrap();
    assert_eq!(first.selected, None);
    assert_eq!(first.fingerprint, None);
    assert!(!trial.file(SELECTED).exists());
    assert!(!trial.0.join(".lock").exists());
    fs::write(trial.file("CarName"), "KIA_RAY_EV").unwrap();
    let guard = lock(&Directory::open(&trial.0).unwrap()).unwrap();
    assert_eq!(trial.save(&first.version), Err(WriteError::Unavailable));
    drop(guard);
    let saved = trial.save(&first.version).unwrap();
    assert_eq!(saved.selected.as_deref(), Some("Kia EV6 2022-24"));
    assert_eq!(saved.fingerprint.as_deref(), Some("KIA_RAY_EV"));
    assert_eq!(params.vehicle_selection(), Ok(saved));
    assert_eq!(trial.save(&first.version), Err(WriteError::Conflict));
}

#[test]
fn presence_and_same_value_replacements_invalidate_prior_versions() {
    let trial = Trial::new();
    let params = trial.params();
    let read = || params.vehicle_selection().unwrap();
    let missing = read().version;
    let file = trial.file(SELECTED);
    for placeholder in ["MOCK", "-"] {
        fs::write(&file, placeholder).unwrap();
        assert_eq!(read().selected, None);
        assert_eq!(trial.save(&missing), Err(WriteError::Conflict));
        let old = read().version;
        fs::write(trial.0.join("native"), placeholder).unwrap();
        fs::rename(trial.0.join("native"), &file).unwrap();
        assert_eq!(trial.save(&old), Err(WriteError::Conflict));
        let current = read().version;
        fs::remove_file(&file).unwrap();
        assert_eq!(trial.save(&current), Err(WriteError::Conflict));
        assert!(!file.exists());
    }
}

#[test]
fn malformed_or_linked_selection_is_never_replaced() {
    let trial = Trial::new();
    let params = trial.params();
    let version = params.vehicle_selection().unwrap().version;
    let file = trial.file(SELECTED);
    for bad in ["", "MOCK", "-", "Kia\nEV6", " Kia EV6", "KIA_EV6"] {
        assert_eq!(
            Params::select_vehicle(&trial.0, "d", &version, bad),
            Err(WriteError::Forbidden)
        );
    }
    assert!(!file.exists());
    for bytes in [b"".as_slice(), b"Kia\0EV6", b"\xff", &[b'a'; 257]] {
        fs::write(&file, bytes).unwrap();
        assert!(params.vehicle_selection().is_err());
        assert_eq!(trial.save(&version), Err(WriteError::Unavailable));
        assert_eq!(fs::read(&file).unwrap(), bytes);
    }
    fs::remove_file(&file).unwrap();
    symlink("absent", &file).unwrap();
    assert_eq!(trial.save(&version), Err(WriteError::Unavailable));
    assert!(file.is_symlink());
}

#[test]
fn car_name_supersedes_persistent_car_params_even_for_mock() {
    let trial = Trial::new();
    let mut message = Builder::new_default();
    let mut cp = message.init_root::<car_params::Builder>();
    cp.set_brand("kia");
    cp.set_car_fingerprint("KIA_EV6");
    fs::write(
        trial.file("CarParamsPersistent"),
        write_message_to_words(&message),
    )
    .unwrap();
    let fingerprint = || trial.params().vehicle_selection().unwrap().fingerprint;
    assert_eq!(fingerprint().as_deref(), Some("KIA_EV6"));
    fs::write(trial.file("CarName"), "KIA_RAY_EV").unwrap();
    assert_eq!(fingerprint().as_deref(), Some("KIA_RAY_EV"));
    fs::write(trial.file("CarName"), "MOCK").unwrap();
    assert_eq!(fingerprint(), None);
}

#[test]
fn native_lists_are_bounded_deduplicated_and_independent() {
    let trial = Trial::new();
    fs::write(trial.file("SupportedCars"), "Kia EV6\n-\nKia EV6\n").unwrap();
    fs::write(trial.file("SupportedCars_gm"), " GMC Yukon \r\n").unwrap();
    fs::write(trial.file("SupportedCars_other"), "Other   Model\nKia EV6").unwrap();
    fs::write(trial.file("SupportedCars_vw"), b"Bad \xff\nVW Golf").unwrap();
    fs::write(trial.file("SupportedCars_old.bak"), "Backup Only").unwrap();
    fs::write(trial.file("Unrelated"), "Other Secret").unwrap();
    fs::write(trial.file("SupportedCars_ford"), "Ford X\n".repeat(12000)).unwrap();
    symlink("Unrelated", trial.file("SupportedCars_toyota")).unwrap();
    symlink("Unrelated", trial.file("SupportedCars_extra")).unwrap();
    assert_eq!(
        trial.params().supported_cars(),
        ["GMC Yukon", "Kia EV6", "Other Model", "VW Golf"]
    );
}

#[test]
fn additional_vehicle_lists_cannot_displace_the_managers_lists() {
    let trial = Trial::new();
    for index in 0..=MAX_EXTRA_LISTS {
        let key = format!("SupportedCars_brand{index}");
        fs::write(trial.file(&key), format!("Brand {index}")).unwrap();
    }
    fs::write(trial.file("SupportedCars_tesla"), "Tesla Model X").unwrap();
    let names = trial.params().supported_cars();
    assert_eq!(names.len(), MAX_EXTRA_LISTS + 1);
    assert!(names.iter().any(|name| name == "Tesla Model X"));
}
