use super::*;
use crate::car_capnp::car_params;
use capnp::{message::Builder, serialize::write_message_to_words};
use std::{fs, path::PathBuf};

struct Trial(PathBuf);

impl Trial {
    fn new() -> Self {
        let root =
            std::env::temp_dir().join(format!("carrot-stock-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir(&root).unwrap();
        fs::create_dir(root.join("d")).unwrap();
        Self(root)
    }

    fn put(&self, name: &str, value: impl AsRef<[u8]>) {
        fs::write(self.0.join("d").join(name), value).unwrap();
    }

    fn get(&self, key: &str) -> StockControl {
        Params::open(&self.0, "d")
            .unwrap()
            .stock_controls()
            .into_iter()
            .find(|item| item.key == key)
            .unwrap()
    }

    fn save(
        &self,
        control: &StockControl,
        value: &str,
        confirmed: bool,
    ) -> Result<StockControl, WriteError> {
        Params::update_stock(
            &self.0,
            "d",
            control.key,
            control.version.as_deref().unwrap(),
            value,
            confirmed,
        )
    }
}

impl Drop for Trial {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn brief_native_contention_still_checks_the_observed_version() {
    let trial = Trial::new();
    trial.put("IsMetric", "1");
    let control = trial.get("IsMetric");
    let held = lock(&Directory::open(&trial.0).unwrap()).unwrap();
    let path = trial.0.join("d/IsMetric");
    let native = std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(25));
        fs::write(path, "0").unwrap();
        drop(held);
    });
    let outcome = trial.save(&control, "1", false);
    native.join().unwrap();
    assert!(matches!(outcome, Err(WriteError::Conflict)));
    assert_eq!(trial.get("IsMetric").value.as_deref(), Some("0"));
}

#[test]
fn only_supported_controls_and_native_values_are_accepted() {
    let trial = Trial::new();
    trial.put("IsMetric", "true");
    trial.put("LongitudinalPersonality", "4");
    trial.put("LanguageSetting", "unsupported");
    let controls = Params::open(&trial.0, "d").unwrap().stock_controls();
    assert_eq!(controls.len(), 15);
    assert!(
        controls
            .iter()
            .all(|c| c.value.is_none() && c.version.is_none() && !c.writable)
    );
    for key in [
        "GithubSshKeys",
        "ExperimentalModeConfirmed",
        "DoReboot",
        "../IsMetric",
    ] {
        assert_eq!(
            Params::update_stock(&trial.0, "d", key, "x", "1", true),
            Err(WriteError::Forbidden)
        );
    }
    trial.put("LanguageSetting", "main_ko");
    let language = trial.get("LanguageSetting");
    assert_eq!(language.value.as_deref(), Some("ko"));
    assert_eq!(
        trial.save(&language, "main_en", false),
        Err(WriteError::Forbidden)
    );
    trial.save(&language, "zh-CHT", false).unwrap();
    trial.put("LongitudinalPersonality", "1");
    let personality = trial.get("LongitudinalPersonality");
    assert_eq!(
        trial.save(&personality, "4", false),
        Err(WriteError::Forbidden)
    );
    trial.save(&personality, "3", false).unwrap();
}

#[test]
fn native_lock_cas_and_per_key_locks_protect_writes() {
    let trial = Trial::new();
    trial.put("IsMetric", "0");
    let metric = trial.get("IsMetric");
    let guard = lock(&Directory::open(&trial.0).unwrap()).unwrap();
    assert_eq!(
        trial.save(&metric, "1", false),
        Err(WriteError::Unavailable)
    );
    drop(guard);
    assert_eq!(trial.get("IsMetric"), metric);
    let saved = trial.save(&metric, "1", false).unwrap();
    assert_eq!(trial.get("IsMetric"), saved);
    assert_eq!(trial.save(&metric, "0", false), Err(WriteError::Conflict));
    trial.put("RecordFront", "0");
    let front = trial.get("RecordFront");
    assert!(front.writable);
    for flag in ["1", "bad"] {
        trial.put("RecordFrontLock", flag);
        assert_eq!(trial.save(&front, "1", false), Err(WriteError::Forbidden));
    }
    trial.put("RecordFrontLock", "0");
    trial.put("IsEngaged", "1");
    trial.save(&front, "1", false).unwrap();
}

#[test]
fn enabling_requires_confirmation_and_current_vehicle_evidence() {
    let trial = Trial::new();
    for key in [
        "AdbEnabled",
        "ExperimentalMode",
        "AlphaLongitudinalEnabled",
        "IsReleaseBranch",
        "JoystickDebugMode",
        "LongitudinalManeuverMode",
    ] {
        trial.put(key, "0");
    }
    let adb = trial.get("AdbEnabled");
    assert!(adb.writable);
    trial.put("IsOffroad", "0");
    trial.put("IsOnroad", "1");
    trial.put("IsEngaged", "1");
    assert_eq!(trial.save(&adb, "1", false), Err(WriteError::Forbidden));
    let enabled = trial.save(&adb, "1", true).unwrap();
    trial.save(&enabled, "0", false).unwrap();

    let mut message = Builder::new_default();
    message
        .init_root::<car_params::Builder>()
        .set_alpha_longitudinal_available(true);
    trial.put("CarParamsPersistent", write_message_to_words(&message));
    assert!(!trial.get("ExperimentalMode").writable);
    let alpha = trial.get("AlphaLongitudinalEnabled");
    assert_eq!(trial.save(&alpha, "1", false), Err(WriteError::Forbidden));
    trial.save(&alpha, "1", true).unwrap();
    let experimental = trial.get("ExperimentalMode");
    assert_eq!(
        trial.save(&experimental, "1", false),
        Err(WriteError::Forbidden)
    );
    trial.save(&experimental, "1", true).unwrap();
    assert!(!trial.0.join("d/ExperimentalModeConfirmed").exists());
    trial.put("ExperimentalMode", "0");
    trial.put("ExperimentalModeConfirmed", "1");
    trial
        .save(&trial.get("ExperimentalMode"), "1", false)
        .unwrap();

    assert!(!trial.get("JoystickDebugMode").writable);
    let maneuver = trial.get("LongitudinalManeuverMode");
    assert!(maneuver.writable);
    trial.put("JoystickDebugMode", "1");
    assert_eq!(trial.save(&maneuver, "1", true), Err(WriteError::Forbidden));
    trial.put("IsReleaseBranch", "1");
    assert!(!trial.get("AlphaLongitudinalEnabled").writable);
    trial.put("CarParamsPersistent", "bad");
    assert!(!trial.get("ExperimentalMode").writable);
}
