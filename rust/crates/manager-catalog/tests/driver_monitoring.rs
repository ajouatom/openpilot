//! `system/manager/test/test_manager.py` of joongyu01/carrot-wip-dev
//! (2c1a2dace): `test_driver_monitoring_setting_stops_model_and_session_disable_keeps_it`.
use openpilot_manager_catalog::{catalog, Error, GpsPaths, ImportConfig, Parameters, State};

/// The boolean settings that are on.
struct On(&'static [&'static str]);
impl Parameters for On {
    fn get_bool(&mut self, key: &str) -> Result<bool, Error> {
        Ok(self.0.contains(&key))
    }
    fn get_int(&mut self, _key: &str) -> Result<i32, Error> {
        Ok(0)
    }
    fn get_bool_default(&mut self, _key: &str) -> Result<bool, Error> {
        Ok(false)
    }
    fn put_bool(&mut self, _key: &str, _value: bool) -> Result<(), Error> {
        Ok(())
    }
    fn is_set(&mut self, _key: &str) -> bool {
        false
    }
}
struct NoPaths;
impl GpsPaths for NoPaths {
    fn exists(&mut self, _path: &str) -> bool {
        false
    }
}

#[test]
fn driver_monitoring_setting_stops_the_model_and_session_disable_keeps_it() {
    let entries = catalog(ImportConfig {
        pc: false,
        tici: true,
        webcam: false,
        carrot_web_external: false,
        darwin: false,
        bodyteleop_available: false,
        comma_connect: false,
    });
    let runs = |name: &str, started: bool, on: &'static [&'static str]| {
        let entry = entries
            .iter()
            .find(|entry| entry.name == name)
            .expect("registered");
        assert!(entry.enabled);
        let state = State {
            started,
            not_car: false,
        };
        entry
            .predicate
            .evaluate(state, &mut On(on), &mut NoPaths)
            .unwrap()
    };
    let (model, monitor) = ("dmonitoringmodeld", "dmonitoringd");
    let setting: &[&str] = &["DriverMonitoringEnabled"];
    assert!(runs(model, true, setting) && runs(monitor, true, setting));

    // The session marker pauses inference in-process: restarting the model
    // mid-drive forks the manager (12-14 freeze).
    let session: &[&str] = &["DriverMonitoringEnabled", "DriverMonitoringSessionDisabled"];
    assert!(runs(model, true, session) && runs(monitor, true, session));
    assert!(!runs(model, false, session) && !runs(monitor, false, session));

    // Off in the settings: only the model stops.
    assert!(!runs(model, true, &[]) && runs(monitor, true, &[]));

    let driver_view: &[&str] = &["IsDriverViewEnabled"];
    assert!(runs(model, false, driver_view) && runs(monitor, false, driver_view));
}
