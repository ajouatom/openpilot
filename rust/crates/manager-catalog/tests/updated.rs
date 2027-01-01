//! updated ends at once while DisableUpdates is set, so it is not started then.
use openpilot_manager_catalog::{State, SystemGpsPaths};
use openpilot_params::Params;

#[test]
fn updated_is_not_started_while_updates_are_off() {
    let root = tempfile::tempdir().unwrap();
    let mut params = Params::open(root.path(), "d").unwrap();
    for (menu, off, wanted) in [
        (true, false, true),
        (true, true, false),
        (false, false, false),
    ] {
        params.put_bool("SoftwareMenu", menu).unwrap();
        params.put_bool("DisableUpdates", off).unwrap();
        for started in [false, true] {
            let state = State {
                started,
                not_car: false,
            };
            let runs = openpilot_manager_catalog::Predicate::Updated
                .evaluate(state, &mut params, &mut SystemGpsPaths)
                .unwrap();
            assert_eq!(runs, wanted, "menu {menu} off {off} started {started}");
        }
    }
}
