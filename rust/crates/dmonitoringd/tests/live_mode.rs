//! Daemon scenarios of joongyu01/carrot-wip-dev `monitoring/test_dm2.py`.
use openpilot_dmonitoringd::controller::Controller;
use openpilot_params::Params;

/// `test_dm2d_refreshes_the_pda_level_with_the_live_mode`.
#[test]
fn the_pda_level_is_refreshed_with_the_live_mode() {
    let root = tempfile::tempdir().unwrap();
    let params = Params::open(root.path(), "d").unwrap();
    let mut controller = Controller::new(&params).unwrap();
    assert!(!controller.monitoring.experimental);
    params.put("DriverMonitoringMode", b"3").unwrap();
    // The mode is read every half second.
    std::thread::sleep(std::time::Duration::from_millis(510));
    controller.refresh(&params).unwrap();
    assert!(controller.monitoring.experimental);
    assert_eq!(controller.monitoring.monitor.pda_test_mode, 2);
}
