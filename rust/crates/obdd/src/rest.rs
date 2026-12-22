//! When obdd lets the dongle and the radio go although `ObdBleDongle` is on.
//!
//! A car takes sound over BR/EDR only, and obdd switches BR/EDR off for a BLE dongle (`link.rs` `le_only`). obdd rests
//! by itself: the manager would wait for its exit, up to 5 s of the dongle's goodbye, and hold up managerState for a car
//! that is driving. Resting is the "param off" path: release, BR/EDR back, look again every second, connect again.
use openpilot_params::Params;
use std::path::Path;

/// Next to the Bluetooth daemon's files: the Carrot Web page looks for or pairs the car. `{"time": monotonic s}`.
pub const SEARCH: &str = "car_search.json";
/// A page that went away without a word must not keep the dongle off.
const SEARCH_S: f64 = 120.0;

/// For two reasons only: the car speaker is in use, or the page is looking for the car.
pub fn resting(params: &Params, dir: &Path, now: f64) -> bool {
    openpilot_manager_catalog::car_speaker(&mut params.clone()) || searching(&dir.join(SEARCH), now)
}

fn searching(path: &Path, now: f64) -> bool {
    std::fs::read(path)
        .ok()
        .and_then(|bytes| serde_json::from_slice::<serde_json::Value>(&bytes).ok())
        .and_then(|search| search["time"].as_f64())
        .is_some_and(|time| (0.0..SEARCH_S).contains(&(now - time)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_car_speaker_and_a_fresh_search_make_obdd_rest() {
        let root = tempfile::tempdir().unwrap();
        let params = Params::open(&root.path().join("params"), "d").unwrap();
        let dir = root.path();
        let rests = |now| resting(&params, dir, now);
        assert!(!rests(100.0)); // no setting and no file: as before
        let set = |key: &str, value: &str| params.put(key, value.as_bytes()).unwrap();

        // The comma speaker, or a car nothing is played on.
        set("VirtualShiftTest", "1");
        set("EngineSoundPreview", "3");
        set("CarAudioAddress", "AA:BB:CC:DD:EE:FF");
        assert!(!rests(100.0));
        set("VirtualShiftOutput", "1");
        assert!(rests(100.0));
        set("VirtualShiftTest", "0");
        assert!(rests(100.0)); // the listen button
        set("EngineSoundPreview", "0");
        assert!(!rests(100.0));
        set("VirtualShiftTest", "1");
        assert!(rests(100.0));
        params.remove("CarAudioAddress").unwrap();
        assert!(!rests(100.0));

        let search = |text: &str| std::fs::write(dir.join(SEARCH), text).unwrap();
        search(r#"{"time": 100.0}"#);
        assert!(rests(100.0) && rests(219.0));
        assert!(!rests(220.0)); // two minutes old
        assert!(!rests(99.0)); // of an earlier boot
        for broken in ["", "{}", "[]", r#"{"time": "100"}"#] {
            search(broken);
            assert!(!rests(100.0), "{broken}");
        }
        std::fs::remove_file(dir.join(SEARCH)).unwrap(); // the page is done
        assert!(!rests(100.0));
    }
}
