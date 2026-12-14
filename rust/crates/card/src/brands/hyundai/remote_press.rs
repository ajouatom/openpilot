//! The Bluetooth remote's 'blinker' channel for the car controller: port of
//! joongyu01/carrot-wip-dev card.py `remote_blinker_update` (658496bd8).
//! blinkerLeft / blinkerRight ask `kick_pulse` for one stock one-touch.
//!
//! Not ported: hazard / hazardFast (the `CanfdHazardTest` trial) and
//! bvmLeft / bvmRight (this runtime's Bluetooth daemon has no such actions).
use openpilot_desire::command::CommandReader;
use std::path::{Path, PathBuf};

/// The Bluetooth daemon's runtime directory.
const RUNTIME: &str = "/dev/shm/carrot-bluetooth";
const ACTIONS: &[&str] = &["blinkerLeft", "blinkerRight"];

pub struct RemotePress {
    root: PathBuf,
    /// Opened on the first read: a press from before that is a leftover.
    reader: Option<CommandReader>,
}

impl Default for RemotePress {
    fn default() -> Self {
        Self::new(Path::new(RUNTIME))
    }
}

impl RemotePress {
    pub fn new(root: &Path) -> Self {
        Self {
            root: root.to_owned(),
            reader: None,
        }
    }

    /// A blinker press read on this call: 3 left, 4 right, else 0. `now` is
    /// CLOCK_MONOTONIC seconds, the daemon's clock.
    pub fn blinker(&mut self, now: f64) -> u8 {
        let reader = self.reader.get_or_insert_with(|| {
            CommandReader::with_actions(&self.root, "blinker", now, ACTIONS)
        });
        match reader.read(true, now).as_deref() {
            Some("blinkerLeft") => 3,
            Some("blinkerRight") => 4,
            _ => 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_press_is_read_once_and_only_blinker_actions_count() {
        let dir = tempfile::tempdir().unwrap();
        let mut remote = RemotePress::new(dir.path());
        assert_eq!(remote.blinker(10.0), 0, "no journal yet");
        std::fs::write(
            dir.path().join("blinker.json"),
            r#"{"events": [
                {"id": "old", "time": 9.9, "action": "blinkerRight"},
                {"id": "a", "time": 10.1, "action": "blinkerLeft"},
                {"id": "b", "time": 10.1, "action": "hazard"},
                {"id": "c", "time": 10.1, "action": "bvmLeft"},
                {"id": "d", "time": 10.1, "action": "blinkerRight"}
            ]}"#,
        )
        .unwrap();
        // "old" was pressed before the first read: a startup leftover.
        assert_eq!(remote.blinker(10.2), 3);
        assert_eq!(remote.blinker(10.21), 0, "inside the 20 ms poll interval");
        assert_eq!(remote.blinker(10.23), 4);
        assert_eq!(remote.blinker(10.26), 0, "nothing is delivered twice");
    }

    #[test]
    fn an_expired_press_is_dropped() {
        let dir = tempfile::tempdir().unwrap();
        let mut remote = RemotePress::new(dir.path());
        remote.blinker(10.0);
        std::fs::write(
            dir.path().join("blinker.json"),
            r#"{"events": [{"id": "a", "time": 10.1, "action": "blinkerLeft"}]}"#,
        )
        .unwrap();
        assert_eq!(remote.blinker(10.6), 0, "older than the 0.4 s command life");
    }
}
