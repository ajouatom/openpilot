//! The Bluetooth remote's 'blinker' channel for the car controller: port of
//! joongyu01/carrot-wip-dev card.py `remote_blinker_update` (658496bd8).
//! blinkerLeft / blinkerRight ask `kick_pulse` for one stock one-touch;
//! bvmLeft / bvmRight toggle the cluster blind-spot view (`remote_bvm`).
//!
//! Not ported: hazard / hazardFast (the `CanfdHazardTest` trial).
use super::bvm;
use openpilot_can::Frame;
use openpilot_desire::command::CommandReader;
use std::path::{Path, PathBuf};

/// The Bluetooth daemon's runtime directory.
const RUNTIME: &str = "/dev/shm/carrot-bluetooth";
const ACTIONS: &[&str] = &["blinkerLeft", "blinkerRight", "bvmLeft", "bvmRight"];

/// What one press asks the car controller for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Press {
    /// `remote_blinker`: 3 left, 4 right.
    Blinker(u8),
    /// `remote_bvm`: 1 left, 2 right.
    Bvm(u8),
}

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

    /// The press read on this call. `now` is CLOCK_MONOTONIC seconds, the
    /// daemon's clock.
    pub fn read(&mut self, now: f64) -> Option<Press> {
        let reader = self.reader.get_or_insert_with(|| {
            CommandReader::with_actions(&self.root, "blinker", now, ACTIONS)
        });
        match reader.read(true, now).as_deref()? {
            "blinkerLeft" => Some(Press::Blinker(3)),
            "blinkerRight" => Some(Press::Blinker(4)),
            "bvmLeft" => Some(Press::Bvm(1)),
            "bvmRight" => Some(Press::Bvm(2)),
            _ => None,
        }
    }
}

/// card.py: the same BVM button again switches the view off, the other
/// side's button switches over.
pub fn toggle_bvm(current: u8, view: u8) -> u8 {
    if current == view {
        0
    } else {
        view
    }
}

/// carcontroller.bvm_view_msg `remote_bvm`: the remote's view (1 left,
/// 2 right) owns 0x400 on `ecan` over `CanfdBvmReverse` and `CanfdBvmView`,
/// in any gear and at any speed, at the stock 5 Hz.
pub fn bvm_override(can: &mut Vec<Frame>, frame: u32, ecan: u8, view: u8) {
    if !matches!(view, 1 | 2) {
        return;
    }
    can.retain(|f| !(f.address == bvm::BVM_ADDR && f.bus == ecan));
    can.extend(bvm::view_frame(frame, ecan, i32::from(view), 0, 0, false));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_press_is_read_once_and_hazard_is_not_taken() {
        let dir = tempfile::tempdir().unwrap();
        let mut remote = RemotePress::new(dir.path());
        assert_eq!(remote.read(10.0), None, "no journal yet");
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
        assert_eq!(remote.read(10.2), Some(Press::Blinker(3)));
        assert_eq!(remote.read(10.21), None, "inside the 20 ms poll interval");
        assert_eq!(
            remote.read(10.23),
            Some(Press::Bvm(1)),
            "hazard is not taken"
        );
        assert_eq!(remote.read(10.26), Some(Press::Blinker(4)));
        assert_eq!(remote.read(10.29), None, "nothing is delivered twice");
    }

    #[test]
    fn the_same_bvm_button_switches_the_view_off() {
        assert_eq!(toggle_bvm(0, 1), 1);
        assert_eq!(toggle_bvm(1, 1), 0);
        assert_eq!(toggle_bvm(1, 2), 2, "the other side switches over");
    }

    #[test]
    fn the_remote_view_owns_0x400_over_the_bvm_settings() {
        let other = Frame {
            address: 0x50,
            data: vec![0; 8],
            bus: 0,
        };
        // CanfdBvmReverse 2 in R put the right view on the bus this frame.
        let reverse = bvm::view_frame(0, 0, 0, 10, 2, true).unwrap();
        let mut can = vec![other.clone(), reverse.clone()];
        bvm_override(&mut can, 0, 0, 1);
        let views: Vec<u8> = can
            .iter()
            .filter(|f| f.address == bvm::BVM_ADDR)
            .map(|f| f.data[4])
            .collect();
        assert_eq!(views, [3], "left, once, at the 5 Hz tick");
        assert_eq!(can.len(), 2, "other frames stay");
        // Between ticks nothing of ours, and the remote off leaves all alone.
        let mut can = vec![other.clone()];
        bvm_override(&mut can, 7, 0, 2);
        assert_eq!(can.len(), 1);
        let mut can = vec![other, reverse];
        bvm_override(&mut can, 0, 0, 0);
        assert_eq!(can.len(), 2);
        // Right is view 6, as CanfdBvmView 2.
        let mut can = Vec::new();
        bvm_override(&mut can, 20, 0, 2);
        assert_eq!(can[0].data, [0, 0, 0, 0, 6, 0, 0, 0]);
    }

    #[test]
    fn an_expired_press_is_dropped() {
        let dir = tempfile::tempdir().unwrap();
        let mut remote = RemotePress::new(dir.path());
        remote.read(10.0);
        std::fs::write(
            dir.path().join("blinker.json"),
            r#"{"events": [{"id": "a", "time": 10.1, "action": "blinkerLeft"}]}"#,
        )
        .unwrap();
        assert_eq!(remote.read(10.6), None, "older than the 0.4 s command life");
    }
}
