//! Carrot's Jetson HUD: the comma half of the USB display extension.
//!
//! Ported from carrot-wip `tools/jetlink/hud_protocol.py`, `hud_publisher.py`,
//! `hud_navi.py`, `hud_camera.py`, `hud_signal.py`, `hud_nav_map.py` and the
//! `publish_hud` part of `openpilot/selfdrive/modeld/jetlink/daemon.py`.
//!
//! The Jetson renders the Carrot cluster on its own USB panel from read-only
//! snapshots of this car's cereal state. Snapshot building, camera previews
//! and navigation media run on low-priority threads; the USB owner only takes
//! a finished packet, never waits for one, and never changes a model result.
pub mod camera;
pub mod nav_map;
pub mod navi;
mod scheduling;
pub mod signal;
pub mod snapshot;

use serde_json::Value;
use std::{
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering},
        mpsc, Arc, Mutex,
    },
    thread::{self, JoinHandle},
    time::Duration,
};

/// `hud_protocol.HUD_MESSAGE`: one JSON display snapshot.
pub const MESSAGE: u16 = 0x4000;
pub const CAPABILITY: &str = "carrot_hud_v1";
/// `hud_wifi.USB_CAPABILITY`: a receiver with the bounded USB display path.
pub const USB_CAPABILITY: &str = "carrot_hud_usb_v2";
/// `hud_wifi.CAPABILITY`: a receiver that wants display data over WLAN.
pub const WIFI_CAPABILITY: &str = "carrot_hud_wifi_v1";
/// Snapshots older than this are never sent (`Publisher.packet`).
const MAX_PACKET_AGE_NS: u64 = 300_000_000;
/// Fresh host display telemetry (`jetlink_status`, 3 s).
const HOST_DISPLAY_FRESH_NS: u64 = 3_000_000_000;

/// What the peer's HELLO allows this session to send.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Navigation media fragments (`carrot_navi_v1`).
    pub navi: bool,
    /// The NAV model preview image inside the snapshot.
    pub nav_map: bool,
    /// One extra media fragment early in the inference window.
    pub early_media: bool,
    /// Fragments drained after modeld has its reply; `None` for no tail.
    pub tail: Option<usize>,
}

/// `hud_wifi.publisher` plus the daemon's send placement.
///
/// The pinned Jetson release (`data/host_release.json`, carrot 0cb67d46c)
/// advertises `carrot_hud_usb_v2` along with HUD/NAVI/PUMP. Legacy runtimes
/// predating that capability (e.g. carrot 84087a5b7, 2026-10-07) still receive
/// USB display snapshots when they advertise `carrot_hud_v1` without
/// `carrot_hud_wifi_v1`; a runtime asking for WLAN display is not served here.
pub fn policy(peer: &Value) -> Option<Policy> {
    let yes = |key: &str| peer[key] == true;
    let fast = yes(navi::PUMP_CAPABILITY);
    let tail = |navi: bool| navi.then_some(if fast { 8 } else { 2 });
    if peer["carrot_host"] != "jetson" {
        let navi = yes(navi::CAPABILITY);
        return yes(CAPABILITY).then_some(Policy {
            navi,
            nav_map: false,
            early_media: false,
            tail: tail(navi),
        });
    }
    if yes(USB_CAPABILITY) {
        // Explicit new receiver contract: all three display capabilities.
        return (yes(CAPABILITY) && yes(navi::CAPABILITY) && fast).then_some(Policy {
            navi: true,
            nav_map: true,
            early_media: true,
            tail: None,
        });
    }
    if yes(WIFI_CAPABILITY) || !yes(CAPABILITY) {
        return None;
    }
    let navi = yes(navi::CAPABILITY);
    Some(Policy {
        navi,
        nav_map: false,
        early_media: false,
        tail: tail(navi),
    })
}

/// State the USB owner and the display workers share.
pub(crate) struct Shared {
    stop: AtomicBool,
    /// Latest snapshot: (CLOCK_MONOTONIC ns when built, JSON bytes).
    packet: Mutex<Option<(u64, Arc<Vec<u8>>)>>,
    /// When the Jetson last reported its panel output fresh (ns), 0 for never.
    host_display_at: AtomicU64,
    /// `ClusterHudConnected` to write: 0 unchanged, 1 false, 2 true.
    connected_param: AtomicU8,
}
impl Shared {
    pub(crate) fn stopped(&self) -> bool {
        self.stop.load(Ordering::Acquire)
    }
    /// `jetlink_status`: a jetSON peer whose fresh telemetry says its panel
    /// is rendering. Only this starts camera previews for a host panel.
    pub(crate) fn host_display(&self) -> bool {
        let at = self.host_display_at.load(Ordering::Acquire);
        at != 0 && crate::now_ns().saturating_sub(at) < HOST_DISPLAY_FRESH_NS
    }
}

/// Tail statistics (`navigation_tail` in carrot's link status).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TailStats {
    pub calls: u64,
    pub fragments: u64,
    pub max_ms: f64,
}

pub struct Hud {
    pub policy: Policy,
    shared: Arc<Shared>,
    snapshot: Option<JoinHandle<()>>,
    navi: Option<navi::Pump>,
    last_sent: u64,
    connected: Option<bool>,
    pub tail_stats: TailStats,
}
impl Hud {
    pub fn spawn(policy: Policy) -> std::io::Result<Self> {
        Self::spawn_with_log(policy, None)
    }

    pub fn spawn_with_log(policy: Policy, log_dir: Option<PathBuf>) -> std::io::Result<Self> {
        let shared = Arc::new(Shared {
            stop: AtomicBool::new(false),
            packet: Mutex::new(None),
            host_display_at: AtomicU64::new(0),
            connected_param: AtomicU8::new(0),
        });
        let worker = Arc::clone(&shared);
        let snapshot = thread::Builder::new()
            .name("jetlink-hud".into())
            .spawn(move || snapshot::run(&worker, policy.nav_map, log_dir))?;
        let mut hud = Self {
            policy,
            shared,
            snapshot: Some(snapshot),
            navi: None,
            last_sent: 0,
            connected: None,
            tail_stats: TailStats::default(),
        };
        if policy.navi {
            hud.navi = Some(navi::Pump::spawn(Arc::clone(&hud.shared))?);
        }
        Ok(hud)
    }

    /// A finished snapshot not sent yet and younger than 300 ms.
    pub fn packet(&mut self) -> Option<Arc<Vec<u8>>> {
        let guard = self.shared.packet.lock().ok()?;
        let (stamp, data) = guard.as_ref()?;
        if *stamp == self.last_sent || crate::now_ns().saturating_sub(*stamp) >= MAX_PACKET_AGE_NS {
            return None;
        }
        self.last_sent = *stamp;
        Some(Arc::clone(data))
    }

    /// One ready navigation fragment; never waits for the producer.
    pub fn media_packet(&mut self) -> Option<Vec<u8>> {
        self.navi.as_ref()?.next()
    }

    /// The peer's state telemetry: `carrot_hud_connected`.
    pub fn observe(&mut self, state: &Value) {
        let connected = state["carrot_hud_connected"] == true;
        if connected {
            self.shared
                .host_display_at
                .store(crate::now_ns().max(1), Ordering::Release);
        }
        if self.connected != Some(connected) {
            self.connected = Some(connected);
            self.shared
                .connected_param
                .store(if connected { 2 } else { 1 }, Ordering::Release);
        }
    }
}
impl Drop for Hud {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Release);
        self.navi = None;
        if let Some(snapshot) = self.snapshot.take() {
            if let Err(error) = snapshot.join() {
                eprintln!("jetlink HUD worker panicked: {error:?}");
            }
        }
        // The worker exits before seeing a final change: clear the panel flag
        // as carrot's daemon does when a session that reported it ends.
        if self.connected.is_some() {
            snapshot::write_connected(false);
        }
    }
}

/// Bounded hand-off of navigation fragments from their worker.
pub(crate) fn fragment_channel(
    capacity: usize,
) -> (mpsc::SyncSender<Vec<u8>>, mpsc::Receiver<Vec<u8>>) {
    mpsc::sync_channel(capacity)
}

/// Sleep in short steps so `stop` ends a worker promptly.
pub(crate) fn pause(shared: &Shared, duration: Duration) {
    let until = std::time::Instant::now() + duration;
    while !shared.stopped() {
        let now = std::time::Instant::now();
        if now >= until {
            break;
        }
        thread::sleep((until - now).min(Duration::from_millis(20)));
    }
}

pub(crate) fn monotonic() -> f64 {
    crate::now_ns() as f64 / 1e9
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn new_jetson_receivers_need_all_three_display_capabilities() {
        let full = json!({"carrot_host":"jetson","carrot_hud_usb_v2":true,"carrot_hud_v1":true,
                          "carrot_navi_v1":true,"carrot_navi_pump_v1":true});
        assert_eq!(
            policy(&full),
            Some(Policy {
                navi: true,
                nav_map: true,
                early_media: true,
                tail: None
            })
        );
        let mut partial = full.clone();
        partial["carrot_navi_pump_v1"] = json!(false);
        assert_eq!(policy(&partial), None);
    }

    #[test]
    fn the_pinned_jetson_runtime_keeps_its_own_usb_display_rule() {
        // carrot 84087a5b7 HELLO: HUD/NAVI/PUMP, no USB v2 or WLAN display.
        let pinned = json!({"carrot_host":"jetson","carrot_hud_v1":true,"carrot_navi_v1":true,
                            "carrot_navi_pump_v1":true,"carrot_wifi_v1":true});
        assert_eq!(
            policy(&pinned),
            Some(Policy {
                navi: true,
                nav_map: false,
                early_media: false,
                tail: Some(8)
            })
        );
        let wlan = json!({"carrot_host":"jetson","carrot_hud_v1":true,"carrot_hud_wifi_v1":true});
        assert_eq!(policy(&wlan), None);
    }

    #[test]
    fn phones_without_the_display_extension_get_nothing() {
        assert_eq!(policy(&json!({"protocol":3,"backend":"litert"})), None);
        let mac = json!({"carrot_host":"mac","carrot_hud_v1":true});
        assert_eq!(
            policy(&mac),
            Some(Policy {
                navi: false,
                nav_map: false,
                early_media: false,
                tail: None
            })
        );
    }
}
