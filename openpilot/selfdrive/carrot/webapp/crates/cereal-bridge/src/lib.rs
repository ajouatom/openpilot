// Generated from the pinned openpilot checkout, never from a system schema.
macro_rules! schema {
    ($name:ident) => {
        #[allow(dead_code, clippy::all)]
        mod $name {
            include!(concat!(env!("OUT_DIR"), "/", stringify!($name), ".rs"));
        }
    };
}
schema!(car_capnp);
schema!(custom_capnp);
schema!(deprecated_capnp);
schema!(log_capnp);

pub const MAX_FRAME_BYTES: usize = 512 * 1024;
// Carrot Navi wire limits. Ordinary sensor snapshots keep the smaller bound.
pub const MAX_NAVI_MEDIA_BYTES: usize = 8 * 1024 * 1024;
pub const MAX_NAVI_IMAGE_BYTES: usize = 1024 * 1024;

mod calibration;
mod compact;
mod decode;
#[cfg(feature = "native")]
mod feed_collector;
mod feeds;
mod json;
#[cfg(feature = "native")]
mod manager;
#[cfg(feature = "native")]
#[allow(unsafe_code)]
mod native;
#[cfg(feature = "native")]
mod navi;
#[cfg(feature = "native")]
mod navi_collector;
#[cfg(feature = "native")]
mod relay;

pub use calibration::{Calibration, parse_calibration};
pub use compact::batch;
pub use decode::{DecodeError, Sample, Service, Value, decode};
#[cfg(feature = "native")]
pub use feed_collector::run as run_feed_collector;
pub use feeds::{FEEDS, Feed, MAX_FEED_BYTES, Picture, ROAD};
#[cfg(feature = "native")]
pub use manager::ManagerSubscription;
#[cfg(feature = "native")]
pub use native::{Poll, ReadError, Subscription, prepare_collector, select_device_queue};
#[cfg(feature = "native")]
pub use navi::{NaviMetadata, NaviService, NaviSubscription};
#[cfg(feature = "native")]
pub use navi_collector::run as run_navi_collector;

/// One decoded observation per private datagram. Neither handles nor raw cereal
/// frames cross into the HTTP process. The receiver checks the boot timestamps.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Capture {
    pub received_ns: u64,
    pub sample: Sample,
}

/// Private collector datagram. Never a stream topic, and never includes
/// process names, PIDs or the manager's checkout state.
#[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub enum ManagerCapture {
    ManagerState {
        log_mono_time: u64,
        received_ns: u64,
        valid: bool,
    },
    ManagerLost,
}

// More than the largest device sample after JSON expansion.
pub const MAX_CAPTURE_BYTES: usize = 2 * 1024;
