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

mod calibration;
mod decode;
#[cfg(feature = "native")]
#[allow(unsafe_code)]
mod native;

pub use calibration::{Calibration, parse_calibration};
pub use decode::{DecodeError, Sample, Service, Value, decode};
#[cfg(feature = "native")]
pub use native::{Poll, ReadError, Subscription};

/// One decoded observation per private datagram. Neither handles nor raw cereal
/// frames cross into the HTTP process. The receiver checks the boot timestamps.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Capture {
    pub received_ns: u64,
    pub sample: Sample,
}

// At most 32 CPU readings and a short device name, even after JSON expansion.
pub const MAX_CAPTURE_BYTES: usize = 2048;
