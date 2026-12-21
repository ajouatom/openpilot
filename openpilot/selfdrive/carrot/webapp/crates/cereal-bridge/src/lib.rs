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

mod decode;
#[allow(unsafe_code)]
mod native;

pub use decode::{DecodeError, Sample, Service, Value, decode};
pub use native::{Poll, ReadError, Subscription};
