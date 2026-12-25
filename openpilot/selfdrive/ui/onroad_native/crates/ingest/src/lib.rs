//! openpilot 메시지와 카메라를 받아 UiSnapshot 으로 바꾼다.

#[cfg(unix)]
pub mod files;
pub mod rlog;

#[cfg(feature = "native")]
mod bus;
#[cfg(feature = "native")]
mod camera;
#[cfg(feature = "native")]
mod clock;
mod decode;
mod derive;
mod inputs;
mod link;
mod service;
mod settings;
#[cfg(feature = "native")]
mod signals;
mod state;

#[cfg(feature = "native")]
pub use bus::Bus;
#[cfg(feature = "native")]
pub use camera::{Camera, CameraFrame, CameraStream};
#[cfg(feature = "native")]
pub use clock::now;
pub use decode::DecodeError;
pub use inputs::{Brightness, FileValues, Inputs, SignalLight};
pub use service::Service;
#[cfg(feature = "native")]
pub use signals::block_stop_signals;
pub use state::SnapshotBuilder;

macro_rules! schema {
    ($($name:ident),*) => {$(
        #[allow(dead_code, unused_qualifications, clippy::all)]
        mod $name {
            include!(concat!(env!("OUT_DIR"), "/", stringify!($name), ".rs"));
        }
    )*};
}
schema!(car_capnp, custom_capnp, deprecated_capnp, log_capnp);

#[cfg(test)]
mod tests;
