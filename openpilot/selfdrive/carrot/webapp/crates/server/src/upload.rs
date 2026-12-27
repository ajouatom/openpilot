//! Explicitly enabled by the host. No catalog, destination or external client
//! is constructed by the standalone server.
#[cfg(unix)]
mod queue;
#[cfg(unix)]
mod report;
#[cfg(unix)]
mod service;
#[cfg(unix)]
mod target;
#[cfg(unix)]
mod transport;
#[cfg(unix)]
pub(crate) mod webhook;
#[cfg(target_os = "linux")]
pub(crate) use queue::local_time;
#[cfg(unix)]
pub use service::UploadConfig;
#[cfg(unix)]
pub(crate) use service::Uploads;
#[cfg(target_os = "linux")]
pub(crate) use service::metadata as device_details;

#[cfg(not(unix))]
#[derive(Clone)]
pub(crate) enum Uploads {}
#[cfg(not(unix))]
impl Uploads {
    pub(crate) fn can_send(&self) -> bool {
        false
    }
}
