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
mod webhook;
#[cfg(unix)]
pub use service::UploadConfig;
#[cfg(unix)]
pub(crate) use service::Uploads;

#[cfg(not(unix))]
#[derive(Clone)]
pub(crate) enum Uploads {}
#[cfg(not(unix))]
impl Uploads {
    pub(crate) fn can_send(&self) -> bool {
        false
    }
}
