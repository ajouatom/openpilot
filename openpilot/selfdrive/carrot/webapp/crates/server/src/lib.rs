#[cfg(target_os = "linux")]
mod bluetooth;
mod camera;
#[cfg(unix)]
mod cli;
mod dashcam;
#[cfg(unix)]
mod diagnostics;
pub mod http;
pub mod jobs;
#[cfg(target_os = "linux")]
mod obd;
mod settings;
pub use settings::load_catalog;
#[cfg(unix)]
pub mod system;
pub mod telemetry;
#[cfg(unix)]
mod update;
mod upload;
