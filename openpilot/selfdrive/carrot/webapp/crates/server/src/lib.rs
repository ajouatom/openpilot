#[cfg(unix)]
mod assistant;
#[cfg(target_os = "linux")]
mod bluetooth;
#[cfg(unix)]
mod cli;
mod dashcam;
#[cfg(target_os = "linux")]
pub use dashcam::media::ffmpeg;
#[cfg(unix)]
mod diagnostics;
#[cfg(target_os = "linux")]
mod feeds;
#[cfg(target_os = "linux")]
mod fmp4;
#[cfg(unix)]
mod heartbeat;
pub mod http;
pub mod jobs;
#[cfg(target_os = "linux")]
mod obd;
#[cfg(target_os = "linux")]
mod pairing;
#[cfg(unix)]
mod power;
#[cfg(unix)]
mod recovery;
#[cfg(target_os = "linux")]
mod remote;
#[cfg(target_os = "linux")]
mod research;
#[cfg(target_os = "linux")]
mod road;
#[cfg(target_os = "linux")]
pub use road::{RoadHub, Source};
mod settings;
pub use settings::load_catalog;
#[cfg(unix)]
pub mod system;
pub mod telemetry;
#[cfg(target_os = "linux")]
mod terminal;
#[cfg(unix)]
mod update;
mod upload;

#[cfg(unix)]
fn confirmation_ticket() -> Result<String, carrot_protocol::ErrorCode> {
    let mut nonce = [0; 16];
    getrandom::fill(&mut nonce).map_err(|_| carrot_protocol::ErrorCode::Unavailable)?;
    Ok(format!("{:032x}", u128::from_be_bytes(nonce)))
}
