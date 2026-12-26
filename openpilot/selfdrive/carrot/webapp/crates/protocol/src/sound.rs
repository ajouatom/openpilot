//! Browser playback manifest for a device's selected voice pack.
use serde::Serialize;

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SoundConfig {
    /// Device levels for display. Browser playback has its own gain.
    pub volume: f64,
    pub engage_volume: f64,
    pub clips: Vec<SoundClip>,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct SoundClip {
    /// AudibleAlert wire id.
    pub alert: u8,
    /// Single path segment identifying the voice pack and WAV file.
    pub asset: String,
    pub once: bool,
    pub engage_volume: bool,
}
