//! StripNet numerical implementation from ccnc-hda1 0a704cf3, using target cereal and VisionIPC.
pub mod daemon;
mod display;
mod filter;
pub mod messages;
pub mod model;
mod recogniser;
mod result;
mod strip;
mod tail;

mod runtime;
pub use runtime::run;

pub type Error = Box<dyn std::error::Error + Send + Sync>;
pub type Result<T> = std::result::Result<T, Error>;
