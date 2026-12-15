pub mod common;
pub(crate) mod compact;
pub(crate) mod jetson;
pub(crate) mod noo;
pub use openpilot_ui_core::presentation;
mod renderer;
pub(crate) mod slots;
pub mod style;
pub use renderer::{Hud, Snapshot};
