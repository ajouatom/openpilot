pub(crate) mod can_badge;
pub(crate) mod jetson;
pub(crate) mod noo;
pub mod common;
pub use openpilot_ui_core::presentation;
pub mod slots;
mod renderer;
pub mod style;
pub use renderer::{Hud, Snapshot};
