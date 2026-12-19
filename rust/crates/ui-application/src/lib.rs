//! Native product UI policy from selfdrive/ui (MIT); production selection is external.
pub mod agnos_updater;
pub mod api;
pub mod cache;
pub mod context;
pub mod device;
pub mod display_clock;
pub mod impact_prompt;
pub mod indicator_display;
pub mod layouts;
pub mod mici;
pub mod onroad;
pub mod overlay_state;
pub mod paint;
pub mod params;
pub mod qr;
pub mod radar_display;
pub mod render_diagnostics;
#[path = "main/mod.rs"]
pub mod root_layout;
pub mod runtime;
pub mod scheduling;
pub mod screen_on;
pub mod services;
pub mod settings;
pub use openpilot_ui_core::signal_display;
pub mod signal_status;
pub mod state;
pub mod vision_status;
pub mod widgets;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Logging(#[from] openpilot_logging::Error),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    Cereal(#[from] capnp::Error),
    #[error(transparent)]
    Schema(#[from] capnp::NotInSchema),
    #[error(transparent)]
    Text(#[from] std::str::Utf8Error),
    #[error(transparent)]
    Messaging(#[from] openpilot_messaging::state::Error),
    #[error(transparent)]
    Ui(#[from] openpilot_ui_framework::Error),
    #[error("invalid UI parameter {0}")]
    Parameter(String),
    #[error("UI contract: {0}")]
    Contract(&'static str),
}

impl From<Error> for openpilot_startup_ui::Error {
    fn from(error: Error) -> Self {
        match error {
            Error::Ui(error) => error,
            error => Self::Io(std::io::Error::other(error)),
        }
    }
}

pub use openpilot_ui_core::lead_brake;
