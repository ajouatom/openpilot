//! PTY bytes travel in binary frames. Text frames carry only session controls.
use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct TerminalStatus {
    pub alive: bool,
    pub clients: usize,
    pub cols: u16,
    pub rows: u16,
    pub history_bytes: usize,
}

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum TerminalControl {
    Attach { cols: u16, rows: u16 },
    Resize { cols: u16, rows: u16 },
    End {},
}

#[derive(Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub enum TerminalEvent {
    Ready { cols: u16, rows: u16 },
    Resize { cols: u16, rows: u16 },
    Exit {},
}
