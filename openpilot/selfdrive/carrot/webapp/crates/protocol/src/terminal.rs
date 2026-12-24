//! PTY bytes travel in binary frames. Text frames carry only session controls.
use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct TerminalStatus {
    /// Stable logical PTY name, independent of the host-selected program.
    pub session: String,
    pub alive: bool,
    /// Host child process id, including while all local tabs are detached.
    #[cfg_attr(feature = "openapi", schema(required = true))]
    pub pid: Option<u32>,
    /// Whether a primary local connection exists for the whole session.
    pub primary: bool,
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
    Ready {
        cols: u16,
        rows: u16,
        /// Folder of the foreground program when the host can read it.
        #[serde(skip_serializing_if = "Option::is_none")]
        path: Option<String>,
    },
    Resize {
        cols: u16,
        rows: u16,
    },
    Path {
        path: String,
    },
    Exit {},
}
