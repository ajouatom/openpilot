//! Built-in terminal commands. Arguments are individual tokens, never a shell line.
use serde::{Deserialize, Serialize};

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct TerminalCommand {
    pub name: &'static str,
    pub summary: &'static str,
    pub usage: &'static str,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct TerminalCommands {
    pub ok: bool,
    pub command: &'static str,
    pub commands: Vec<TerminalCommand>,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct TerminalCommandRequest {
    pub command: String,
    #[serde(default)]
    pub args: Vec<String>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct TerminalCommandResult {
    pub ok: bool,
    pub rc: i32,
    pub out: String,
    pub error: String,
}
