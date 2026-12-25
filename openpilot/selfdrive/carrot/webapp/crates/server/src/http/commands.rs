//! Named operations never write to the PTY or start a process. Vision shares
//! the host's diagnostic session with the browser and the native CLI.
use super::{Access, Policy, RequestId, SettingsSource, failure, invalid_json};
use crate::camera::{Camera, CameraAction};
use axum::{
    Extension, Json, Router,
    extract::{RawQuery, rejection::JsonRejection},
    http::StatusCode,
    middleware::map_response,
    response::{IntoResponse, Response},
    routing::{get, post},
};
#[cfg(feature = "openapi")]
use carrot_protocol::ApiError;
use carrot_protocol::{
    ErrorCode,
    commands::{TerminalCommand, TerminalCommandRequest, TerminalCommandResult, TerminalCommands},
};

pub(super) const TERMINAL_COMMANDS: &str = "/api/v1/terminal/commands";
pub(super) const TERMINAL_RUN: &str = "/api/v1/terminal/commands/run";

pub(super) fn legacy_routes(access: &Access) -> Router {
    Router::new()
        .route(
            "/api/terminal_commands",
            access.guard(Policy::Read, get(terminal_commands)),
        )
        .route(
            "/api/terminal_commands/run",
            access.guard(
                Policy::Maintenance,
                post(run_terminal_command).layer(map_response(legacy_result)),
            ),
        )
}

// Old clients read the error string and exit code. Keep the v1 problem
// response for access, availability and body-limit failures.
async fn legacy_result(response: Response) -> Response {
    let error = match response.status() {
        StatusCode::BAD_REQUEST => "invalid command arguments",
        StatusCode::NOT_FOUND => "unknown command",
        _ => return response,
    };
    (
        response.status(),
        Json(TerminalCommandResult {
            ok: false,
            rc: 2,
            out: String::new(),
            error: error.into(),
        }),
    )
        .into_response()
}

const HELP: TerminalCommand = TerminalCommand {
    name: "help",
    summary: "Show available commands and usage.",
    usage: "carrot help [command]",
};
const INTRO: TerminalCommand = TerminalCommand {
    name: "web-intro",
    summary: "Show the setup preview link without saving changes.",
    usage: "carrot web-intro",
};
const VISION: TerminalCommand = TerminalCommand {
    name: "vision",
    summary: "Observe camera and signaling status.",
    usage: "carrot vision <start|status|logs|stop> [--lines N]",
};

fn catalog(camera: bool) -> impl Iterator<Item = TerminalCommand> {
    [Some(HELP), camera.then_some(VISION), Some(INTRO)]
        .into_iter()
        .flatten()
}

#[cfg_attr(feature = "openapi", utoipa::path(get, path = TERMINAL_COMMANDS, responses(
    (status = 200, description = "Public commands available on this host", body = TerminalCommands),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn terminal_commands(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    Extension(camera): Extension<Option<Camera>>,
) -> Response {
    if !source.supports(TERMINAL_COMMANDS, "terminal_commands") {
        return failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable);
    }
    Json(TerminalCommands {
        ok: true,
        command: "carrot",
        commands: catalog(camera.is_some()).collect(),
    })
    .into_response()
}

#[cfg_attr(feature = "openapi", utoipa::path(post, path = TERMINAL_RUN, request_body = TerminalCommandRequest, responses(
    (status = 200, description = "Built-in command output without a shell or PTY", body = TerminalCommandResult),
    (status = "default", description = "Request failed", body = ApiError, content_type = "application/problem+json")
)))]
pub(super) async fn run_terminal_command(
    Extension(id): Extension<RequestId>,
    Extension(source): Extension<SettingsSource>,
    Extension(camera): Extension<Option<Camera>>,
    RawQuery(query): RawQuery,
    body: Result<Json<TerminalCommandRequest>, JsonRejection>,
) -> Response {
    if !source.supports(TERMINAL_RUN, "run_terminal_command") {
        return failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable);
    }
    let Json(request) = match body {
        Ok(body) => body,
        Err(error) => return invalid_json(id, error),
    };
    let name = request.command.trim().to_ascii_lowercase();
    let args: Vec<_> = request.args.iter().map(String::as_str).collect();
    let invalid = || failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    if query.is_some() || name.is_empty() || args.len() > 3 || args.iter().any(|s| s.len() > 256) {
        return invalid();
    }
    let mut commands = catalog(camera.is_some());
    let out = match (name.as_str(), args.as_slice()) {
        ("help", []) => commands.map(|cmd| cmd.usage).collect::<Vec<_>>().join("\n"),
        ("help", [topic]) => {
            let topic = match *topic {
                "vision_on" | "vision_off" => "vision",
                topic => topic,
            };
            let Some(cmd) = commands.find(|cmd| cmd.name == topic) else {
                return invalid();
            };
            format!("{}\n  {}", cmd.usage, cmd.summary)
        }
        ("web-intro", []) => "/intro?preview=1".into(),
        ("help" | "web-intro", _) => return invalid(),
        (name @ ("vision" | "vision_on" | "vision_off"), args) => {
            let Some(camera) = camera else {
                return failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable);
            };
            let Some(output) = vision(&camera, name, args).await else {
                return invalid();
            };
            output
        }
        _ => return failure(id, StatusCode::NOT_FOUND, ErrorCode::NotFound),
    };
    Json(TerminalCommandResult {
        ok: true,
        rc: 0,
        out,
        error: String::new(),
    })
    .into_response()
}

async fn vision(camera: &Camera, name: &str, args: &[&str]) -> Option<String> {
    let (action, options) = match (name, args) {
        ("vision_on", []) => ("start".into(), &[][..]),
        ("vision_off", []) => ("stop".into(), &[][..]),
        ("vision", []) => return Some(VISION.usage.into()),
        ("vision", [action, rest @ ..]) => (action.to_ascii_lowercase(), rest),
        _ => return None,
    };
    let (action, logs) = match (action.as_str(), options) {
        ("help" | "-h" | "--help", []) => return Some(VISION.usage.into()),
        ("start" | "on", []) => (CameraAction::Start, None),
        ("stop" | "off", []) => (CameraAction::Stop, None),
        ("status", []) => (CameraAction::Status, None),
        ("logs" | "log", []) => (CameraAction::Status, Some(usize::MAX)),
        ("logs" | "log", ["--lines", value]) => {
            let lines = value.parse::<std::num::NonZeroUsize>().ok()?;
            (CameraAction::Status, Some(lines.get()))
        }
        _ => return None,
    };
    let status = camera.probe.run(action).await;
    let Some(lines) = logs else {
        return serde_json::to_string(&status).ok();
    };
    let start = status.events.len().saturating_sub(lines);
    let events = status.events[start..]
        .iter()
        .map(serde_json::to_string)
        .collect::<Result<Vec<_>, _>>()
        .ok()?;
    Some(events.join("\n"))
}
