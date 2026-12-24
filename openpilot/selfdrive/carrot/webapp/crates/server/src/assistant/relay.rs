//! Account pairing and waiting requests against the host's isolated bridge.
//! Driving requests are refused here and never reach a browser.
use super::valid_token;
use carrot_protocol::{
    ErrorCode,
    assistant::{
        AssistantOutcome, AssistantReceipt, AssistantReply, AssistantRequest, AssistantScreen,
        permission::{AssistantBlock, AssistantCommand},
    },
};
use serde::Deserialize;
use serde_json::{Value, json};
use std::time::Duration;
use ureq::{
    Agent,
    http::{HeaderValue, StatusCode, uri::Authority},
};

const RESPONSE_LIMIT: u64 = 8192;

#[derive(Clone)]
pub struct AssistantRelay {
    agent: Agent,
    port: u16,
}

impl AssistantRelay {
    pub fn trial(port: u16) -> Self {
        let agent = Agent::config_builder()
            .proxy(None)
            .max_redirects(0)
            .http_status_as_error(false)
            .timeout_connect(Some(Duration::from_secs(1)))
            .timeout_global(Some(Duration::from_secs(4)))
            .build()
            .into();
        Self { agent, port }
    }

    /// The caller checks the original browser origin before scheduling blocking I/O.
    pub(crate) fn request(
        &self,
        origin: &str,
        input: AssistantRequest,
    ) -> Result<AssistantReply, ErrorCode> {
        let label = origin
            .strip_prefix("http://")
            .or_else(|| origin.strip_prefix("https://"))
            .filter(|s| s.len() <= 80 && !s.contains('@') && s.parse::<Authority>().is_ok())
            .ok_or(ErrorCode::Forbidden)?;
        let empty = || json!({});
        let (operation, token, body) = match &input {
            AssistantRequest::Create => ("create", None, json!({ "label": label })),
            AssistantRequest::Code { browser_token } => {
                ("account_code", Some(browser_token), empty())
            }
            AssistantRequest::Inspect { browser_token } => {
                ("inspect", Some(browser_token), empty())
            }
            AssistantRequest::Disconnect { browser_token, .. } => {
                ("disconnect", Some(browser_token), empty())
            }
            AssistantRequest::Poll { browser_token } => ("poll", Some(browser_token), empty()),
            AssistantRequest::Acknowledge {
                browser_token,
                id,
                receipt,
            } => {
                let (operation, body) = acknowledgement(id, receipt)?;
                (operation, Some(browser_token), body)
            }
        };
        let Some(bytes) = self.send(origin, operation, token.map(String::as_str), body)? else {
            return Ok(match input {
                AssistantRequest::Disconnect { .. } => AssistantReply::Disconnected,
                _ => AssistantReply::Expired,
            });
        };
        if let AssistantRequest::Poll { browser_token } = &input {
            let polled = polled(&bytes).ok_or(ErrorCode::Unavailable)?;
            return Ok(self.waiting(origin, browser_token, polled));
        }
        decode(input, &bytes).ok_or(ErrorCode::Unavailable)
    }

    /// Answer driving and speed requests at once: this host has no verified control or speed
    /// source. An answer that gets lost is repeated on the next poll, and the relay keeps one.
    fn waiting(&self, origin: &str, token: &str, polled: Polled) -> AssistantReply {
        let drive_refused = polled.drive_command.is_some();
        if let Some(Waiting { id }) = polled.drive_command.filter(|it| valid_token(&it.id)) {
            let refusal = json!({
                "id": id,
                "result": { "id": id, "status": "rejected", "reason": AssistantBlock::ControlUnavailable },
            });
            let _ = self.send(origin, "drive_ack", Some(token), refusal);
        }
        if let Some(Waiting { id }) = polled.speed_read.filter(|it| valid_token(&it.id)) {
            let refusal = json!({
                "id": id, "result": { "status": "unavailable", "reason": "no_fresh_data" },
            });
            let _ = self.send(origin, "speed_read_ack", Some(token), refusal);
        }
        AssistantReply::Commands {
            screen: polled
                .command
                .filter(|it| it.status == "queued" && valid_token(&it.id))
                .map(|it| AssistantScreen {
                    id: it.id,
                    name: it.name,
                    expires_at: it.expires_at,
                }),
            settings: command(polled.settings_command),
            tools: command(polled.tools_command),
            drive_refused,
        }
    }

    /// `None` means the relay no longer knows this browser.
    fn send(
        &self,
        origin: &str,
        operation: &str,
        token: Option<&str>,
        body: Value,
    ) -> Result<Option<Vec<u8>>, ErrorCode> {
        let mut request = self
            .agent
            .post(format!("http://127.0.0.1:{}/bridge/{operation}", self.port))
            .header("Origin", origin)
            .header("Content-Type", "application/json");
        // Local credentials never cross this boundary.
        if let Some(token) = token {
            if !valid_token(token) {
                return Err(ErrorCode::InvalidRequest);
            }
            let mut bearer = HeaderValue::from_str(&format!("Bearer {token}"))
                .map_err(|_| ErrorCode::InvalidRequest)?;
            bearer.set_sensitive(true);
            request = request.header("Authorization", bearer);
        }
        let mut response = request
            .send(body.to_string())
            .map_err(|_| ErrorCode::Unavailable)?;
        match response.status() {
            StatusCode::OK if response.body().mime_type() == Some("application/json") => {}
            StatusCode::UNAUTHORIZED if token.is_some() => return Ok(None),
            StatusCode::FORBIDDEN => return Err(ErrorCode::Forbidden),
            _ => return Err(ErrorCode::Unavailable),
        }
        response
            .body_mut()
            .with_config()
            .limit(RESPONSE_LIMIT)
            .read_to_vec()
            .map(Some)
            .map_err(|_| ErrorCode::Unavailable)
    }
}

/// Only typed results leave this host. Anything unverified becomes a failure with its reason.
fn acknowledgement(
    id: &str,
    receipt: &AssistantReceipt,
) -> Result<(&'static str, Value), ErrorCode> {
    if !valid_token(id) {
        return Err(ErrorCode::InvalidRequest);
    }
    let (operation, outcome) = match receipt {
        AssistantReceipt::Screen { opened } => {
            let status = if *opened { "opened" } else { "unavailable" };
            return Ok(("ack", json!({ "id": id, "status": status })));
        }
        AssistantReceipt::Settings { outcome } => ("settings_ack", outcome),
        AssistantReceipt::Tools { outcome } => ("tools_ack", outcome),
    };
    let failed = |error: Value| json!({ "status": "failed", "error": error });
    let result = match outcome {
        AssistantOutcome::Result { result } => json!(result),
        AssistantOutcome::Blocked { reason } => failed(json!(reason)),
        AssistantOutcome::Denied => failed(json!("device_permission")),
        AssistantOutcome::Unverified => failed(json!("unverified")),
    };
    Ok((operation, json!({ "id": id, "result": result })))
}

/// A request this version cannot read stays with the relay until it expires.
fn command(value: Option<Value>) -> Option<Box<AssistantCommand>> {
    let command: AssistantCommand = serde_json::from_value(value?).ok()?;
    valid_token(&command.id).then(|| Box::new(command))
}

#[derive(Deserialize)]
struct Waiting {
    id: String,
}

#[derive(Deserialize)]
struct Screen {
    id: String,
    name: String,
    status: String,
    expires_at: u64,
}

#[derive(Deserialize)]
struct Polled {
    command: Option<Screen>,
    settings_command: Option<Value>,
    tools_command: Option<Value>,
    drive_command: Option<Waiting>,
    speed_read: Option<Waiting>,
}

fn polled(bytes: &[u8]) -> Option<Polled> {
    let value: Value = serde_json::from_slice(bytes).ok()?;
    serde_json::from_value(value.is_object().then_some(value)?).ok()
}

// The bridge decides expiry, including when a pending browser lease is renewed.
fn valid_time(ms: u64) -> bool {
    (1..=9_007_199_254_740_991).contains(&ms)
}

// Deserialize only the fields needed for pairing. Extra fields such as pairing_code
// and inspect.command must never appear in the browser-facing response.
#[derive(Deserialize)]
struct Created {
    browser_token: String,
    expires_at: u64,
}

#[derive(Deserialize)]
struct Code {
    account_code: String,
    expires_at: u64,
}

#[derive(Deserialize)]
struct Inspection {
    label: String,
    connected: bool,
    account_linked: bool,
    expires_at: serde_json::Value,
}

#[derive(Deserialize)]
struct Disconnect {
    disconnected: bool,
}

fn decode(input: AssistantRequest, bytes: &[u8]) -> Option<AssistantReply> {
    // Serde also accepts positional arrays for structs; the bridge only sends objects.
    if bytes.iter().copied().find(|b| !b.is_ascii_whitespace()) != Some(b'{') {
        return None;
    }
    match input {
        AssistantRequest::Create => {
            let Created {
                browser_token,
                expires_at,
            } = serde_json::from_slice(bytes).ok()?;
            (valid_token(&browser_token) && valid_time(expires_at)).then_some(
                AssistantReply::Created {
                    browser_token,
                    expires_at,
                },
            )
        }
        AssistantRequest::Code { .. } => {
            let Code {
                account_code,
                expires_at,
            } = serde_json::from_slice(bytes).ok()?;
            (account_code.len() == 20
                && account_code
                    .bytes()
                    .all(|b| b.is_ascii_digit() || matches!(b, b'A'..=b'F'))
                && valid_time(expires_at))
            .then_some(AssistantReply::Code {
                account_code,
                expires_at,
            })
        }
        AssistantRequest::Inspect { .. } => {
            let Inspection {
                label,
                connected,
                account_linked,
                expires_at,
            } = serde_json::from_slice(bytes).ok()?;
            if label.trim().is_empty()
                || label.encode_utf16().count() > 80
                || label.chars().any(char::is_control)
            {
                return None;
            }
            match (connected, account_linked) {
                (true, true) if expires_at.is_null() => Some(AssistantReply::Linked { label }),
                (true, false) if expires_at.is_null() => Some(AssistantReply::Screen { label }),
                (false, false) => {
                    let expires_at = expires_at.as_u64().filter(|ms| valid_time(*ms))?;
                    Some(AssistantReply::Pending { label, expires_at })
                }
                _ => None,
            }
        }
        AssistantRequest::Disconnect { .. } => {
            let ack: Disconnect = serde_json::from_slice(bytes).ok()?;
            ack.disconnected.then_some(AssistantReply::Disconnected)
        }
        AssistantRequest::Acknowledge { .. } => Some(AssistantReply::Acknowledged),
        AssistantRequest::Poll { .. } => None,
    }
}

#[cfg(test)]
mod tests;
