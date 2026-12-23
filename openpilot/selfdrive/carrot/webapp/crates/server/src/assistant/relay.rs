//! Account pairing against the host's isolated bridge. Never poll for commands.
use super::valid_token;
use carrot_protocol::{
    ErrorCode,
    assistant::{AssistantReply, AssistantRequest},
};
use serde::Deserialize;
use std::time::Duration;
use ureq::{
    Agent,
    http::{HeaderValue, StatusCode, uri::Authority},
};

const RESPONSE_LIMIT: u64 = 4096;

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
        let (operation, token) = match &input {
            AssistantRequest::Create => ("create", None),
            AssistantRequest::Code { browser_token } => ("account_code", Some(browser_token)),
            AssistantRequest::Inspect { browser_token } => ("inspect", Some(browser_token)),
            AssistantRequest::Disconnect { browser_token, .. } => {
                ("disconnect", Some(browser_token))
            }
        };
        let mut request = self
            .agent
            .post(format!("http://127.0.0.1:{}/bridge/{operation}", self.port))
            .header("Origin", origin)
            .header("Content-Type", "application/json");
        // Local credentials never cross this boundary.
        let body = if let Some(token) = token {
            if !valid_token(token) {
                return Err(ErrorCode::InvalidRequest);
            }
            let mut bearer = HeaderValue::from_str(&format!("Bearer {token}"))
                .map_err(|_| ErrorCode::InvalidRequest)?;
            bearer.set_sensitive(true);
            request = request.header("Authorization", bearer);
            "{}".to_owned()
        } else {
            serde_json::json!({ "label": label }).to_string()
        };
        let mut response = request.send(body).map_err(|_| ErrorCode::Unavailable)?;
        match response.status() {
            StatusCode::OK if response.body().mime_type() == Some("application/json") => {}
            StatusCode::UNAUTHORIZED if token.is_some() => {
                return Ok(match input {
                    AssistantRequest::Disconnect { .. } => AssistantReply::Disconnected,
                    _ => AssistantReply::Expired,
                });
            }
            StatusCode::FORBIDDEN => return Err(ErrorCode::Forbidden),
            _ => return Err(ErrorCode::Unavailable),
        }
        let bytes = response
            .body_mut()
            .with_config()
            .limit(RESPONSE_LIMIT)
            .read_to_vec()
            .map_err(|_| ErrorCode::Unavailable)?;
        decode(input, &bytes).ok_or(ErrorCode::Unavailable)
    }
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
    }
}

#[cfg(test)]
mod tests;
