//! Host-configured registration. Only the last outcome crosses the HTTP boundary.
use carrot_platform::{Params, ReadError};
use carrot_protocol::lifecycle::HeartbeatStatus;
use serde::Serialize;
use std::{
    net::Ipv4Addr,
    sync::Mutex,
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use ureq::{Agent, http::Uri};

const TIMEOUT: Duration = Duration::from_millis(3500);
const RESPONSE_LIMIT: u64 = 16 * 1024;

pub struct Heartbeat {
    agent: Agent,
    endpoint: Uri,
    token: String,
    port: u16,
    last: Mutex<Option<(bool, u64)>>,
}

#[derive(Serialize)]
struct Registration<'a> {
    github_id: Option<String>,
    token: &'a str,
    local_ip: Ipv4Addr,
    port: u16,
    version: Option<String>,
    is_onroad: bool,
    ts: u64,
}

fn epoch() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs()
}

impl Heartbeat {
    pub fn new(endpoint: String, token: String, port: u16) -> Result<Self, &'static str> {
        const INVALID: &str = "invalid heartbeat configuration";
        if port == 0
            || !(1..=1024).contains(&token.len())
            || !token.bytes().all(|b| b.is_ascii_graphic())
            || endpoint.len() > 2048
            || endpoint.contains(['?', '#', '\\'])
        {
            return Err(INVALID);
        }
        let endpoint: Uri = endpoint.parse().map_err(|_| INVALID)?;
        let host = endpoint.host().ok_or(INVALID)?;
        let authority = endpoint.authority().ok_or(INVALID)?.as_str();
        // Plain HTTP is restricted to numeric loopback fixtures, never DNS names.
        let loopback = host == "[::1]" || host.parse::<Ipv4Addr>().is_ok_and(|ip| ip.is_loopback());
        if host.is_empty()
            || authority.contains('@')
            || (authority != host && !matches!(endpoint.port_u16(), Some(1..)))
            || !(endpoint.scheme_str() == Some("https")
                || (endpoint.scheme_str() == Some("http") && loopback))
        {
            return Err(INVALID);
        }
        let agent = Agent::config_builder()
            .proxy(None)
            .max_redirects(0)
            .timeout_global(Some(TIMEOUT))
            .build()
            .into();
        Ok(Self {
            agent,
            endpoint,
            token,
            port,
            last: Mutex::new(None),
        })
    }

    /// Called by the host's blocking worker. Never hold the status lock during I/O.
    pub fn tick(&self, params: &Params, local_ip: Option<String>) {
        let ok = self.send(params, local_ip).is_some();
        *self.last.lock().unwrap_or_else(|e| e.into_inner()) = Some((ok, epoch()));
    }

    fn send(&self, params: &Params, local_ip: Option<String>) -> Option<()> {
        let version = match params.system_text("Version") {
            Err(ReadError::MissingKey) => None,
            value => value.ok()?,
        };
        let body = serde_json::to_vec(&Registration {
            github_id: params.github_username().ok()?,
            token: &self.token,
            local_ip: local_ip
                .and_then(|ip| ip.parse().ok())
                .unwrap_or(Ipv4Addr::UNSPECIFIED),
            port: self.port,
            version,
            is_onroad: params.obd_onroad().ok()?,
            ts: epoch(),
        })
        .ok()?;
        let mut response = self
            .agent
            .post(self.endpoint.clone())
            .header("Content-Type", "application/json")
            .send(&body)
            .ok()?;
        if !response.status().is_success() {
            return None;
        }
        response
            .body_mut()
            .with_config()
            .limit(RESPONSE_LIMIT)
            .read_to_vec()
            .ok()?;
        Some(())
    }

    pub fn status(&self) -> HeartbeatStatus {
        let last = *self.last.lock().unwrap_or_else(|e| e.into_inner());
        HeartbeatStatus {
            ok: last.map(|(ok, _)| ok),
            checked_at: last.map(|(_, ts)| ts),
        }
    }
}

#[cfg(test)]
mod tests;
