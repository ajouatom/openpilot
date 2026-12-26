//! One attempt per request. The caller owns retry and job state.
use carrot_platform::dashcam::{UploadFile, valid_segment};
use serde::Deserialize;
use serde_json::Value;
use std::io::{self, Read};
use std::time::Duration;
use ureq::{
    Agent, Body, SendBody,
    http::{HeaderValue, Response, Uri, header},
};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum Error {
    Canceled,
    Source,
    /// The receiver no longer accepts this session.
    Refused,
    /// No HTTP answer at all, so the network may be gone.
    Offline,
    Transport,
    Receipt,
}

pub(super) fn normalize(value: &str) -> Option<String> {
    let value = value.trim().trim_end_matches('/');
    if value.contains(['?', '#', '\\']) {
        return None;
    }
    let uri: Uri = value.parse().ok()?;
    let authority = uri.authority()?.as_str();
    let host = uri.host()?;
    if !matches!(uri.scheme_str(), Some("http" | "https"))
        || authority.contains('@')
        || host.is_empty()
        || (authority != host && !matches!(uri.port_u16(), Some(1..)))
        || uri.path().split('/').any(|part| matches!(part, "." | ".."))
    {
        return None;
    }
    if host.starts_with('[') {
        host.strip_prefix('[')?
            .strip_suffix(']')?
            .parse::<std::net::Ipv6Addr>()
            .ok()?;
    } else if host
        .strip_suffix('.')
        .unwrap_or(host)
        .split('.')
        .any(|label| {
            label.is_empty()
                || label.len() > 63
                || label.starts_with('-')
                || label.ends_with('-')
                || !label
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || c == b'-')
        })
    {
        return None;
    }
    let mut path = uri.path().bytes();
    while let Some(byte) = path.next() {
        if byte == b'%' && !(path.next()?.is_ascii_hexdigit() && path.next()?.is_ascii_hexdigit()) {
            return None;
        }
    }
    Some(value.to_owned())
}

fn bearer(token: &str) -> Result<HeaderValue, Error> {
    if token.is_empty() || !token.bytes().all(|c| c.is_ascii_graphic()) {
        return Err(Error::Receipt);
    }
    let mut value =
        HeaderValue::from_str(&format!("Bearer {token}")).map_err(|_| Error::Receipt)?;
    value.set_sensitive(true);
    Ok(value)
}

#[derive(Deserialize)]
struct Receipt {
    ok: bool,
    token: Option<String>,
    size: Option<u64>,
}

fn failure(error: ureq::Error) -> Error {
    match error {
        ureq::Error::BodyExceedsLimit(_) => Error::Receipt,
        ureq::Error::StatusCode(401 | 403) => Error::Refused,
        ureq::Error::StatusCode(_) => Error::Transport,
        _ => Error::Offline,
    }
}

fn response_bytes(mut response: Response<Body>) -> Result<Vec<u8>, Error> {
    if !response.status().is_success() {
        return Err(Error::Transport);
    }
    response
        .body_mut()
        .with_config()
        .limit(16 * 1024)
        .read_to_vec()
        .map_err(failure)
}

fn receipt(response: Response<Body>) -> Result<Receipt, Error> {
    let bytes = response_bytes(response)?;
    let ack: Receipt = serde_json::from_slice(&bytes).map_err(|_| Error::Receipt)?;
    if !ack.ok {
        return Err(Error::Receipt);
    }
    Ok(ack)
}

fn tmux_receipt(response: Response<Body>, expected: usize) -> Result<(), Error> {
    #[derive(Deserialize)]
    struct TmuxReceipt {
        ok: bool,
        files: usize,
        size: usize,
    }
    if response.status() != 200 {
        return Err(Error::Receipt);
    }
    let bytes = response_bytes(response)?;
    let ack: TmuxReceipt = serde_json::from_slice(&bytes).map_err(|_| Error::Receipt)?;
    if !ack.ok || ack.files != 1 || ack.size != expected {
        return Err(Error::Receipt);
    }
    Ok(())
}

pub(super) struct Client {
    agent: Agent,
    api: String,
    auth: Option<HeaderValue>,
    /// A credential from the host, not a session the receiver issued.
    managed: bool,
    meta: Value,
    device: String,
}

impl Client {
    pub(super) fn valid_id(id: &str) -> bool {
        (8..=64).contains(&id.len())
            && id
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
    }

    pub(super) fn new(base: &str, token: Option<&str>, mut meta: Value) -> Result<Self, Error> {
        let base = normalize(base).ok_or(Error::Transport)?;
        let device = meta["deviceId"]
            .as_str()
            .filter(|id| Self::valid_id(id))
            .ok_or(Error::Source)?
            .to_owned();
        for value in meta.as_object_mut().ok_or(Error::Source)?.values_mut() {
            *value = Value::String(
                value
                    .as_str()
                    .unwrap_or_default()
                    .chars()
                    .take(160)
                    .collect(),
            );
        }
        let auth = token
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(bearer)
            .transpose()?;
        let agent = Agent::config_builder()
            .proxy(None)
            .max_redirects(0)
            .timeout_global(Some(Duration::from_secs(12)))
            .timeout_connect(Some(Duration::from_secs(20)))
            .timeout_per_write(Some(Duration::from_secs(20)))
            .timeout_per_read(Some(Duration::from_secs(180)))
            .output_buffer_size(64 * 1024)
            .build()
            .into();
        Ok(Self {
            agent,
            api: format!("{base}/api/v1"),
            managed: auth.is_some(),
            auth,
            meta,
            device,
        })
    }

    fn session(&self, purpose: &str) -> Result<HeaderValue, Error> {
        let mut payload = self.meta.clone();
        payload["purpose"] = Value::from(purpose);
        let body = serde_json::to_vec(&payload).map_err(|_| Error::Source)?;
        if body.len() > 16 * 1024 {
            return Err(Error::Source);
        }
        let response = self
            .agent
            .post(format!("{}/session", self.api))
            .header(header::CONTENT_TYPE, "application/json")
            .send(body)
            .map_err(failure)?;
        let token = receipt(response)?.token.ok_or(Error::Receipt)?;
        bearer(token.trim())
    }

    pub(super) fn test(&mut self) -> Result<(), Error> {
        let mut request = self.agent.get(format!("{}/health", self.api));
        if let Some(auth) = &self.auth {
            request = request.header(header::AUTHORIZATION, auth.clone());
        }
        let response = request.call().map_err(|_| Error::Transport)?;
        if response.status() != 200 {
            return Err(Error::Transport);
        }
        receipt(response)?;
        if self.auth.is_none() {
            self.session("test")?;
        }
        Ok(())
    }

    pub(super) fn start(&mut self) -> Result<(), Error> {
        if self.auth.is_none() {
            self.renew()?;
        }
        Ok(())
    }

    /// The receiver ties a session to an address and a lifetime. A batch can
    /// outlive both, for example when the car moves from LTE to Wi-Fi.
    pub(super) fn renew(&mut self) -> Result<(), Error> {
        if self.managed {
            return Err(Error::Refused);
        }
        self.auth = Some(self.session("dashcam")?);
        Ok(())
    }

    /// Any HTTP answer shows that the network is back.
    pub(super) fn reachable(&self) -> bool {
        let answer = self
            .agent
            .get(format!("{}/health", self.api))
            .config()
            .timeout_global(Some(Duration::from_secs(5)))
            .build()
            .call();
        matches!(answer, Ok(_) | Err(ureq::Error::StatusCode(_)))
    }

    pub(super) fn send_tmux(self, content: &[u8]) -> Result<(), Error> {
        let auth = match &self.auth {
            Some(auth) => auth.clone(),
            None => self.session("tmux")?,
        };
        // The receiver counts all multipart fields in its size receipt.
        // Keep the reason in the session and send only the previewed file.
        let nonce = getrandom::u64().map_err(|_| Error::Source)?;
        let boundary = format!("tmux-{nonce:016x}");
        let mut body = format!(
            "--{boundary}\r\nContent-Disposition: form-data; name=\"files[0]\"; filename=\"tmux.log\"\r\n\
             Content-Type: text/plain\r\n\r\n"
        )
        .into_bytes();
        body.extend_from_slice(content);
        body.extend_from_slice(format!("\r\n--{boundary}--\r\n").as_bytes());
        let response = self
            .agent
            .post(format!("{}/tmux/upload", self.api))
            .config()
            .timeout_global(Some(Duration::from_secs(30)))
            .build()
            .header(header::AUTHORIZATION, auth)
            .header(
                header::CONTENT_TYPE,
                format!("multipart/form-data; boundary={boundary}"),
            )
            .send(body)
            .map_err(|_| Error::Transport)?;
        tmux_receipt(response, content.len())
    }

    pub(super) fn send(
        &self,
        segment: &str,
        file: &UploadFile,
        mut progress: impl FnMut(u64) -> bool,
    ) -> Result<(), Error> {
        let auth = self.auth.clone().ok_or(Error::Transport)?;
        if !valid_segment(segment) {
            return Err(Error::Source);
        }
        if !progress(0) {
            return Err(Error::Canceled);
        }
        let mut source = file
            .transfer()
            .map_err(|_| Error::Source)?
            .into_verified_reader();
        // A Content-Length of zero lets the HTTP library skip Read entirely.
        if file.size == 0 && source.read(&mut [0]).map_err(|_| Error::Source)? != 0 {
            return Err(Error::Source);
        }
        let mut input = UploadReader {
            source,
            progress,
            sent: 0,
            failure: None,
        };
        // Device, segment and catalog filenames are single unreserved URL components.
        let url = format!(
            "{}/upload/{}/{segment}/{}",
            self.api, self.device, file.name
        );
        let response = self
            .agent
            .put(url)
            .config()
            .timeout_global(Some(Duration::from_secs(1800)))
            .build()
            .header(header::AUTHORIZATION, auth)
            .header(header::CONTENT_TYPE, "application/octet-stream")
            .header(header::CONTENT_LENGTH, file.size)
            .header("X-File-Size", file.size)
            .send(SendBody::from_reader(&mut input));
        if let Some(failure) = input.failure {
            return Err(failure);
        }
        let ack = receipt(response.map_err(failure)?)?;
        if input.sent != file.size || ack.size != Some(file.size) {
            return Err(Error::Receipt);
        }
        Ok(())
    }

    pub(super) fn complete(&self, payload: &Value) -> Result<(), Error> {
        let auth = self.auth.clone().ok_or(Error::Transport)?;
        let body = serde_json::to_vec(payload).map_err(|_| Error::Source)?;
        if body.len() > 512 * 1024 {
            return Err(Error::Source);
        }
        let response = self
            .agent
            .post(format!("{}/complete", self.api))
            .header(header::AUTHORIZATION, auth)
            .header(header::CONTENT_TYPE, "application/json")
            .send(body)
            .map_err(failure)?;
        receipt(response)?;
        Ok(())
    }
}

// ureq drives this reader under socket backpressure. Preserve the source of
// local failures separately from the transport's own I/O errors.
struct UploadReader<R, F> {
    source: R,
    progress: F,
    sent: u64,
    failure: Option<Error>,
}

impl<R: Read, F: FnMut(u64) -> bool> Read for UploadReader<R, F> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let count = self
            .source
            .read(buf)
            .inspect_err(|_| self.failure = Some(Error::Source))?;
        self.sent += count as u64;
        if count > 0 && !(self.progress)(self.sent) {
            self.failure = Some(Error::Canceled);
            return Err(io::ErrorKind::ConnectionAborted.into());
        }
        Ok(count)
    }
}

#[cfg(test)]
mod tests;
