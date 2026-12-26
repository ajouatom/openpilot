use super::{Bytes, IntoResponse, Method, Response, StatusCode, header, problem, unavailable};
use axum::http::HeaderValue;
use carrot_platform::transfer::{Transfer, TransferError};
use std::{
    io::{self, ErrorKind, Read},
    sync::Arc,
    time::{Duration, Instant},
};
use tokio::sync::{Semaphore, oneshot};

const MAX_RESPONSE: usize = 4 * 1024 * 1024;
const CONNECT: Duration = Duration::from_secs(1);

#[derive(Clone)]
pub struct VisionRelay {
    port: u16,
    slots: Arc<Semaphore>,
    pub(super) timeout: Duration,
}

impl VisionRelay {
    pub fn local() -> Self {
        Self::loopback(8082)
    }

    /// The host may select a disposable loopback port for isolated comparison.
    pub fn loopback(port: u16) -> Self {
        Self {
            port,
            slots: Arc::new(Semaphore::new(4)),
            timeout: Duration::from_secs(5),
        }
    }

    pub(super) async fn forward(self, method: Method, path: &'static str, body: Bytes) -> Response {
        // A disconnected browser cannot free the permit while its blocking
        // read is still in flight. Do not queue more work behind slow cameras.
        let Ok(slot) = self.slots.try_acquire_owned() else {
            return unavailable();
        };
        let (reply, receive) = oneshot::channel();
        let deadline = Instant::now() + self.timeout;
        tokio::task::spawn_blocking(move || {
            let _slot = slot;
            if reply.is_closed() || Instant::now() >= deadline {
                return;
            }
            let url = format!("http://127.0.0.1:{}/api/{path}", self.port);
            let result = exchange(&url, method, body, deadline, &reply);
            let _ = reply.send(result.unwrap_or_else(transport_error));
        });
        match tokio::time::timeout_at(deadline.into(), receive).await {
            Ok(Ok(response)) => response,
            Ok(Err(_)) if Instant::now() < deadline => unavailable(),
            _ => timeout(),
        }
    }
}

fn exchange(
    url: &str,
    method: Method,
    body: Bytes,
    deadline: Instant,
    reply: &oneshot::Sender<Response>,
) -> Result<Response, ureq::Error> {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .proxy(None)
        .max_redirects(0)
        .http_status_as_error(false)
        .timeout_connect(Some(CONNECT))
        .timeout_global(Some(deadline.saturating_duration_since(Instant::now())))
        .build()
        .into();
    let mut upstream = match method {
        Method::GET => agent.get(url).call()?,
        Method::POST => agent
            .post(url)
            .header(header::CONTENT_TYPE, "application/json")
            .send(body.as_ref())?,
        Method::DELETE => agent.delete(url).call()?,
        _ => return Ok(StatusCode::METHOD_NOT_ALLOWED.into_response()),
    };
    let status = upstream.status();
    let declared = upstream.body().content_length();
    if status.is_redirection() {
        return Ok(bad_response());
    }
    let content_type = upstream
        .headers()
        .get(header::CONTENT_TYPE)
        .cloned()
        .unwrap_or_else(|| HeaderValue::from_static("application/octet-stream"));
    let mut bytes = Vec::new();
    let mut reader = upstream.body_mut().as_reader();
    if let Some(total) = declared {
        let result = Transfer::incoming(FramedBody(reader), total, MAX_RESPONSE as u64).and_then(
            |transfer| {
                bytes.reserve_exact(total as usize);
                transfer.copy_to(&mut bytes, |_| !reply.is_closed())
            },
        );
        if let Err(error) = result {
            return Ok(match error {
                TransferError::Io(ErrorKind::TimedOut) => timeout(),
                TransferError::TooLarge | TransferError::LengthMismatch => bad_response(),
                _ => unavailable(),
            });
        }
    } else {
        // A chunked or close-delimited body has no length for Transfer to verify.
        let mut chunk = [0; 64 * 1024];
        while !reply.is_closed() {
            let count = reader.read(&mut chunk)?;
            if count == 0 {
                break;
            }
            if bytes.len() + count > MAX_RESPONSE {
                return Ok(bad_response());
            }
            bytes.extend_from_slice(&chunk[..count]);
        }
    }
    // Preserve the service's own errors (including 503 while waiting for
    // a frame). No upstream cookies, cache policy or redirect headers escape.
    Ok((status, [(header::CONTENT_TYPE, content_type)], bytes).into_response())
}

// Transfer retains only ErrorKind. Unwrap ureq timeouts before that conversion.
struct FramedBody<R>(R);

impl<R: Read> Read for FramedBody<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.0
            .read(buf)
            .map_err(|error| match ureq::Error::from(error) {
                ureq::Error::Timeout(_) => ErrorKind::TimedOut.into(),
                other => other.into_io(),
            })
    }
}

fn transport_error(error: ureq::Error) -> Response {
    match error {
        ureq::Error::Timeout(ureq::Timeout::Connect) => unavailable(),
        ureq::Error::Timeout(_) => timeout(),
        ureq::Error::Io(error) if error.kind() == ErrorKind::TimedOut => timeout(),
        ureq::Error::RedirectFailed | ureq::Error::TooManyRedirects => bad_response(),
        _ => unavailable(),
    }
}

fn timeout() -> Response {
    problem(StatusCode::GATEWAY_TIMEOUT, "vision_timeout")
}

fn bad_response() -> Response {
    problem(StatusCode::BAD_GATEWAY, "vision_bad_response")
}
