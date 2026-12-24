use std::{
    io::ErrorKind,
    sync::Arc,
    time::{Duration, Instant},
};
use tokio::sync::{Semaphore, oneshot};

const LIMIT: usize = 64 * 1024;
const TIMEOUT: Duration = Duration::from_secs(8);
const FILENAME: &str = "vision.json";

/// Only the trusted host configures a target. The URL contains a secret.
#[derive(Clone)]
pub struct ReportTarget {
    url: Arc<str>,
    slot: Arc<Semaphore>,
}

pub(crate) enum DeliveryError {
    Busy,
    Failed,
    Timeout,
}

impl ReportTarget {
    pub fn discord(webhook: &str) -> Option<Self> {
        let url = webhook
            .strip_suffix("?wait=true")
            .or_else(|| webhook.strip_suffix("?wait=false"))
            .unwrap_or(webhook);
        let path = url.strip_prefix("https://discord.com/api/")?;
        let (id, token) = path
            .strip_prefix("webhooks/")
            .or_else(|| path.strip_prefix("v10/webhooks/"))?
            .split_once('/')?;
        if !decimal(id)
            || token.is_empty()
            || !token
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
            || matches!(token, "." | "..")
        {
            return None;
        }
        Some(Self::new(format!("{url}?wait=true")))
    }

    /// Isolated integration tests supply a disposable loopback port.
    pub fn loopback(port: u16) -> Self {
        Self::new(format!("http://127.0.0.1:{port}/report?wait=true"))
    }

    fn new(url: String) -> Self {
        Self {
            url: url.into(),
            slot: Arc::new(Semaphore::new(1)),
        }
    }

    pub(crate) async fn send(&self, report: Vec<u8>) -> Result<(), DeliveryError> {
        if report.is_empty() || report.len() > LIMIT {
            return Err(DeliveryError::Failed);
        }
        let slot = self
            .slot
            .clone()
            .try_acquire_owned()
            .map_err(|_| DeliveryError::Busy)?;
        let url = self.url.clone();
        let deadline = Instant::now() + TIMEOUT;
        let (reply, receive) = oneshot::channel();
        // A disconnect or deadline must not free the slot while a POST is still in flight.
        tokio::task::spawn_blocking(move || {
            if !reply.is_closed() {
                let result = post(&url, &report, deadline);
                drop(slot);
                let _ = reply.send(result);
            }
        });
        tokio::time::timeout_at(deadline.into(), receive)
            .await
            .map_err(|_| DeliveryError::Timeout)?
            .map_err(|_| DeliveryError::Failed)?
    }
}

fn post(url: &str, report: &[u8], deadline: Instant) -> Result<(), DeliveryError> {
    let nonce = getrandom::u64().map_err(|_| DeliveryError::Failed)?;
    let boundary = format!("vision-{nonce:016x}");
    let mut body = format!(
        "--{boundary}\r\nContent-Disposition: form-data; name=\"payload_json\"\r\n\
         Content-Type: application/json\r\n\r\n\
         {{\"allowed_mentions\":{{\"parse\":[]}},\"attachments\":[{{\"id\":0,\"filename\":\"{FILENAME}\"}}]}}\r\n\
         --{boundary}\r\nContent-Disposition: form-data; name=\"files[0]\"; filename=\"{FILENAME}\"\r\n\
         Content-Type: application/json\r\n\r\n"
    )
    .into_bytes();
    body.extend_from_slice(report);
    body.extend_from_slice(format!("\r\n--{boundary}--\r\n").as_bytes());

    let remaining = deadline
        .checked_duration_since(Instant::now())
        .ok_or(DeliveryError::Timeout)?;
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .proxy(None)
        .max_redirects(0)
        .timeout_global(Some(remaining))
        .build()
        .into();
    let mut response = agent
        .post(url)
        .header(
            "Content-Type",
            format!("multipart/form-data; boundary={boundary}"),
        )
        .send(&body)
        .map_err(transport_error)?;
    if response.status() != 200 {
        return Err(DeliveryError::Failed);
    }
    let bytes = response
        .body_mut()
        .with_config()
        .limit(LIMIT as u64)
        .read_to_vec()
        .map_err(transport_error)?;
    receipt(&bytes)
}

fn transport_error(error: ureq::Error) -> DeliveryError {
    match error {
        ureq::Error::Timeout(_) => DeliveryError::Timeout,
        ureq::Error::Io(e) if e.kind() == ErrorKind::TimedOut => DeliveryError::Timeout,
        _ => DeliveryError::Failed,
    }
}

fn decimal(id: &str) -> bool {
    !id.is_empty() && id.bytes().all(|b| b.is_ascii_digit())
}

fn receipt(bytes: &[u8]) -> Result<(), DeliveryError> {
    #[derive(serde::Deserialize)]
    struct Message {
        id: String,
        attachments: [Attachment; 1],
    }
    #[derive(serde::Deserialize)]
    struct Attachment {
        id: String,
        filename: String,
    }
    let message: Message = serde_json::from_slice(bytes).map_err(|_| DeliveryError::Failed)?;
    let [file] = message.attachments;
    if decimal(&message.id) && decimal(&file.id) && file.filename == FILENAME {
        Ok(())
    } else {
        Err(DeliveryError::Failed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn target_is_pinned_and_requires_confirmation() {
        let base = "https://discord.com/api/webhooks/123/test_only";
        let target = ReportTarget::discord(&format!("{base}?wait=false")).unwrap();
        assert!(target.url.ends_with("?wait=true"));
        for bad in [
            "https://discord.com@localhost/api/webhooks/123/test_only",
            "http://discord.com/api/webhooks/123/test_only",
            "https://discord.com/api/webhooks/123/..",
            "https://discord.com/api/webhooks/123/test_only?other=1",
        ] {
            assert!(ReportTarget::discord(bad).is_none());
        }
    }

    #[test]
    fn requires_message_and_attachment_receipt() {
        assert!(
            receipt(br#"{"id":"1","attachments":[{"id":"2","filename":"vision.json"}]}"#).is_ok()
        );
        for bad in [
            r#"{"id":"1","attachments":[]}"#,
            r#"{"id":"","attachments":[{"id":"2","filename":"vision.json"}]}"#,
            r#"{"id":"1","attachments":[{"id":"x","filename":"vision.json"}]}"#,
            r#"{"id":"1","attachments":[{"id":"2","filename":"other.json"}]}"#,
        ] {
            assert!(receipt(bad.as_bytes()).is_err());
        }
    }
}
