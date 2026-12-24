use super::{DriveStreamAnswer, DriveStreamOffer, MAX_SIGNAL, StatusCode, valid_sdp};
use carrot_protocol::drive::DriveStreamAnswerType;
use serde::Deserialize;
use std::{
    io::ErrorKind,
    sync::Arc,
    time::{Duration, Instant},
};
use tokio::sync::{Semaphore, oneshot};

#[derive(Clone)]
pub struct DriveRelay {
    port: u16,
    slots: Arc<Semaphore>,
}

impl DriveRelay {
    pub(crate) fn port(&self) -> u16 {
        self.port
    }

    pub fn local() -> Self {
        Self::loopback(5001)
    }

    /// A trusted PC host may substitute its isolated daemon on a disposable port.
    pub fn loopback(port: u16) -> Self {
        Self {
            port,
            slots: Arc::new(Semaphore::new(2)),
        }
    }

    pub(super) async fn negotiate(
        self,
        offer: DriveStreamOffer,
    ) -> Result<DriveStreamAnswer, StatusCode> {
        let slot = self
            .slots
            .try_acquire_owned()
            .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?;
        // The peer may spend five seconds gathering ICE candidates before answering.
        let deadline = Instant::now() + Duration::from_secs(8);
        let (reply, receive) = oneshot::channel();
        tokio::task::spawn_blocking(move || {
            // Hold capacity through the actual exchange even if the browser leaves.
            let _slot = slot;
            if !reply.is_closed() && Instant::now() < deadline {
                let _ = reply.send(exchange(self.port, offer, deadline));
            }
        });
        match tokio::time::timeout_at(deadline.into(), receive).await {
            Ok(Ok(result)) => result,
            Ok(Err(_)) if Instant::now() < deadline => Err(StatusCode::SERVICE_UNAVAILABLE),
            _ => Err(StatusCode::GATEWAY_TIMEOUT),
        }
    }
}

#[derive(Deserialize)]
struct Answer {
    sdp: String,
    #[serde(rename = "type")]
    kind: DriveStreamAnswerType,
    attempt_id: Option<String>,
}

fn exchange(
    port: u16,
    offer: DriveStreamOffer,
    deadline: Instant,
) -> Result<DriveStreamAnswer, StatusCode> {
    let body = serde_json::json!({
        "sdp": offer.sdp,
        "cameras": ["road"],
        "bridge_services_in": [],
        "bridge_services_out": [],
        "carrot_state": true,
        "client_id": offer.device_id,
        "device_id": offer.device_id,
        "tab_id": offer.tab_id,
        "attempt_id": offer.attempt_id,
        "takeover": offer.takeover,
    });
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .proxy(None)
        .max_redirects(0)
        .http_status_as_error(false)
        .timeout_connect(Some(Duration::from_secs(1)))
        .timeout_global(Some(deadline.saturating_duration_since(Instant::now())))
        .build()
        .into();
    let mut response = agent
        .post(format!("http://127.0.0.1:{port}/stream"))
        .header("Content-Type", "application/json")
        .send(body.to_string())
        .map_err(transport_error)?;
    match response.status() {
        StatusCode::OK => {}
        status @ (StatusCode::CONFLICT
        | StatusCode::SERVICE_UNAVAILABLE
        | StatusCode::GATEWAY_TIMEOUT) => return Err(status),
        _ => return Err(StatusCode::BAD_GATEWAY),
    }
    if response.body().mime_type() != Some("application/json") {
        return Err(StatusCode::BAD_GATEWAY);
    }
    let bytes = response
        .body_mut()
        .with_config()
        .limit(MAX_SIGNAL as u64)
        .read_to_vec()
        .map_err(transport_error)?;
    let answer: Answer = serde_json::from_slice(&bytes).map_err(|_| StatusCode::BAD_GATEWAY)?;
    if !valid_sdp(&answer.sdp, "a=sendonly")
        || answer.attempt_id.is_some_and(|id| id != offer.attempt_id)
    {
        return Err(StatusCode::BAD_GATEWAY);
    }
    Ok(DriveStreamAnswer {
        sdp: answer.sdp,
        kind: answer.kind,
        attempt_id: offer.attempt_id,
    })
}

fn transport_error(error: ureq::Error) -> StatusCode {
    match error {
        ureq::Error::ConnectionFailed => StatusCode::SERVICE_UNAVAILABLE,
        ureq::Error::Timeout(_) => StatusCode::GATEWAY_TIMEOUT,
        ureq::Error::Io(error) if error.kind() == ErrorKind::TimedOut => {
            StatusCode::GATEWAY_TIMEOUT
        }
        ureq::Error::Io(error) if error.kind() == ErrorKind::ConnectionRefused => {
            StatusCode::SERVICE_UNAVAILABLE
        }
        _ => StatusCode::BAD_GATEWAY,
    }
}
