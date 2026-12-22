//! Only the supervised collector opens msgq. The HTTP process consumes its
//! bounded projections over a private local stream, independently of the UI.
use super::{
    NaviHub,
    media::Pipeline,
    session::{Demand, FRESH},
};
use carrot_platform::Params;
use rustix::time::{ClockId, clock_gettime};
use serde_json::{Value, json};
use std::{io, sync::Arc, time::Duration};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt},
    net::{UnixListener, UnixStream},
    sync::watch,
};

impl NaviHub {
    pub fn from_collector(
        listener: UnixListener,
        params: Params,
    ) -> (Self, impl Future<Output = io::Result<()>>) {
        let (hub, mut demand) = NaviHub::new();
        let service = hub.clone();
        let params = Arc::new(params);
        let run = async move {
            loop {
                let (stream, _) = listener.accept().await?;
                let _ = process(&service, stream, &mut demand, params.clone()).await;
                service.source(false, false);
                let root = params.clone();
                let _ = tokio::task::spawn_blocking(move || root.set_navi_hud_profile(false)).await;
            }
        };
        (hub, run)
    }
}

async fn process(
    hub: &NaviHub,
    stream: UnixStream,
    demand: &mut watch::Receiver<Demand>,
    params: Arc<Params>,
) -> io::Result<()> {
    let (mut read, mut write) = stream.into_split();
    let view = demand.clone();
    let (requests, mut bootstrap) = watch::channel(());
    let controls = async {
        let mut profile = None;
        let mut current = 0;
        let mut attached = false;
        let mut last_media = None;
        let mut request = false;
        loop {
            let target = *demand.borrow_and_update();
            let root = params.clone();
            let (allowed, active) = tokio::task::spawn_blocking(move || {
                let allowed = root.navi_stream_allowed();
                let active = target.profile && allowed;
                if profile != Some(active) {
                    root.set_navi_hud_profile(active)
                        .map_err(|_| io::Error::other("navigation profile"))?;
                }
                if allowed && request && target.media.is_some() {
                    let _ = root.request_navi_bootstrap();
                }
                Ok::<_, io::Error>((allowed, active))
            })
            .await??;
            hub.source(true, allowed);
            profile = Some(active);
            let next = if !allowed || !target.state {
                0
            } else if target.media.is_some() {
                2
            } else {
                1
            };
            if next != current {
                write.write_u8(next).await?;
                current = next;
                attached = false;
            }
            // Wait for attachment before asking the producer for SPS/PPS and
            // current overlays. An already attached handoff needs a new request too.
            request = attached && target.media.is_some() && last_media != target.media;
            last_media = target.media;
            if request {
                continue;
            }
            let poll = if current == 0 {
                Duration::from_secs(1)
            } else {
                Duration::from_millis(100)
            };
            tokio::select! {
                result = demand.changed() => {
                    if result.is_err() { return Ok(()); }
                }
                result = bootstrap.changed() => {
                    if result.is_err() { return Ok(()); }
                    attached = current == 2;
                    request = attached;
                }
                _ = tokio::time::sleep(poll) => {}
            }
        }
    };
    let frames = async {
        let mut media = Pipeline::default();
        let mut metadata = Vec::new();
        let mut payload = Vec::new();
        loop {
            let len = read.read_u32().await? as usize;
            let size = read.read_u32().await? as usize;
            if len == 0
                || len > cereal_bridge::MAX_FRAME_BYTES
                || size > cereal_bridge::MAX_NAVI_MEDIA_BYTES
            {
                return Err(io::ErrorKind::InvalidData.into());
            }
            metadata.resize(len, 0);
            payload.resize(size, 0);
            read.read_exact(&mut metadata).await?;
            read.read_exact(&mut payload).await?;
            let mut data: Value = serde_json::from_slice(&metadata)?;
            if data["type"] == "subscribed" && size == 0 {
                requests.send_replace(());
                continue;
            }
            let Some(stamp) = data["logMonoTime"].as_u64() else {
                continue;
            };
            let now = clock_gettime(ClockId::Boottime);
            let boot = now.tv_sec as u64 * 1_000_000_000 + now.tv_nsec as u64;
            let Some(age) = boot.checked_sub(stamp) else {
                continue;
            };
            let elapsed = Duration::from_nanos(age);
            if elapsed >= FRESH || data["version"] != 1 {
                continue;
            }
            data.as_object_mut().unwrap().remove("logMonoTime");
            let wanted = *view.borrow();
            if !wanted.state {
                continue;
            }
            if data["type"] == "carrotNaviState"
                && size == 0
                && data["state"]["connected"].is_boolean()
            {
                if data["state"]["connected"] == false {
                    media = Pipeline::default();
                }
                data["ageMs"] = json!(elapsed.as_millis() as u64);
                hub.state(data);
            } else if data["type"] == "carrotNaviMedia" {
                media.receive(hub, wanted, data, &payload);
            }
        }
    };
    tokio::select! {
        result = controls => result,
        result = frames => result,
    }
}
