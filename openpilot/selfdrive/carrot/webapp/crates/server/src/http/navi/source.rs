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
use std::{
    io,
    sync::{Arc, Mutex},
    time::Duration,
};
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
        let (keep_alive, stop) = watch::channel(false);
        let (hub, run) = Self::supervised(listener, params, stop);
        (hub, async move {
            let _keep_alive = keep_alive;
            run.await
        })
    }

    /// Signal true or drop the last sender, then await the runner to drain
    /// Params writes and disconnect the collector and any active viewer.
    pub fn supervised(
        listener: UnixListener,
        params: Params,
        mut stop: watch::Receiver<bool>,
    ) -> (Self, impl Future<Output = io::Result<()>>) {
        let (hub, mut demand) = NaviHub::new();
        let service = hub.clone();
        let params = Arc::new(params);
        let run = async move {
            loop {
                let accepted = tokio::select! {
                    biased;
                    _ = stop.wait_for(|v| *v) => return Ok(()),
                    result = listener.accept() => result,
                };
                let (stream, _) = match accepted {
                    Ok(peer) => peer,
                    // Out of descriptors, for example. Live navigation must
                    // return with them, not with the next restart.
                    Err(error) => {
                        eprintln!("cannot accept the navigation collector: {error}");
                        tokio::select! {
                            _ = stop.wait_for(|v| *v) => return Ok(()),
                            () = tokio::time::sleep(Duration::from_secs(1)) => {}
                        }
                        continue;
                    }
                };
                let profile = Arc::new(Mutex::new(Profile {
                    params: params.clone(),
                    active: None,
                    closed: false,
                }));
                let connection = Connection(&service);
                tokio::select! {
                    biased;
                    _ = stop.wait_for(|v| *v) => {},
                    _ = process(&service, stream, &mut demand, &profile) => {},
                }
                drop(connection);
                // A cancelled spawn_blocking handle cannot cancel its write.
                // Serialize cleanup after it, and reject jobs still in the queue.
                tokio::task::spawn_blocking(move || {
                    let mut profile = profile.lock().expect("navigation profile");
                    profile.closed = true;
                    profile.clear()
                })
                .await??;
            }
        };
        (hub, run)
    }
}

struct Connection<'a>(&'a NaviHub);

impl Drop for Connection<'_> {
    fn drop(&mut self) {
        self.0.source(false, false);
    }
}

// Only blocking workers hold this mutex. Never hold a watch borrow during I/O.
struct Profile {
    params: Arc<Params>,
    active: Option<bool>,
    closed: bool,
}

impl Profile {
    fn set(&mut self, active: bool) -> io::Result<()> {
        if self.active.is_none() {
            self.active = Some(
                self.params
                    .setting_int("CarrotNaviHudMapProfile")
                    .is_ok_and(|v| v != 0),
            );
        }
        if self.active != Some(active) {
            // A failed directory sync can occur after the rename.
            self.active = Some(true);
            self.params
                .set_navi_hud_profile(active)
                .map_err(|_| io::Error::other("navigation profile"))?;
            self.active = Some(active);
        }
        Ok(())
    }

    fn clear(&mut self) -> io::Result<()> {
        if self.active == Some(true) {
            self.set(false)?;
        }
        Ok(())
    }
}

impl Drop for Profile {
    fn drop(&mut self) {
        // Fallback for caller cancellation, including a write still in flight.
        let _ = self.clear();
    }
}

async fn process(
    hub: &NaviHub,
    stream: UnixStream,
    demand: &mut watch::Receiver<Demand>,
    profile: &Arc<Mutex<Profile>>,
) -> io::Result<()> {
    let (mut read, mut write) = stream.into_split();
    let view = demand.clone();
    let (requests, mut bootstrap) = watch::channel(());
    let controls = async {
        let mut current = 0;
        let mut attached = false;
        let mut last_media = None;
        let mut request = false;
        loop {
            let target = *demand.borrow_and_update();
            let worker = profile.clone();
            let latest = view.clone();
            let allowed = tokio::task::spawn_blocking(move || {
                let mut profile = worker.lock().expect("navigation profile");
                if profile.closed || *latest.borrow() != target {
                    return Ok(None);
                }
                let allowed = profile.params.navi_stream_allowed();
                profile.set(target.profile && allowed)?;
                if allowed && request && target.media.is_some() && *latest.borrow() == target {
                    let _ = profile.params.request_navi_bootstrap();
                }
                Ok::<_, io::Error>(Some(allowed))
            })
            .await??;
            let Some(allowed) = allowed else { continue };
            hub.source(true, allowed);
            if *view.borrow() != target {
                continue;
            }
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
