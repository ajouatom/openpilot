//! A state socket owns a viewer. A media socket can follow that viewer, never claim it.
use super::status::{Diagnostics, MapStream};
use axum::extract::ws::{CloseFrame, Message, WebSocket};
use serde_json::{Value, json};
use std::{
    net::IpAddr,
    sync::{Arc, Mutex, MutexGuard},
    time::Duration,
};
use tokio::{
    sync::{mpsc, watch},
    time::{Instant, timeout},
};

pub(super) const FRESH: Duration = Duration::from_secs(3);
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Channel {
    State,
    Media,
}

pub(super) struct Client {
    id: String,
    channel: Channel,
    takeover: bool,
    map: bool,
    profile: bool,
}

impl Client {
    pub fn parse(query: Option<&str>, channel: Channel) -> Option<Self> {
        let raw = query.filter(|s| s.len() <= 512)?;
        let mut id = None;
        let mut takeover = false;
        let mut map = true;
        let mut profile = false;
        for pair in raw.split('&') {
            let (key, v) = pair.split_once('=')?;
            match key {
                "client_id"
                    if id.is_none()
                        && !v.is_empty()
                        && v.len() <= 128
                        && v.bytes()
                            .all(|b| b.is_ascii_alphanumeric() || b"_-.:".contains(&b)) =>
                {
                    id = Some(v)
                }
                "takeover" if channel == Channel::State => {
                    takeover = matches!(v, "1" | "true" | "yes")
                }
                "map" if channel == Channel::Media => map = !matches!(v, "0" | "false" | "no"),
                "profile" if channel == Channel::Media => profile = v == "cavdy_hud",
                _ => return None,
            }
        }
        let id = id?;
        Some(Self {
            id: id.to_owned(),
            channel,
            takeover,
            map,
            profile: profile && id == crate::http::access::CAVDY,
        })
    }
}

#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Demand {
    pub state: bool,
    pub media: Option<u64>,
    pub map: bool,
    pub profile: bool,
}

// Retain the byte reservation through the last socket write.
struct Queued(Message, tokio::sync::OwnedSemaphorePermit);

struct Outlet {
    serial: u64,
    client: Client,
    stop: watch::Sender<u16>,
    #[cfg_attr(not(any(target_os = "linux", test)), allow(dead_code))]
    frames: mpsc::Sender<Queued>,
    #[cfg_attr(not(any(target_os = "linux", test)), allow(dead_code))]
    capacity: Arc<tokio::sync::Semaphore>,
}

#[derive(Default)]
struct Inner {
    online: bool,
    allowed: bool,
    serial: u64,
    state: Option<Outlet>,
    media: Option<Outlet>,
    last_state: Option<Instant>,
    map: MapStream,
    connected: bool,
    guidance: bool,
    route: bool,
    states: u64,
    packets: u64,
    diagnostics: Diagnostics,
}

impl Outlet {
    #[cfg(any(target_os = "linux", test))]
    fn queue(&self, frame: Message) -> bool {
        let Ok(permit) = self.capacity.clone().try_acquire_many_owned(match &frame {
            Message::Text(text) => text.len(),
            Message::Binary(data) => data.len(),
            _ => return false,
        } as u32) else {
            return false;
        };
        self.frames.try_send(Queued(frame, permit)).is_ok()
    }
}

fn fresh(stamp: Option<Instant>) -> bool {
    stamp.is_some_and(|at| at.elapsed() < FRESH)
}

impl Inner {
    fn connected(&self) -> bool {
        self.connected && fresh(self.last_state)
    }

    fn demand(&self) -> Demand {
        Demand {
            state: self.state.is_some(),
            media: self.media.as_ref().map(|o| o.serial),
            map: self.media.as_ref().is_some_and(|o| o.client.map),
            profile: self.media.as_ref().is_some_and(|o| o.client.profile),
        }
    }
    fn disconnect(&mut self, channel: Channel, code: u16) {
        if let Some(media) = self.media.take() {
            media.stop.send_replace(code);
        }
        self.map = MapStream::default();
        if channel == Channel::State {
            if let Some(state) = self.state.take() {
                state.stop.send_replace(code);
            }
            self.last_state = None;
        }
    }
}

#[derive(Clone)]
pub struct NaviHub {
    shared: Arc<Mutex<Inner>>,
    demand: watch::Sender<Demand>,
}

impl NaviHub {
    fn lock(&self) -> MutexGuard<'_, Inner> {
        self.shared.lock().expect("navigation hub")
    }
    #[cfg(any(target_os = "linux", test))]
    pub(super) fn new() -> (Self, watch::Receiver<Demand>) {
        let (demand, rx) = watch::channel(Demand::default());
        (
            Self {
                shared: Arc::default(),
                demand,
            },
            rx,
        )
    }
    pub(super) fn available(&self) -> bool {
        self.lock().online
    }
    pub(super) fn allowed(&self) -> bool {
        self.lock().allowed
    }
    #[cfg(any(target_os = "linux", test))]
    pub(super) fn source(&self, online: bool, allowed: bool) {
        let mut inner = self.lock();
        inner.online = online;
        inner.allowed = allowed;
        if !online || !allowed {
            inner.disconnect(Channel::State, 1013);
            self.demand.send_if_modified(|d| {
                let old = *d;
                *d = Demand::default();
                old != *d
            });
        }
    }
    #[cfg(any(target_os = "linux", test))]
    pub(super) fn state(&self, value: Value) {
        let mut inner = self.lock();
        let Some(serial) = inner.state.as_ref().map(|state| state.serial) else {
            return;
        };
        let state = &value["state"];
        inner.connected = state["connected"] == true;
        inner.guidance = state["navigationStatus"]["guidanceActive"] == true;
        inner.route = state["navigationStatus"]["routePresent"] == true;
        inner.last_state = Some(
            Instant::now() - Duration::from_millis(value["ageMs"].as_u64().unwrap_or(0).min(3000)),
        );
        inner.states += 1;
        if !inner.connected {
            inner.map = MapStream::default();
        }
        drop(inner);
        self.publish(
            Channel::State,
            Message::Text(value.to_string().into()),
            serial,
        );
    }
    #[cfg(target_os = "linux")]
    pub(super) fn map_stream(&self, serial: u64, map: MapStream) {
        let mut inner = self.lock();
        if inner.demand().media == Some(serial) {
            inner.map = map;
        }
    }
    #[cfg(any(target_os = "linux", test))]
    pub(super) fn media(&self, serial: u64, frame: Message) {
        let mut inner = self.lock();
        if inner.demand().media != Some(serial) {
            return;
        }
        inner.packets += 1;
        drop(inner);
        self.publish(Channel::Media, frame, serial);
    }
    #[cfg(any(target_os = "linux", test))]
    fn publish(&self, channel: Channel, frame: Message, serial: u64) {
        let mut inner = self.lock();
        let outlet = match channel {
            Channel::State => &inner.state,
            Channel::Media => &inner.media,
        };
        if let Some(outlet) = outlet
            && outlet.serial == serial
            && !outlet.queue(frame)
        {
            // A slow client must reconnect at a fresh IDR, never skip a P-frame.
            inner.disconnect(channel, 1013);
            self.demand.send_replace(inner.demand());
        }
    }
    pub(super) fn diagnostic(&self, peer: IpAddr, value: Value) {
        self.lock().diagnostics.record(peer, value);
    }
    pub(super) fn connected(&self) -> bool {
        self.lock().connected()
    }

    pub(super) fn status(&self) -> Value {
        let mut inner = self.lock();
        let demand = inner.demand();
        let age = |stamp: Option<Instant>| stamp.map(|at| at.elapsed().as_millis() as u64);
        let connected = inner.connected();
        let error = match (inner.online, inner.allowed) {
            (false, _) => "source_unavailable",
            (true, false) => "stream_disabled",
            (true, true) => "",
        };
        let diagnostics = inner.diagnostics.snapshot();
        let mut result = json!({
            "ok": true,
            "error": error,
            "streamAllowed": inner.allowed && inner.online,
            "readerActive": demand.state && inner.online,
            "stateClients": u8::from(demand.state),
            "mediaClients": u8::from(demand.media.is_some()),
            "connected": connected,
            "guidanceActive": connected && inner.guidance,
            "routePresent": connected && inner.route,
            "stateFresh": fresh(inner.last_state),
            "mapFresh": connected && fresh(inner.map.last),
            "stateAgeMs": age(inner.last_state),
            "mapAgeMs": age(inner.map.last),
            "mapStream": inner.map.status(),
            "stateMessages": inner.states,
            "mediaMessages": inner.packets,
            "hudMapProfile": demand.profile
        });
        drop(inner);
        result["clientDiagnostics"] = diagnostics.into_json();
        result
    }

    fn claim(&self, client: Client) -> Option<Lease> {
        let mut inner = self.lock();
        if !inner.online || !inner.allowed {
            return None;
        }
        let channel = client.channel;
        let same = inner
            .state
            .as_ref()
            .is_some_and(|o| o.client.id == client.id);
        if !same && (channel == Channel::Media || (inner.state.is_some() && !client.takeover)) {
            return None;
        }
        inner.disconnect(channel, 4401);
        // One bootstrap can contain initialization, an IDR and fourteen images.
        let (tx, rx) = mpsc::channel(if channel == Channel::State { 4 } else { 20 });
        let (stop, closed) = watch::channel(0);
        inner.serial += 1;
        let serial = inner.serial;
        let outlet = Outlet {
            serial,
            client,
            frames: tx,
            capacity: Arc::new(tokio::sync::Semaphore::new(24 * 1024 * 1024)),
            stop,
        };
        match channel {
            Channel::State => inner.state = Some(outlet),
            Channel::Media => inner.media = Some(outlet),
        }
        self.demand.send_replace(inner.demand());
        Some(Lease {
            hub: self.clone(),
            channel,
            serial,
            rx,
            closed,
        })
    }

    pub(super) async fn serve(self, mut socket: WebSocket, client: Client) {
        let Some(mut lease) = self.claim(client) else {
            let _ = send(&mut socket, session("busy")).await;
            close(&mut socket, 4409, "carrot_navi_busy").await;
            return;
        };
        if !send(&mut socket, session("accepted")).await {
            return;
        }
        let mut heartbeat = tokio::time::interval(Duration::from_secs(20));
        let mut alive = true;
        loop {
            let _reservation;
            let frame = tokio::select! {
                biased;
                _ = lease.closed.changed() => {
                    let code = *lease.closed.borrow();
                    if code == 4401 {
                        let _ = send(&mut socket, session("replaced")).await;
                        close(&mut socket, code, "carrot_navi_replaced").await;
                    } else {
                        close(&mut socket, 1013, "carrot_navi_unavailable").await;
                    }
                    return;
                }
                incoming = socket.recv() => match incoming {
                    Some(Ok(Message::Pong(_) | Message::Ping(_))) => {
                        alive = true;
                        continue;
                    }
                    _ => return,
                },
                outbound = lease.rx.recv() => {
                    let Some(Queued(message, permit)) = outbound else { return };
                    _reservation = permit;
                    message
                },
                _ = heartbeat.tick() => {
                    if !alive { return; }
                    alive = false;
                    Message::Ping(Default::default())
                }
            };
            if !send(&mut socket, frame).await {
                return;
            }
        }
    }
}

struct Lease {
    hub: NaviHub,
    channel: Channel,
    serial: u64,
    rx: mpsc::Receiver<Queued>,
    closed: watch::Receiver<u16>,
}
impl Drop for Lease {
    fn drop(&mut self) {
        let mut inner = self.hub.lock();
        let active = match self.channel {
            Channel::State => &inner.state,
            Channel::Media => &inner.media,
        };
        if active.as_ref().is_some_and(|o| o.serial == self.serial) {
            inner.disconnect(self.channel, 1013);
            self.hub.demand.send_replace(inner.demand());
        }
    }
}
fn session(status: &str) -> Message {
    Message::Text(json!({"type":"carrotNaviSession","version":1,"status":status,"code":format!("carrot_navi_{status}")}).to_string().into())
}
async fn send(socket: &mut WebSocket, message: Message) -> bool {
    matches!(
        timeout(Duration::from_secs(1), socket.send(message)).await,
        Ok(Ok(()))
    )
}
async fn close(socket: &mut WebSocket, code: u16, reason: &'static str) {
    let _ = send(
        socket,
        Message::Close(Some(CloseFrame {
            code,
            reason: reason.into(),
        })),
    )
    .await;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(target_os = "linux")]
    mod lifecycle;

    fn state(id: &str, takeover: bool) -> Client {
        Client::parse(
            Some(&format!("client_id={id}&takeover={takeover}")),
            Channel::State,
        )
        .unwrap()
    }
    fn media(id: &str) -> Client {
        Client::parse(
            Some(&format!("client_id={id}&map=1&profile=cavdy_hud")),
            Channel::Media,
        )
        .unwrap()
    }

    #[test]
    fn only_state_can_take_over_and_old_sockets_cannot_release_a_new_viewer() {
        let (hub, demand) = NaviHub::new();
        assert!(hub.claim(state("one", true)).is_none());
        hub.source(true, true);
        assert!(hub.claim(media("one")).is_none());
        let old = hub.claim(state("one", false)).unwrap();
        let video = hub.claim(media("one")).unwrap();
        assert!(!demand.borrow().profile);
        assert!(hub.claim(state("two", false)).is_none());
        assert!(hub.claim(media("two")).is_none());
        let owner = hub.claim(state("cavdy-navdy", true)).unwrap();
        let next = hub.claim(media("cavdy-navdy")).unwrap();
        assert_eq!(*old.closed.borrow(), 4401);
        assert_eq!(*video.closed.borrow(), 4401);
        drop((old, video));
        assert!(demand.borrow().profile);
        assert_eq!(demand.borrow().media, Some(next.serial));
        drop(owner);
        assert_eq!(*demand.borrow(), Demand::default());
        assert_eq!(*next.closed.borrow(), 1013);
    }

    #[test]
    fn slow_media_releases_its_slot_while_state_survives_until_source_loss() {
        let (hub, demand) = NaviHub::new();
        hub.source(true, true);
        let owner = hub.claim(state("one", false)).unwrap();
        let subscriber = hub.claim(media("one")).unwrap();
        for _ in 0..=subscriber.rx.max_capacity() {
            hub.media(subscriber.serial, Message::Binary(Default::default()));
        }
        assert_eq!(*subscriber.closed.borrow(), 1013);
        assert!(demand.borrow().state);
        assert_eq!(demand.borrow().media, None);
        hub.source(true, false);
        assert_eq!(*owner.closed.borrow(), 1013);
        assert_eq!(*demand.borrow(), Demand::default());
        assert!(hub.claim(state("two", true)).is_none());
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn rejected_frames_and_old_viewers_never_advertise_a_live_map() {
        use super::super::media::Pipeline;
        let (hub, demand) = NaviHub::new();
        hub.source(true, true);
        let _owner = hub.claim(state("one", false)).unwrap();
        let _viewer = hub.claim(media("one")).unwrap();
        let mut pipeline = Pipeline::default();
        let old = *demand.borrow();
        let frame = json!({
            "kind":"render", "name":"map_main", "sessionId":"a", "sequence":2,
            "messageType":3, "flags":1, "sourceTimestampMillis":550
        });
        pipeline.receive(&hub, old, frame.clone(), &[1, 2]);
        let status = hub.status();
        let map = &status["mapStream"];
        assert_eq!(map["frames"], 1);
        assert_eq!(map["lastSequence"], 2);
        assert_eq!(map["webPipeline"]["active"], false);
        assert_eq!(map["webPipeline"]["error"], "missing AVC configuration");
        assert!(status["mapAgeMs"].is_null());
        let _next = hub.claim(media("one")).unwrap();
        pipeline.receive(&hub, old, frame, &[1, 2]);
        assert_eq!(hub.status()["mapStream"]["frames"], 0);
    }
}
