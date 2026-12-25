//! Carrot Vision: the camera video, with the values that the car's own screen
//! draws over it, for any number of browsers. The preview of the driver camera
//! takes the same way while the car is off.
//!
//! The device program `carrot-vision` runs only while somebody watches. It sends
//! pictures and values over a socket, this process prepares each once, and a
//! viewer is one WebSocket with a position in the shared window.
mod rate;
mod run;
#[cfg(test)]
mod tests;
mod window;

use axum::body::Bytes;
use carrot_protocol::drive::RoadVideoStatus;
use rate::{Link, Rate};
use std::{
    collections::HashMap,
    path::PathBuf,
    sync::{Arc, Mutex, MutexGuard},
    time::Duration,
};
use tokio::{sync::watch, time::Instant};
use window::{Cursor, Window};
use wire::packet::State as Device;

/// Without a picture for this long, a stream counts as silent.
const SILENCE: Duration = Duration::from_secs(2);
/// Every key picture is a burst of data, so a few viewers in need share one.
const KEY_PAUSE: Duration = Duration::from_secs(1);
const MAX_VIEWERS: usize = 8;

/// The device program and the socket where this process waits for it.
pub struct Source {
    pub socket: PathBuf,
    pub program: PathBuf,
}

#[derive(Clone, Copy, PartialEq)]
enum Camera {
    Road,
    /// The driver camera. Manager starts the cameras for it first.
    Cabin,
}

impl Camera {
    fn name(self) -> &'static str {
        match self {
            Self::Road => "road",
            Self::Cabin => "driver",
        }
    }

    /// The cameras need a moment to start. After this they are reported missing.
    fn patience(self) -> Duration {
        Duration::from_secs(if self == Self::Road { 8 } else { 15 })
    }

    /// A phone that reconnects finds the video still running. The driver camera
    /// keeps the car from driving, so it waits less.
    fn linger(self) -> Duration {
        Duration::from_secs(if self == Self::Road { 10 } else { 5 })
    }
}

#[derive(Default)]
struct State {
    window: Window,
    /// Settings or ignition keep the camera away. Unknown until somebody watches.
    blocked: Option<RoadVideoStatus>,
    /// The moment from which a picture can be expected.
    since: Option<Instant>,
    device: Option<Device>,
    /// The driver camera's program tells this every second.
    ignition: Option<(bool, Instant)>,
    rate: Rate,
    asked: Option<Instant>,
    viewers: HashMap<u64, Report>,
    joined: u64,
}

/// How well one browser keeps up, since the rate was last decided.
struct Report {
    link: Link,
    heard: Instant,
}

/// What the device program should do now.
#[derive(Clone, Copy, PartialEq)]
struct Orders {
    bitrate: u32,
    keys: u64,
}

struct Shared {
    camera: Camera,
    state: Mutex<State>,
    orders: watch::Sender<Orders>,
    viewers: watch::Sender<usize>,
    changed: watch::Sender<()>,
}

#[derive(Clone)]
pub struct RoadHub(Arc<Shared>);

impl RoadHub {
    fn new(camera: Camera) -> Self {
        Self(Arc::new(Shared {
            camera,
            state: Mutex::default(),
            orders: watch::Sender::new(Orders {
                bitrate: Rate::default().bits(),
                keys: 0,
            }),
            viewers: watch::Sender::new(0),
            changed: watch::Sender::new(()),
        }))
    }

    fn state(&self) -> MutexGuard<'_, State> {
        self.0.state.lock().expect("road video")
    }

    fn update(&self, change: impl FnOnce(&mut State) -> bool) {
        if change(&mut self.state()) {
            self.0.changed.send_replace(());
        }
    }

    fn order_key(&self, state: &mut State) {
        if state.asked.is_none_or(|at| at.elapsed() >= KEY_PAUSE) {
            state.asked = Some(Instant::now());
            self.0.orders.send_modify(|orders| orders.keys += 1);
        }
    }

    pub(crate) fn join(&self) -> Option<Viewer> {
        let id = {
            let mut state = self.state();
            if state.viewers.len() == MAX_VIEWERS {
                return None;
            }
            state.joined += 1;
            let id = state.joined;
            let report = Report {
                link: Link::Fine,
                heard: Instant::now(),
            };
            state.viewers.insert(id, report);
            id
        };
        self.0.viewers.send_modify(|count| *count += 1);
        Some(Viewer {
            hub: self.clone(),
            id,
            cursor: Cursor::default(),
            changes: self.0.changed.subscribe(),
        })
    }
}

impl State {
    fn status(&self, patience: Duration) -> RoadVideoStatus {
        if let Some(blocked) = self.blocked {
            return blocked;
        }
        if self.device == Some(Device::NoEncoder) {
            return RoadVideoStatus::NoEncoder;
        }
        let shown = self.window.shown();
        if shown.is_some_and(|at| at.elapsed() < SILENCE) {
            return RoadVideoStatus::Live;
        }
        match self.since.max(shown) {
            Some(at) if at.elapsed() >= patience => RoadVideoStatus::NoCamera,
            _ => RoadVideoStatus::Starting,
        }
    }

    /// The worst link of those that still answer, and a new start for the next time.
    fn worst_link(&mut self) -> Option<Link> {
        let answering = self.viewers.values_mut();
        answering
            .filter(|report| report.heard.elapsed() < SILENCE)
            .map(|report| std::mem::take(&mut report.link))
            .max()
    }
}

/// Counts as one viewer until it is dropped.
pub(crate) struct Viewer {
    hub: RoadHub,
    id: u64,
    cursor: Cursor,
    changes: watch::Receiver<()>,
}

impl Viewer {
    pub fn status(&self) -> RoadVideoStatus {
        self.hub.state().status(self.hub.0.camera.patience())
    }

    /// `spare` tells that little is on its way, so values may go ahead of a picture.
    pub fn next(&mut self, spare: bool) -> Option<Bytes> {
        let mut state = self.hub.state();
        let next = state.window.next(&mut self.cursor, spare);
        if self.cursor.lost {
            self.hub.order_key(&mut state);
        }
        if std::mem::take(&mut self.cursor.skipped)
            && let Some(report) = state.viewers.get_mut(&self.id)
        {
            report.link = Link::Behind;
        }
        next
    }

    /// The browser took this long to answer a message.
    pub fn answered(&mut self, after: Duration) {
        if let Some(report) = self.hub.state().viewers.get_mut(&self.id) {
            report.heard = Instant::now();
            report.link = report.link.max(Link::of(after));
        }
    }

    /// The hub holds the sender, so this ends only with a change.
    pub async fn changed(&mut self) {
        let _ = self.changes.changed().await;
    }
}

impl Drop for Viewer {
    fn drop(&mut self) {
        self.hub.state().viewers.remove(&self.id);
        self.hub.0.viewers.send_modify(|count| *count -= 1);
    }
}
