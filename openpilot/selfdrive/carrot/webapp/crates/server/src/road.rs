//! Carrot Vision: the road video for any number of browsers. The preview of the
//! driver camera takes the same way while the car is off.
//!
//! The collector reads the encoder's queue, this process prepares each picture
//! once, and a viewer is one WebSocket with a position in the shared window. The
//! web also runs the encoder, which stays idle until somebody watches.
mod run;
#[cfg(test)]
mod tests;
mod window;

use axum::body::Bytes;
use carrot_protocol::drive::RoadVideoStatus;
use std::{
    sync::{Arc, Mutex, MutexGuard},
    time::Duration,
};
use tokio::{sync::watch, time::Instant};
use window::{Cursor, Window};

/// Without a picture for this long, a stream counts as silent.
const SILENCE: Duration = Duration::from_secs(2);
const MAX_VIEWERS: usize = 8;

#[derive(Default)]
struct State {
    window: Window,
    /// The collector is connected.
    online: bool,
    /// Settings or ignition keep the camera away. Unknown until somebody watches.
    blocked: Option<RoadVideoStatus>,
    /// The moment from which a picture can be expected.
    since: Option<Instant>,
    /// The car was switched on while somebody watched.
    ignition: bool,
}

#[derive(Clone, Copy, PartialEq)]
enum Camera {
    Road,
    /// The driver camera. Manager starts the cameras for it first.
    Cabin,
}

impl Camera {
    /// A cold encoder needs a moment. After this the camera is reported.
    fn patience(self) -> Duration {
        Duration::from_secs(if self == Self::Road { 8 } else { 15 })
    }

    /// An encoder without pictures is restarted, less often each time.
    fn stuck(self) -> Duration {
        Duration::from_secs(if self == Self::Road { 5 } else { 20 })
    }
}

struct Shared {
    camera: Camera,
    state: Mutex<State>,
    /// Pictures are needed at this moment.
    wanted: watch::Sender<bool>,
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
            wanted: watch::Sender::new(false),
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

    pub(crate) fn online(&self) -> bool {
        self.state().online
    }

    /// For a collector that runs only while somebody watches.
    pub fn wanted(&self) -> watch::Receiver<bool> {
        self.0.wanted.subscribe()
    }

    /// Nothing from Carrot Vision's own encoder for this long, although expected.
    fn vision_silent(&self, limit: Duration) -> bool {
        let state = self.state();
        state.since.is_some_and(|since| {
            let latest = state.window.vision_seen().map_or(since, |at| at.max(since));
            latest.elapsed() >= limit
        })
    }

    pub(crate) fn join(&self) -> Option<Viewer> {
        let mut joined = false;
        self.0.viewers.send_if_modified(|count| {
            joined = *count < MAX_VIEWERS;
            *count += usize::from(joined);
            joined
        });
        joined.then(|| Viewer {
            hub: self.clone(),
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
        let shown = self.window.shown();
        if shown.is_some_and(|at| at.elapsed() < SILENCE) {
            return RoadVideoStatus::Live;
        }
        match self.since.max(shown) {
            Some(at) if at.elapsed() >= patience => RoadVideoStatus::NoCamera,
            _ => RoadVideoStatus::Starting,
        }
    }
}

/// Counts as one viewer until it is dropped.
pub(crate) struct Viewer {
    hub: RoadHub,
    cursor: Cursor,
    changes: watch::Receiver<()>,
}

impl Viewer {
    pub fn status(&self) -> RoadVideoStatus {
        self.hub.state().status(self.hub.0.camera.patience())
    }

    pub fn next(&mut self) -> Option<Bytes> {
        self.hub.state().window.next(&mut self.cursor)
    }

    /// The hub holds the sender, so this ends only with a change.
    pub async fn changed(&mut self) {
        let _ = self.changes.changed().await;
    }
}

impl Drop for Viewer {
    fn drop(&mut self) {
        self.hub.0.viewers.send_modify(|count| *count -= 1);
    }
}
