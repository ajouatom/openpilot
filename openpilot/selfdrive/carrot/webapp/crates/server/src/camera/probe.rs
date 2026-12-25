//! A test observes the existing camera feed and the video server only.
use super::CameraAction;
use crate::{
    http::RoadHub,
    telemetry::{Telemetry, View},
};
use carrot_protocol::{
    camera::{CameraEvent, CameraPhase, CameraSignal, CameraStatus},
    stream::StateTopic,
};
use std::{
    net::Ipv4Addr,
    sync::{Arc, Weak},
    time::Duration,
};
use tokio::{
    net::TcpStream,
    sync::Mutex,
    task::JoinHandle,
    time::{Instant, MissedTickBehavior, interval_at, timeout, timeout_at},
};

const LIMIT: Duration = Duration::from_secs(600);
const PERIOD: Duration = Duration::from_secs(1);
const CONNECT_TIMEOUT: Duration = Duration::from_millis(200);
const MAX_EVENTS: usize = 32;

/// What answers a browser that asks for the road video.
#[derive(Clone)]
pub(crate) enum VideoServer {
    Port(u16),
    #[cfg_attr(not(target_os = "linux"), allow(dead_code))]
    Road(RoadHub),
}

impl VideoServer {
    async fn answers(&self) -> bool {
        match self {
            Self::Port(port) => {
                let connect = TcpStream::connect((Ipv4Addr::LOCALHOST, *port));
                matches!(timeout(CONNECT_TIMEOUT, connect).await, Ok(Ok(_)))
            }
            Self::Road(hub) => hub.online(),
        }
    }
}

#[derive(Clone)]
pub(crate) struct Probe {
    telemetry: Telemetry,
    server: VideoServer,
    session: Arc<Mutex<Session>>,
}

struct Session {
    started: Instant,
    status: CameraStatus,
    worker: Option<JoinHandle<()>>,
}

impl Drop for Session {
    fn drop(&mut self) {
        if let Some(worker) = self.worker.take() {
            worker.abort();
        }
    }
}

impl Session {
    fn record(&mut self) {
        let s = &mut self.status;
        if s.events
            .last()
            .is_some_and(|e| (e.phase, e.camera, e.signaling) == (s.phase, s.camera, s.signaling))
        {
            return;
        }
        if s.events.len() == MAX_EVENTS {
            s.events.remove(0);
        }
        s.events.push(CameraEvent {
            elapsed_s: s.elapsed_s,
            phase: s.phase,
            camera: s.camera,
            signaling: s.signaling,
        });
    }

    // Apply the deadline on requests too, even when the worker has not yet woken.
    fn advance(&mut self, stop: bool) {
        if self.status.phase != CameraPhase::Running {
            return;
        }
        let elapsed = self.started.elapsed().min(LIMIT);
        self.status.elapsed_s = elapsed.as_secs() as u32;
        self.status.phase = if elapsed == LIMIT {
            CameraPhase::Expired
        } else if stop {
            CameraPhase::Stopped
        } else {
            return;
        };
        if let Some(worker) = self.worker.take() {
            worker.abort();
        }
        self.record();
    }
}

impl Probe {
    pub(crate) fn new(telemetry: Telemetry, server: VideoServer) -> Self {
        Self {
            telemetry,
            server,
            session: Arc::new(Mutex::new(Session {
                started: Instant::now(),
                status: CameraStatus {
                    phase: CameraPhase::Idle,
                    elapsed_s: 0,
                    camera: CameraSignal::Unavailable,
                    signaling: false,
                    events: vec![],
                },
                worker: None,
            })),
        }
    }

    pub(crate) async fn run(&self, action: CameraAction) -> CameraStatus {
        let mut session = self.session.lock().await;
        session.advance(action == CameraAction::Stop);
        if session.status.phase == CameraPhase::Running || action == CameraAction::Stop {
            return session.status.clone();
        }
        if action == CameraAction::Status {
            // Idle reads have no effect on the last test or concurrent starts.
            drop(session);
            let (camera, signaling) = sample(&self.telemetry, &self.server).await;
            let mut session = self.session.lock().await;
            session.advance(false);
            let mut status = session.status.clone();
            if status.phase != CameraPhase::Running {
                status.camera = camera;
                status.signaling = signaling;
            }
            return status;
        }

        // Serialize the initial, bounded sample so concurrent starts share it.
        let (camera, signaling) = sample(&self.telemetry, &self.server).await;
        session.started = Instant::now();
        session.status = CameraStatus {
            phase: CameraPhase::Running,
            elapsed_s: 0,
            camera,
            signaling,
            events: vec![],
        };
        session.record();
        session.worker = Some(tokio::spawn(monitor(
            Arc::downgrade(&self.session),
            self.telemetry.clone(),
            self.server.clone(),
            session.started,
        )));
        session.status.clone()
    }
}

async fn monitor(
    session: Weak<Mutex<Session>>,
    telemetry: Telemetry,
    server: VideoServer,
    started: Instant,
) {
    let deadline = started + LIMIT;
    let mut ticks = interval_at(started + PERIOD, PERIOD);
    ticks.set_missed_tick_behavior(MissedTickBehavior::Skip);
    loop {
        ticks.tick().await;
        let result = if Instant::now() < deadline {
            timeout_at(deadline, sample(&telemetry, &server)).await.ok()
        } else {
            None
        };
        let Some(shared) = session.upgrade() else {
            return;
        };
        let mut state = shared.lock().await;
        // A cancelled worker may have finished its I/O just as a new test began.
        if state.worker.as_ref().map(JoinHandle::id) != Some(tokio::task::id()) {
            return;
        }
        state.advance(false);
        if state.status.phase != CameraPhase::Running {
            return;
        }
        if let Some((camera, signaling)) = result {
            state.status.camera = camera;
            state.status.signaling = signaling;
            state.record();
        }
    }
}

async fn sample(telemetry: &Telemetry, server: &VideoServer) -> (CameraSignal, bool) {
    let signaling = server.answers().await;
    (camera_signal(telemetry), signaling)
}

fn camera_signal(telemetry: &Telemetry) -> CameraSignal {
    let road = StateTopic::RoadCameraState;
    match telemetry
        .snapshot(&[road], &mut View::default(), true)
        .and_then(|mut v| v.pop())
    {
        None if telemetry.topics().contains(&road) => CameraSignal::Waiting,
        None => CameraSignal::Unavailable,
        Some(s) if !s.valid => CameraSignal::Invalid,
        Some(s) if s.stale => CameraSignal::Stale,
        Some(_) => CameraSignal::Fresh,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use carrot_protocol::stream::Reading;
    use tokio::{net::TcpListener, time::advance};

    fn publish(telemetry: &Telemetry, ns: u64, valid: bool) {
        assert!(telemetry.publish(
            ns,
            ns,
            valid,
            Reading::RoadCamera {
                frame_id: 1,
                timestamp_sof: ns.to_string(),
                timestamp_eof: ns.to_string(),
                sensor: None,
            }
        ));
    }

    #[tokio::test(start_paused = true)]
    async fn camera_uses_the_streams_validity_and_deadline() {
        assert_eq!(
            camera_signal(&Telemetry::default()),
            CameraSignal::Unavailable
        );
        let telemetry = Telemetry::new(&[StateTopic::RoadCameraState]);
        assert_eq!(camera_signal(&telemetry), CameraSignal::Waiting);
        publish(&telemetry, 1, false);
        assert_eq!(camera_signal(&telemetry), CameraSignal::Invalid);
        publish(&telemetry, 2, true);
        assert_eq!(camera_signal(&telemetry), CameraSignal::Fresh);
        advance(Duration::from_millis(500)).await;
        assert_eq!(camera_signal(&telemetry), CameraSignal::Stale);
    }

    #[tokio::test]
    async fn shared_test_tracks_changes_without_polling_and_stops_once() {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).await.unwrap();
        let telemetry = Telemetry::new(&[StateTopic::RoadCameraState]);
        let probe = Probe::new(
            telemetry.clone(),
            VideoServer::Port(listener.local_addr().unwrap().port()),
        );
        let other = probe.clone();
        let idle = probe.run(CameraAction::Status).await;
        assert!(idle.signaling && idle.events.is_empty());
        assert_eq!(idle.phase, CameraPhase::Idle);
        let start = probe.run(CameraAction::Start).await;
        assert!(start.signaling);
        assert_eq!(start.camera, CameraSignal::Waiting);
        drop(listener);
        publish(&telemetry, 1, true);
        tokio::time::pause();
        advance(PERIOD).await;
        // Wait for the worker's own socket operation, without a status request.
        timeout(PERIOD, async {
            while probe.session.lock().await.status.events.len() < 2 {
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .unwrap();
        let again = other.run(CameraAction::Start).await;
        assert_eq!(again.camera, CameraSignal::Stale);
        assert!(!again.signaling);
        assert_eq!(again.elapsed_s, 1);
        let stopped = probe.run(CameraAction::Stop).await;
        assert_eq!(stopped.phase, CameraPhase::Stopped);
        assert_eq!(stopped.events.len(), 3);
        advance(LIMIT).await;
        assert_eq!(other.run(CameraAction::Stop).await.events.len(), 3);
    }

    #[tokio::test(start_paused = true)]
    async fn worker_expires_without_a_client_and_restart_clears_history() {
        let probe = Probe::new(Telemetry::default(), VideoServer::Port(0));
        probe.run(CameraAction::Start).await;
        tokio::task::yield_now().await;
        advance(LIMIT).await;
        tokio::task::yield_now().await;
        {
            let state = probe.session.lock().await;
            assert_eq!(state.status.phase, CameraPhase::Expired);
            assert_eq!(state.status.elapsed_s, 600);
            assert_eq!(state.status.events.len(), 2);
            assert!(state.worker.is_none());
        }
        let restarted = probe.run(CameraAction::Start).await;
        assert_eq!(restarted.elapsed_s, 0);
        assert_eq!(restarted.events.len(), 1);
        let worker = probe
            .session
            .lock()
            .await
            .worker
            .as_ref()
            .unwrap()
            .abort_handle();
        drop(probe);
        tokio::task::yield_now().await;
        assert!(worker.is_finished());
    }
}
