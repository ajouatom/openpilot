use super::http::{internal, reply, Reply};
use super::{Application, Profile, SessionHandle};
use crate::{
    network::Network,
    request::StreamRequest,
    session::{Publishers, Session},
    video::ipc::Camera,
    Error,
};
use hyper::StatusCode;
use openpilot_msgq::VisionClient;
use openpilot_params::Params;
use std::{
    cell::{Cell, RefCell},
    net::SocketAddr,
    rc::Rc,
    time::{Duration, Instant},
};
use tokio::sync::{Mutex, Notify};

impl Application {
    pub(super) fn new(profile: Profile, network: Network) -> Result<Self, Error> {
        let app = Self {
            carrot: profile.carrot,
            debug: profile.debug,
            network,
            streams: RefCell::new(Vec::new()),
            added: Notify::new(),
            stream_lock: Mutex::new(()),
            publishers: RefCell::new(Publishers::default()),
            params: if profile.carrot {
                Some(Params::for_runtime()?)
            } else {
                None
            },
            active_camera: Cell::new(None),
            shutting_down: Cell::new(false),
        };
        app.write_active_camera(None)?;
        Ok(app)
    }

    fn write_active_camera(&self, camera: Option<Camera>) -> Result<(), Error> {
        let Some(params) = &self.params else {
            return Ok(());
        };
        // Gate off before clearing the selector. An empty selector on an
        // active legacy session means road, and must not reopen it on close.
        if let Some(selected) = camera {
            params.put("CarrotVisionStreamCamera", selected.name().as_bytes())?;
            if self.active_camera.get().is_none() {
                params.put_bool("CarrotVisionActive", true)?;
            }
        } else {
            params.put_bool("CarrotVisionActive", false)?;
            params.put("CarrotVisionStreamCamera", b"")?;
        }
        self.active_camera.set(camera);
        Ok(())
    }

    fn sync_active_camera(&self) -> Result<(), Error> {
        let camera = self
            .streams
            .borrow()
            .iter()
            .filter(|session| session.vision_started.get())
            .find_map(|session| session.vision_camera);
        if self.active_camera.get() != camera {
            self.write_active_camera(camera)?;
        }
        Ok(())
    }

    fn remove(&self, identifier: &str) {
        self.streams
            .borrow_mut()
            .retain(|session| session.identifier != identifier);
    }

    async fn prune(&self) {
        let streams = self.streams.borrow().clone();
        for session in streams {
            let mut session = session.value.lock().await;
            if session.reclaim(Instant::now(), true) {
                let identifier = session.identifier.clone();
                session.close().await;
                drop(session);
                self.remove(&identifier);
            }
        }
        self.report_active_camera();
    }

    fn report_active_camera(&self) {
        if let Err(error) = self.sync_active_camera() {
            eprintln!("WebRTC Params update failed: {error}");
        }
    }

    pub(super) async fn stream(&self, text: &str, remote: SocketAddr) -> Reply {
        let mut request = match StreamRequest::parse(text, self.carrot) {
            Ok(request) => request,
            Err(error) => return internal(&error),
        };
        let mut vision_camera = match request.vision_camera(self.carrot) {
            Ok(camera) => camera,
            Err(error) => return internal(&error),
        };
        let _lock = self.stream_lock.lock().await;
        if self.shutting_down.get() {
            return reply(
                StatusCode::SERVICE_UNAVAILABLE,
                "Service shutting down".to_owned(),
                false,
                false,
            );
        }
        if self.carrot {
            self.prune().await;
        }
        let key = request.key(&remote.ip().to_string());
        let mut old = Vec::new();
        let mut foreign = Vec::new();
        for session in self.streams.borrow().iter() {
            if vision_camera.is_some() && session.vision_camera.is_some() {
                if session.client_key == key {
                    old.push(Rc::clone(session));
                } else {
                    foreign.push(Rc::clone(session));
                }
            } else if !self.carrot && session.client_key == key {
                old.push(Rc::clone(session));
            }
        }
        if !foreign.is_empty() && !request.takeover {
            return reply(StatusCode::CONFLICT, "{\"ok\": false, \"code\": \"carrot_vision_busy\", \"error\": \"Carrot Vision is already active on another client\"}".to_owned(), true, false);
        }
        // Select the same source for the WebRTC subscriber and the encoder.
        // Camera discovery is a blocking VisionIPC operation, off the peer loop.
        if !self.debug && matches!(vision_camera, Some(Camera::Driver | Camera::WideRoad)) {
            if let Ok(Ok(streams)) =
                tokio::task::spawn_blocking(|| VisionClient::available_streams("camerad")).await
            {
                request.use_available_camera(&streams);
                vision_camera = request.cameras.first().copied();
            }
        }
        let session = match Session::new(
            &request,
            &remote.ip().to_string(),
            Profile {
                carrot: self.carrot,
                debug: self.debug,
            },
        ) {
            Ok(session) => session,
            Err(error) => return internal(&error),
        };
        if request.takeover {
            old.extend(foreign);
        }
        for session in old {
            let mut session = session.value.lock().await;
            let identifier = session.identifier.clone();
            session.close().await;
            drop(session);
            self.remove(&identifier);
        }
        let identifier = session.identifier.clone();
        let session = Rc::new(SessionHandle {
            identifier: identifier.clone(),
            client_key: session.client_key.clone(),
            vision_camera,
            vision_started: Cell::new(false),
            value: Mutex::new(session),
        });
        self.streams.borrow_mut().push(Rc::clone(&session));
        self.added.notify_one();
        let answer = match self.sync_active_camera() {
            Ok(()) => session.value.lock().await.answer(&self.network).await,
            Err(error) => Err(error),
        };
        match answer {
            Ok(answer) => {
                let mut reply_body = serde_json::json!({"sdp": answer.sdp, "type": "answer"});
                if let Some(camera) = vision_camera {
                    reply_body["camera"] = camera.name().into();
                }
                reply(StatusCode::OK, reply_body.to_string(), true, true)
            }
            Err(error) => {
                session.value.lock().await.close().await;
                self.remove(&identifier);
                if let Err(error) = self.sync_active_camera() {
                    eprintln!("WebRTC Params cleanup failed: {error}");
                }
                internal(&error)
            }
        }
    }

    pub(super) async fn maintain(&self) {
        let mut interval = tokio::time::interval(Duration::from_millis(5));
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        let mut buffer = vec![0_u8; 65_536].into_boxed_slice();
        let mut prune = Instant::now();
        loop {
            // A camera still marked active is switched off by the once a second prune below.
            while self.streams.borrow().is_empty() && self.active_camera.get().is_none() {
                self.added.notified().await;
            }
            interval.tick().await;
            let should_prune = prune.elapsed() >= Duration::from_secs(1);
            if should_prune {
                prune = Instant::now();
            }
            let prune_lock = if should_prune && self.carrot {
                self.stream_lock.try_lock().ok()
            } else {
                None
            };
            let should_prune = should_prune && (!self.carrot || prune_lock.is_some());
            let streams = self.streams.borrow().clone();
            let mut active_changed = false;
            for handle in streams {
                let Ok(mut session) = handle.value.try_lock() else {
                    continue;
                };
                if let Err(error) = session.drive(&mut self.publishers.borrow_mut(), &mut buffer) {
                    eprintln!("WebRTC session update failed: {error}");
                }
                // Enable the encoder after the video transport can forward its first keyframe.
                if handle.vision_camera.is_some()
                    && !handle.vision_started.get()
                    && session.video_connected()
                {
                    handle.vision_started.set(true);
                    active_changed = true;
                }
                if session.reclaim(Instant::now(), should_prune) {
                    let identifier = session.identifier.clone();
                    session.close().await;
                    drop(session);
                    self.remove(&identifier);
                    active_changed |= handle.vision_started.get();
                }
            }
            let update_lock = if active_changed && prune_lock.is_none() {
                self.stream_lock.try_lock().ok()
            } else {
                None
            };
            if prune_lock.is_some() || update_lock.is_some() {
                self.report_active_camera();
            }
        }
    }

    pub(super) async fn shutdown(&self) {
        self.shutting_down.set(true);
        if let Err(error) = self.network.close() {
            eprintln!("WebRTC mDNS shutdown failed: {error}");
        }
        let streams = self.streams.borrow().clone();
        for session in streams {
            session.value.lock().await.close().await;
        }
        self.streams.borrow_mut().clear();
        if let Err(error) = self.write_active_camera(None) {
            eprintln!("WebRTC Params cleanup failed: {error}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{future::Future, net::Ipv4Addr};

    const OFFER: &str = "v=0\r\no=- 1 1 IN IP4 127.0.0.1\r\ns=-\r\nt=0 0\r\na=group:BUNDLE 0\r\nm=application 9 UDP/DTLS/SCTP webrtc-datachannel\r\nc=IN IP4 0.0.0.0\r\na=ice-ufrag:abcd\r\na=ice-pwd:abcdefghijklmnopqrstuvwx\r\na=fingerprint:sha-256 00:11:22:33:44:55:66:77:88:99:AA:BB:CC:DD:EE:FF:00:11:22:33:44:55:66:77:88:99:AA:BB:CC:DD:EE:FF\r\na=setup:actpass\r\na=mid:0\r\na=sctp-port:5000\r\n";

    /// Only `maintain` starts a session's transport and drops a closed one.
    #[tokio::test]
    async fn maintenance_sleeps_without_a_session_and_wakes_for_each_new_one() -> Result<(), Error>
    {
        let app = Application::new(
            Profile {
                carrot: false,
                debug: false,
            },
            Network::owned(vec![Ipv4Addr::LOCALHOST.into()], None),
        )?;
        let request = serde_json::json!({"sdp": OFFER, "cameras": []}).to_string();
        let remote = SocketAddr::from((Ipv4Addr::LOCALHOST, 1));
        let sessions = async {
            for _ in 0..2 {
                tokio::time::sleep(Duration::from_millis(20)).await;
                assert_eq!(app.stream(&request, remote).await.status(), StatusCode::OK);
                let session = Rc::clone(&app.streams.borrow()[0]);
                while !session.value.lock().await.peers[0].active {
                    tokio::time::sleep(Duration::from_millis(1)).await;
                }
                session.value.lock().await.close().await;
                while !app.streams.borrow().is_empty() {
                    tokio::time::sleep(Duration::from_millis(1)).await;
                }
            }
        };
        let mut maintain = std::pin::pin!(app.maintain());
        tokio::select! {
            () = &mut maintain => {}
            done = tokio::time::timeout(Duration::from_secs(5), sessions) => {
                assert!(done.is_ok(), "maintenance slept through a session");
            }
        }
        let mut polls = 0;
        let counted = std::future::poll_fn(|cx| {
            polls += 1;
            maintain.as_mut().poll(cx)
        });
        let idle = tokio::time::timeout(Duration::from_millis(200), counted).await;
        // Its 5 ms loop would be polled about 40 times.
        assert!(
            idle.is_err() && polls < 10,
            "{polls} polls without a session"
        );
        Ok(())
    }
}
