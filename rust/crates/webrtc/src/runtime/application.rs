use super::http::{internal, reply, Reply};
use super::{Application, Profile, SessionHandle};
use crate::{
    network::Network,
    request::StreamRequest,
    session::{Publishers, Session},
    Error,
};
use hyper::StatusCode;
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
            active: Cell::new(None),
            shutting_down: Cell::new(false),
        };
        app.set_active(false);
        Ok(app)
    }

    fn set_active(&self, active: bool) {
        let Some(params) = &self.params else { return };
        if self.active.replace(Some(active)) != Some(active) {
            if let Err(error) = params.put_bool("CarrotVisionActive", active) {
                eprintln!("WebRTC Params update failed: {error}");
            }
        }
    }

    fn sync_active(&self) {
        let active = self.streams.borrow().iter().any(|session| session.road);
        self.set_active(active);
    }

    fn remove(&self, identifier: &str) {
        self.streams
            .borrow_mut()
            .retain(|session| session.identifier != identifier);
        self.sync_active();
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
    }

    pub(super) async fn stream(&self, text: &str, remote: SocketAddr) -> Reply {
        let request = match StreamRequest::parse(text, self.carrot) {
            Ok(request) => request,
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
        let road = self.carrot && request.cameras.contains(&crate::video::ipc::Camera::Road);
        let mut old = Vec::new();
        let mut foreign = Vec::new();
        for session in self.streams.borrow().iter() {
            if road && session.road {
                if session.client_key == key {
                    old.push(Rc::clone(session));
                } else {
                    foreign.push(Rc::clone(session));
                }
            } else if !self.carrot && session.client_key == key {
                old.push(Rc::clone(session));
            }
        }
        if road && !foreign.is_empty() && !request.takeover {
            return reply(StatusCode::CONFLICT, "{\"ok\": false, \"code\": \"carrot_vision_busy\", \"error\": \"Carrot Vision is already active on another client\"}".to_owned(), true, false);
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
            road: session.road,
            value: Mutex::new(session),
        });
        self.streams.borrow_mut().push(Rc::clone(&session));
        self.added.notify_one();
        self.sync_active();
        let answer = session.value.lock().await.answer(&self.network).await;
        match answer {
            Ok(answer) => reply(
                StatusCode::OK,
                serde_json::json!({"sdp": answer.sdp, "type": "answer"}).to_string(),
                true,
                true,
            ),
            Err(error) => {
                session.value.lock().await.close().await;
                self.remove(&identifier);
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
            while self.streams.borrow().is_empty() {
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
            for session in streams {
                let Ok(mut session) = session.value.try_lock() else {
                    continue;
                };
                if let Err(error) = session.drive(&mut self.publishers.borrow_mut(), &mut buffer) {
                    eprintln!("WebRTC session update failed: {error}");
                }
                if session.reclaim(Instant::now(), should_prune) {
                    let identifier = session.identifier.clone();
                    session.close().await;
                    drop(session);
                    self.remove(&identifier);
                }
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
        self.set_active(false);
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
