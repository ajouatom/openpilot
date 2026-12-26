use super::session::{Peer, Session, Update};
use crate::{
    http::{
        Access, Policy, RequestId, failure, response_headers, static_files,
        stream::{Liveness, write},
    },
    terminal::Terminal,
};
use axum::{
    Extension,
    extract::{
        RawQuery,
        ws::{Message, WebSocket, WebSocketUpgrade},
    },
    http::{StatusCode, header},
    middleware,
    response::{IntoResponse, Redirect, Response},
    routing::get,
};
use carrot_protocol::{
    ErrorCode,
    support::{
        SupportClose, SupportError, SupportGuestCommand as GuestCommand,
        SupportGuestEvent as GuestEvent, SupportOwnerCommand as OwnerCommand,
        SupportOwnerEvent as OwnerEvent, SupportReading,
    },
};
use std::{
    collections::HashMap,
    io,
    net::Ipv4Addr,
    sync::{Arc, Weak},
    time::Duration,
};
use tokio::{
    net::TcpListener,
    sync::{Mutex, Semaphore, mpsc, watch},
    task::JoinHandle,
    time::{Instant, sleep_until, timeout},
};

#[cfg(test)]
mod tests;

#[derive(Clone)]
pub(in crate::http) struct Support(Arc<Host>);

struct Host {
    terminal: Terminal,
    owners: Arc<Semaphore>,
    changed: watch::Sender<()>,
    active: Mutex<Option<Room>>,
}

struct Room {
    session: Session,
    url: String,
    guests: HashMap<Peer, mpsc::Sender<GuestEvent>>,
    stop: watch::Sender<Option<SupportClose>>,
    server: JoinHandle<io::Result<()>>,
}

impl Room {
    fn deliver(&mut self, update: Update, changed: &watch::Sender<()>) {
        if update.changed {
            changed.send_replace(());
        }
        for (peer, event) in update.guests {
            if let Some(client) = self.guests.get(&peer)
                && client.try_send(event).is_err()
            {
                // A blocked socket must not hold the controller slot or a pending request.
                self.remove(peer, changed);
            }
        }
    }

    fn remove(&mut self, peer: Peer, changed: &watch::Sender<()>) {
        self.guests.remove(&peer);
        let update = self.session.leave(peer, Instant::now());
        self.deliver(update, changed);
    }

    async fn close(mut self, reason: SupportClose) {
        self.stop.send_replace(Some(reason));
        if timeout(Duration::from_secs(1), &mut self.server)
            .await
            .is_err()
        {
            self.server.abort();
            let _ = self.server.await;
        }
    }
}

impl Support {
    pub(in crate::http) fn new(terminal: Terminal) -> Self {
        Self(Arc::new(Host {
            terminal,
            owners: Arc::new(Semaphore::new(8)),
            changed: watch::channel(()).0,
            active: Mutex::new(None),
        }))
    }

    pub(in crate::http) async fn shutdown(&self) {
        self.0.owners.close();
        if let Some(room) = self.0.active.lock().await.take() {
            room.close(SupportClose::Stopped).await;
        }
        self.0.changed.send_replace(());
    }

    pub(super) fn owner(self, id: RequestId, ws: WebSocketUpgrade) -> Response {
        let Ok(permit) = self.0.owners.clone().try_acquire_owned() else {
            return busy(id);
        };
        bounded(ws).on_upgrade(move |mut socket| async move {
            let _permit = permit;
            self.0.owner_loop(&mut socket).await;
            let _ = write(&mut socket, Message::Close(None)).await;
        })
    }
}

fn busy(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

fn bounded(ws: WebSocketUpgrade) -> WebSocketUpgrade {
    ws.read_buffer_size(4096)
        .max_frame_size(4096)
        .max_message_size(4096)
        .write_buffer_size(0)
        .max_write_buffer_size(16384)
}

async fn send(socket: &mut WebSocket, event: impl serde::Serialize) -> Result<(), ()> {
    let text = serde_json::to_string(&event).map_err(|_| ())?;
    write(socket, Message::Text(text.into())).await
}

impl Host {
    async fn reading(&self) -> SupportReading {
        let status = self.terminal.status().await;
        SupportReading {
            alive: Some(status.alive),
            clients: Some(status.clients as u32),
            cols: Some(status.cols.into()),
            rows: Some(status.rows.into()),
        }
    }

    async fn owner_loop(self: &Arc<Self>, socket: &mut WebSocket) {
        let mut changed = self.changed.subscribe();
        let mut command = None;
        let mut liveness = Liveness::new();
        loop {
            let event = {
                let mut active = self.active.lock().await;
                if self.owners.is_closed() {
                    return;
                }
                let result = self.owner_step(&mut active, command.take()).await;
                if result.is_ok() {
                    changed.borrow_and_update();
                }
                result.unwrap_or_else(|code| OwnerEvent::Error { code })
            };
            if send(socket, event).await.is_err() {
                return;
            }
            // Control frames change nothing, so they send no new snapshot.
            command = loop {
                tokio::select! {
                    _ = changed.changed() => break None,
                    msg = socket.recv() => match msg {
                        Some(Ok(Message::Text(text))) => break Some(serde_json::from_str(&text).map_err(|_| SupportError::Invalid)),
                        Some(Ok(Message::Pong(_))) => liveness.pong(),
                        Some(Ok(Message::Ping(_))) => (),
                        _ => return,
                    },
                    _ = liveness.due() => if liveness.ping(socket).await.is_err() { return },
                }
            };
        }
    }

    async fn owner_step(
        self: &Arc<Self>,
        active: &mut Option<Room>,
        cmd: Option<Result<OwnerCommand, SupportError>>,
    ) -> Result<OwnerEvent, SupportError> {
        if active
            .as_ref()
            .is_some_and(|room| room.session.expired(Instant::now()))
        {
            self.stop(active, SupportClose::Expired).await;
        }
        let mut reveal = false;
        match cmd.transpose()? {
            Some(start @ OwnerCommand::Start { .. }) => {
                if active.is_some() {
                    return Err(SupportError::Conflict);
                }
                let session = Session::start(start, Instant::now())?;
                *active = Some(
                    self.listen(session)
                        .await
                        .map_err(|_| SupportError::Unavailable)?,
                );
                self.changed.send_replace(());
                reveal = true;
            }
            Some(OwnerCommand::Stop { session_id }) => {
                if active.as_ref().is_none_or(|r| r.session.id() != session_id) {
                    return Err(SupportError::Conflict);
                }
                self.stop(active, SupportClose::Stopped).await;
            }
            Some(decision @ OwnerCommand::Decide { .. }) => {
                let room = active.as_mut().ok_or(SupportError::Conflict)?;
                let update =
                    room.session
                        .decide(decision, &self.reading().await, Instant::now())?;
                room.deliver(update, &self.changed);
            }
            None => {}
        }
        Ok(match active {
            Some(room) => room.session.snapshot(&room.url, reveal, Instant::now()),
            None => OwnerEvent::Idle {},
        })
    }

    async fn stop(&self, active: &mut Option<Room>, reason: SupportClose) {
        if let Some(room) = active.take() {
            room.close(reason).await;
            self.changed.send_replace(());
        }
    }

    async fn listen(self: &Arc<Self>, session: Session) -> io::Result<Room> {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).await?;
        let addr = listener.local_addr()?;
        let access = Access::new(addr);
        let id = session.id().to_owned();
        let url = format!("http://{addr}/support/terminal/{id}");
        let (stop, mut stopping) = watch::channel(None);
        let guest = Guest {
            host: Arc::downgrade(self),
            id: id.clone(),
            slots: Arc::new(Semaphore::new(8)),
            stopped: stopping.clone(),
        };
        let route = format!("/ws/support_terminal/{id}");
        let app = static_files::guest_routes(&access, &id)
            .ok_or(io::ErrorKind::NotFound)?
            .route("/", access.guard(Policy::Read, get(guest_root)))
            .route(&route, access.guard(Policy::Stream, get(guest_stream)))
            .layer(Extension(guest))
            .layer(middleware::from_fn(response_headers));
        let server = tokio::spawn(async move {
            axum::serve(listener, app)
                .with_graceful_shutdown(async move {
                    let _ = stopping.changed().await;
                })
                .await
        });
        tokio::spawn(deadlines(
            Arc::downgrade(self),
            id,
            self.changed.subscribe(),
        ));
        Ok(Room {
            session,
            url,
            guests: HashMap::new(),
            stop,
            server,
        })
    }
}

// Wake only for the next actual deadline or a state change, including when
// every owner tab has left. A stale timer cannot expire a replacement room.
async fn deadlines(host: Weak<Host>, id: String, mut changed: watch::Receiver<()>) {
    loop {
        let deadline = {
            let Some(host) = host.upgrade() else { return };
            let mut active = host.active.lock().await;
            let Some(room) = active.as_mut().filter(|r| r.session.id() == id) else {
                return;
            };
            let now = Instant::now();
            if room.session.expired(now) {
                host.stop(&mut active, SupportClose::Expired).await;
                return;
            }
            let update = room.session.expire_pending(now);
            room.deliver(update, &host.changed);
            changed.borrow_and_update();
            room.session.next_deadline()
        };
        tokio::select! {
            _ = sleep_until(deadline) => {},
            update = changed.changed() => if update.is_err() { return; },
        }
    }
}

#[derive(Clone)]
struct Guest {
    host: Weak<Host>,
    id: String,
    slots: Arc<Semaphore>,
    stopped: watch::Receiver<Option<SupportClose>>,
}

async fn guest_root(
    Extension(id): Extension<RequestId>,
    Extension(guest): Extension<Guest>,
    RawQuery(query): RawQuery,
) -> Response {
    if query.is_some() || guest.stopped.borrow().is_some() {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    }
    // Only this listener knows its guest page. Never redirect to an authority
    // supplied by the caller or carry credentials in the destination.
    (
        [(header::REFERRER_POLICY, "no-referrer")],
        Redirect::temporary(&format!("/support/terminal/{}", guest.id)),
    )
        .into_response()
}

async fn guest_stream(
    Extension(id): Extension<RequestId>,
    Extension(guest): Extension<Guest>,
    RawQuery(query): RawQuery,
    ws: WebSocketUpgrade,
) -> Response {
    if query.is_some() || guest.stopped.borrow().is_some() {
        return failure(id, StatusCode::BAD_REQUEST, ErrorCode::InvalidRequest);
    }
    let Ok(permit) = guest.slots.clone().try_acquire_owned() else {
        return busy(id);
    };
    bounded(ws).on_upgrade(move |mut socket| async move {
        let _permit = permit;
        guest.serve(id.0, &mut socket).await;
        let _ = write(&mut socket, Message::Close(None)).await;
    })
}

impl Guest {
    async fn serve(mut self, peer: Peer, socket: &mut WebSocket) {
        let Some(host) = self.host.upgrade() else {
            return;
        };
        let (tx, mut events) = mpsc::channel(16);
        {
            let mut active = host.active.lock().await;
            let Some(room) = active.as_mut().filter(|r| r.session.id() == self.id) else {
                return;
            };
            room.guests.insert(peer, tx);
        }
        let auth_until = Instant::now() + Duration::from_secs(30);
        let mut authenticated = false;
        let mut liveness = Liveness::new();
        loop {
            tokio::select! {
                biased;
                _ = self.stopped.changed() => {
                    let reason = *self.stopped.borrow();
                    if let Some(reason) = reason {
                        let _ = send(socket,GuestEvent::Closed{reason}).await;
                    }
                    break;
                }
                _ = sleep_until(auth_until), if !authenticated => break,
                event = events.recv() => {
                    let Some(event) = event else {break};
                    authenticated |= matches!(event, GuestEvent::Ready{..});
                    let close = matches!(event, GuestEvent::Closed{..} | GuestEvent::Error{code:SupportError::Unavailable});
                    if send(socket,event).await.is_err() || close {break;}
                }
                _ = liveness.due() => if liveness.ping(socket).await.is_err() {break},
                msg = socket.recv() => {
                    let text = match msg {
                        Some(Ok(Message::Text(text))) => text,
                        Some(Ok(Message::Pong(_))) => {
                            liveness.pong();
                            continue;
                        }
                        Some(Ok(Message::Ping(_))) => continue,
                        _ => break,
                    };
                    let Ok(command) = serde_json::from_str::<GuestCommand>(&text) else {
                        if send(socket,GuestEvent::Error{code:SupportError::Invalid}).await.is_err() {break;}
                        continue;
                    };
                    let reading = host.reading().await;
                    let mut active = host.active.lock().await;
                    let Some(room) = active.as_mut().filter(|r|r.session.id()==self.id && r.guests.contains_key(&peer)) else {break};
                    let update = room.session.guest(peer, command, &reading, Instant::now());
                    room.deliver(update, &host.changed);
                }
            }
        }
        let mut active = host.active.lock().await;
        if let Some(room) = active.as_mut().filter(|r| r.session.id() == self.id) {
            room.remove(peer, &host.changed);
        }
    }
}
