use super::session::{self, Peer, Plan, Session, Update};
use crate::{
    http::{
        Access, Policy, RequestId, failure, response_headers, static_files,
        stream::{Liveness, write},
    },
    remote::{Remote, Share, Tunnel},
    terminal::{Attachment, Event, Terminal},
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
        SupportGuestEvent as GuestEvent, SupportMode, SupportNotice,
        SupportOwnerCommand as OwnerCommand, SupportOwnerEvent as OwnerEvent, SupportStep,
    },
};
use std::{
    collections::HashMap,
    future::pending,
    io,
    net::Ipv4Addr,
    sync::{Arc, Mutex as Lock, Weak},
    time::Duration,
};
use tokio::{
    net::TcpListener,
    sync::{Mutex, Semaphore, mpsc, watch},
    task::{AbortHandle, JoinHandle},
    time::{Instant, sleep, sleep_until, timeout},
};

#[cfg(test)]
mod tests;

const OWNERS: usize = 8;
const CHUNK: usize = 16 * 1024;
/// A guest starts with the last screens, not with everything the owner can scroll to.
const HISTORY: usize = 64 * 1024;
/// A shell that ends at once must not be opened in a tight loop.
const REOPEN: Duration = Duration::from_secs(1);
/// The last words still travel through the tunnel.
const FAREWELL: Duration = Duration::from_millis(200);

#[derive(Clone)]
pub(in crate::http) struct Support(Arc<Host>);

struct Host {
    terminal: Terminal,
    remote: Option<Remote>,
    owners: Arc<Semaphore>,
    changed: watch::Sender<()>,
    /// What a guest is writing.
    draft: watch::Sender<String>,
    /// What the owner is writing.
    writing: watch::Sender<String>,
    progress: Lock<(SupportStep, Option<u32>)>,
    stage: Mutex<Stage>,
}

enum Stage {
    Idle(Option<SupportStep>),
    Starting { id: String, task: AbortHandle },
    Active(Room),
}

impl Stage {
    fn room(&mut self, id: &str) -> Option<&mut Room> {
        match self {
            Self::Active(room) if room.session.id() == id => Some(room),
            _ => None,
        }
    }
}

struct Room {
    session: Session,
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
    /// Without `remote` the guest page only opens on this computer.
    pub(in crate::http) fn new(terminal: Terminal, remote: Option<Remote>) -> Self {
        Self(Arc::new(Host {
            terminal,
            remote,
            owners: Arc::new(Semaphore::new(OWNERS)),
            changed: watch::channel(()).0,
            draft: watch::channel(String::new()).0,
            writing: watch::channel(String::new()).0,
            progress: Lock::new((SupportStep::Page, None)),
            stage: Mutex::new(Stage::Idle(None)),
        }))
    }

    pub(in crate::http) async fn shutdown(&self) {
        self.0.owners.close();
        let mut stage = self.0.stage.lock().await;
        self.0.stop(&mut stage, SupportClose::Stopped).await;
        self.0.changed.send_replace(());
    }

    pub(super) fn owner(self, id: RequestId, ws: WebSocketUpgrade) -> Response {
        let Ok(permit) = self.0.owners.clone().try_acquire_owned() else {
            return busy(id);
        };
        ws.read_buffer_size(4096)
            .max_frame_size(4096)
            .max_message_size(4096)
            .write_buffer_size(0)
            .max_write_buffer_size(256 * 1024)
            .on_upgrade(move |mut socket| async move {
                self.0.attend().await;
                self.0.owner_loop(&mut socket).await;
                let _ = write(&mut socket, Message::Close(None)).await;
                drop(permit);
                self.0.attend().await;
            })
    }
}

fn busy(id: RequestId) -> Response {
    failure(id, StatusCode::SERVICE_UNAVAILABLE, ErrorCode::Unavailable)
}

async fn send(socket: &mut WebSocket, event: impl serde::Serialize) -> Result<(), ()> {
    let text = serde_json::to_string(&event).map_err(|_| ())?;
    write(socket, Message::Text(text.into())).await
}

impl Host {
    /// Guests learn whether anyone can see what they do.
    async fn attend(&self) {
        if let Stage::Active(room) = &mut *self.stage.lock().await {
            let present = self.owners.available_permits() < OWNERS;
            let update = room.session.attend(present, Instant::now());
            room.deliver(update, &self.changed);
        }
    }

    async fn owner_loop(self: &Arc<Self>, socket: &mut WebSocket) {
        let mut changed = self.changed.subscribe();
        let mut draft = self.draft.subscribe();
        let mut command = None;
        let mut liveness = Liveness::new();
        loop {
            let event = {
                let mut stage = self.stage.lock().await;
                if self.owners.is_closed() {
                    return;
                }
                let result = self.owner_step(&mut stage, command.take()).await;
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
                    _ = draft.changed() => {
                        let text = draft.borrow_and_update().clone();
                        if send(socket, OwnerEvent::Typing { text }).await.is_err() {
                            return;
                        }
                    }
                    msg = socket.recv() => match msg {
                        Some(Ok(Message::Text(text))) => match serde_json::from_str(&text) {
                            Ok(OwnerCommand::Typing { text }) => self.wrote(&text).await,
                            command => break Some(command.map_err(|_| SupportError::Invalid)),
                        },
                        Some(Ok(Message::Pong(_))) => liveness.pong(),
                        Some(Ok(Message::Ping(_))) => (),
                        _ => return,
                    },
                    _ = liveness.due() => if liveness.ping(socket).await.is_err() { return },
                }
            };
        }
    }

    async fn wrote(&self, text: &str) {
        let stage = self.stage.lock().await;
        if matches!(&*stage, Stage::Active(room) if room.session.mode() == SupportMode::AllowAll) {
            self.writing.send_replace(session::draft(text));
        }
    }

    async fn owner_step(
        self: &Arc<Self>,
        stage: &mut Stage,
        cmd: Option<Result<OwnerCommand, SupportError>>,
    ) -> Result<OwnerEvent, SupportError> {
        if matches!(stage, Stage::Active(room) if room.session.expired(Instant::now())) {
            self.stop(stage, SupportClose::Expired).await;
        }
        match cmd.transpose()? {
            Some(start @ OwnerCommand::Start { .. }) => {
                if !matches!(stage, Stage::Idle(_)) {
                    return Err(SupportError::Conflict);
                }
                *stage = self.start(Plan::new(start)?);
                self.changed.send_replace(());
            }
            Some(OwnerCommand::Stop { session_id }) => {
                match stage {
                    Stage::Starting { id, .. } if *id == session_id => {}
                    Stage::Active(room) if room.session.id() == session_id => {}
                    _ => return Err(SupportError::Conflict),
                }
                self.stop(stage, SupportClose::Stopped).await;
            }
            Some(decision @ OwnerCommand::Decide { .. }) => {
                let Stage::Active(room) = stage else {
                    return Err(SupportError::Conflict);
                };
                let update = room.session.decide(decision, Instant::now())?;
                self.apply(room, update).await;
            }
            Some(OwnerCommand::Typing { .. }) | None => {}
        }
        Ok(match stage {
            Stage::Idle(failed) => OwnerEvent::Idle { failed: *failed },
            Stage::Starting { id, .. } => {
                let (step, percent) = *self.progress.lock().unwrap();
                OwnerEvent::Starting {
                    session_id: id.clone(),
                    step,
                    percent,
                }
            }
            Stage::Active(room) => room.session.snapshot(Instant::now()),
        })
    }

    async fn apply(&self, room: &mut Room, mut update: Update) {
        if let Some(mut run) = update.run.take() {
            let input = std::mem::take(&mut run.input);
            if run.clears {
                self.terminal.forget().await;
            }
            let typed = self.terminal.input(input).await.is_ok();
            update.guests.push(run.finish(typed));
        }
        room.deliver(update, &self.changed);
    }

    async fn stop(&self, stage: &mut Stage, reason: SupportClose) {
        match std::mem::replace(stage, Stage::Idle(None)) {
            Stage::Idle(failed) => {
                *stage = Stage::Idle(failed);
                return;
            }
            // Dropping the work ends the download or the tunnel with it.
            Stage::Starting { task, .. } => task.abort(),
            Stage::Active(room) => room.close(reason).await,
        }
        self.draft.send_replace(String::new());
        self.writing.send_replace(String::new());
        self.changed.send_replace(());
    }

    async fn stop_session(&self, id: &str, reason: SupportClose) {
        let mut stage = self.stage.lock().await;
        if stage.room(id).is_some() {
            self.stop(&mut stage, reason).await;
        }
    }

    fn advance(&self, step: SupportStep, percent: Option<u32>) {
        *self.progress.lock().unwrap() = (step, percent);
        self.changed.send_replace(());
    }

    /// The tunnel takes seconds, a first download minutes. The owner can stop either.
    fn start(self: &Arc<Self>, plan: Plan) -> Stage {
        *self.progress.lock().unwrap() = (SupportStep::Page, None);
        let id = plan.id.clone();
        let host = self.clone();
        let task = tokio::spawn(async move {
            let id = plan.id.clone();
            let result = host.launch(plan).await;
            let mut stage = host.stage.lock().await;
            if !matches!(&*stage, Stage::Starting { id: current, .. } if *current == id) {
                return;
            }
            *stage = match result {
                Ok(room) => Stage::Active(room),
                Err(step) => Stage::Idle(Some(step)),
            };
            host.changed.send_replace(());
            if let Stage::Active(room) = &mut *stage {
                // The owner may have left while this took its time.
                let present = host.owners.available_permits() < OWNERS;
                room.session.attend(present, Instant::now());
                if matches!(room.session.notice, SupportNotice::Sending) {
                    tokio::spawn(announce(host.clone(), id.clone()));
                }
                let changed = host.changed.subscribe();
                tokio::spawn(deadlines(Arc::downgrade(&host), id, changed));
            }
        });
        Stage::Starting {
            id,
            task: task.abort_handle(),
        }
    }

    async fn launch(self: &Arc<Self>, plan: Plan) -> Result<Room, SupportStep> {
        let page = |_| SupportStep::Page;
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))
            .await
            .map_err(page)?;
        let addr = listener.local_addr().map_err(page)?;
        // Until it is served, a visitor waits in the queue of this listener.
        let tunnel = match &self.remote {
            Some(remote) => Some(
                remote
                    .open(addr.port(), |step, percent| self.advance(step, percent))
                    .await?,
            ),
            None => None,
        };
        let (access, notice) = match (&tunnel, &self.remote) {
            (Some(tunnel), Some(remote)) if remote.announces() => {
                (Access::public(&tunnel.host), SupportNotice::Sending)
            }
            (Some(tunnel), _) => (Access::public(&tunnel.host), SupportNotice::Off),
            _ => (Access::new(addr), SupportNotice::Off),
        };
        let id = plan.id.clone();
        let url = format!("{}/support/terminal/{id}", access.origin);
        let session =
            Session::start(plan, url, notice, Instant::now()).map_err(|_| SupportStep::Page)?;
        let (stop, mut stopping) = watch::channel(None);
        let guest = Guest {
            host: Arc::downgrade(self),
            id: id.clone(),
            slots: Arc::new(Semaphore::new(8)),
            stopped: stopping.clone(),
        };
        let route = format!("/ws/support_terminal/{id}");
        let app = static_files::guest_routes(&access, &id)
            .ok_or(SupportStep::Page)?
            .route("/", access.guard(Policy::Read, get(guest_root)))
            .route(&route, access.guard(Policy::Stream, get(guest_stream)))
            .layer(Extension(guest))
            .layer(middleware::from_fn(response_headers));
        if let Some(tunnel) = tunnel {
            tokio::spawn(hold(Arc::downgrade(self), id, tunnel, stopping.clone()));
        }
        let server = tokio::spawn(async move {
            axum::serve(listener, app)
                .with_graceful_shutdown(async move {
                    let _ = stopping.changed().await;
                })
                .await
        });
        Ok(Room {
            session,
            guests: HashMap::new(),
            stop,
            server,
        })
    }
}

/// Keep the tunnel for as long as its room, and the room no longer than its tunnel.
async fn hold(
    host: Weak<Host>,
    id: String,
    mut tunnel: Tunnel,
    mut stopping: watch::Receiver<Option<SupportClose>>,
) {
    tokio::select! {
        () = tunnel.ended() => if let Some(host) = host.upgrade() {
            eprintln!("the support tunnel has ended");
            host.stop_session(&id, SupportClose::Stopped).await;
        },
        _ = stopping.changed() => sleep(FAREWELL).await,
    }
}

async fn announce(host: Arc<Host>, id: String) {
    let Some(remote) = host.remote.clone() else {
        return;
    };
    let shown = id.clone();
    let work = {
        let mut stage = host.stage.lock().await;
        let Some(room) = stage.room(&id) else { return };
        let session = &room.session;
        let plan = session.plan();
        let (url, pin) = (session.url().to_owned(), session.pin().to_owned());
        let (ttl, mode, timeout) = (plan.ttl, plan.mode, plan.timeout);
        let note = plan.note.clone();
        move || {
            remote.announce(&Share {
                id: &shown,
                url: &url,
                pin: &pin,
                minutes: ttl / 60,
                mode,
                timeout,
                note: &note,
            })
        }
    };
    let sent = tokio::task::spawn_blocking(work).await.unwrap_or(false);
    if let Some(room) = host.stage.lock().await.room(&id) {
        room.session.notice = if sent {
            SupportNotice::Sent
        } else {
            SupportNotice::Failed
        };
        host.changed.send_replace(());
    }
}

// Wake only for the next actual deadline or a state change, including when
// every owner tab has left. A stale timer cannot expire a replacement room.
async fn deadlines(host: Weak<Host>, id: String, mut changed: watch::Receiver<()>) {
    loop {
        let deadline = {
            let Some(host) = host.upgrade() else { return };
            let mut stage = host.stage.lock().await;
            let Some(room) = stage.room(&id) else {
                return;
            };
            let now = Instant::now();
            if room.session.expired(now) {
                host.stop(&mut stage, SupportClose::Expired).await;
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
    // The longest command, escaped, still fits one message.
    ws.read_buffer_size(4096)
        .max_frame_size(2 * CHUNK)
        .max_message_size(2 * CHUNK)
        .write_buffer_size(0)
        .max_write_buffer_size(CHUNK + 1024)
        .on_upgrade(move |mut socket| async move {
            let _permit = permit;
            guest.serve(id.0, &mut socket).await;
            let _ = write(&mut socket, Message::Close(None)).await;
        })
}

/// The end of the output, from the start of a line.
fn recent(history: &[u8]) -> &[u8] {
    if history.len() <= HISTORY {
        return history;
    }
    let tail = &history[history.len() - HISTORY..];
    let line = tail.iter().position(|&byte| byte == b'\n');
    &tail[line.map_or(0, |index| index + 1)..]
}

async fn show(socket: &mut WebSocket, tab: &mut Attachment) -> Result<(), ()> {
    let screen = GuestEvent::Screen {
        cols: tab.status.cols.into(),
        rows: tab.status.rows.into(),
    };
    send(socket, screen).await?;
    let history = std::mem::take(&mut tab.history);
    for chunk in recent(&history).chunks(CHUNK) {
        write(socket, Message::Binary(chunk.to_vec().into())).await?;
    }
    Ok(())
}

async fn output(tab: &mut Option<Attachment>) -> io::Result<Option<Event>> {
    match tab {
        Some(tab) => tab.read().await,
        None => pending().await,
    }
}

impl Guest {
    async fn serve(mut self, peer: Peer, socket: &mut WebSocket) {
        let Some(host) = self.host.upgrade() else {
            return;
        };
        let (tx, mut events) = mpsc::channel(16);
        {
            let mut stage = host.stage.lock().await;
            let Some(room) = stage.room(&self.id) else {
                return;
            };
            room.guests.insert(peer, tx);
        }
        let auth_until = Instant::now() + Duration::from_secs(30);
        let mut authenticated = false;
        let mut liveness = Liveness::new();
        let mut tab: Option<Attachment> = None;
        let mut writing = host.writing.subscribe();
        let mut open_at = Instant::now();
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
                _ = writing.changed(), if authenticated => {
                    let text = writing.borrow_and_update().clone();
                    if send(socket, GuestEvent::Typing { text }).await.is_err() {break;}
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
                    let mut stage = host.stage.lock().await;
                    let Some(room) = stage.room(&self.id).filter(|r| r.guests.contains_key(&peer)) else {break};
                    let refused = match serde_json::from_str::<GuestCommand>(&text) {
                        Ok(GuestCommand::Input { data }) => match room.session.types(peer, Instant::now()) {
                            Ok(()) => {
                                drop(stage);
                                type_into(&mut tab, data).await.err()
                            }
                            Err(code) => Some(code),
                        },
                        Ok(GuestCommand::Typing { text }) => {
                            if let Some(text) = room.session.draft(peer, &text) {
                                host.draft.send_replace(text);
                            }
                            None
                        }
                        Ok(GuestCommand::Stop) if room.session.joined(peer) => {
                            // The room waits for its sockets, this one among them.
                            let (host, id) = (host.clone(), self.id.clone());
                            tokio::spawn(async move {
                                host.stop_session(&id, SupportClose::Stopped).await;
                            });
                            None
                        }
                        Ok(command) => {
                            let update = room.session.guest(peer, command, Instant::now());
                            host.apply(room, update).await;
                            None
                        }
                        Err(_) => Some(SupportError::Invalid),
                    };
                    if let Some(code) = refused && send(socket, GuestEvent::Error { code }).await.is_err() {
                        break;
                    }
                }
                _ = sleep_until(open_at), if authenticated && tab.is_none() => {
                    open_at = Instant::now() + REOPEN;
                    if let Ok(mut opened) = host.terminal.attach(100, 30).await {
                        if show(socket, &mut opened).await.is_err() {break;}
                        tab = Some(opened);
                    }
                }
                event = output(&mut tab) => {
                    let sent = match event {
                        Ok(Some(Event::Output(bytes))) => write(socket, Message::Binary(bytes.to_vec().into())).await,
                        Ok(Some(Event::Resize { cols, rows })) => {
                            send(socket, GuestEvent::Resize { cols: cols.into(), rows: rows.into() }).await
                        }
                        Ok(Some(Event::Path(_))) => Ok(()),
                        // The shell has ended, or this link fell behind. Start on a new screen.
                        Ok(None) | Err(_) => {
                            tab = None;
                            Ok(())
                        }
                    };
                    if sent.is_err() {break;}
                }
            }
        }
        let mut stage = host.stage.lock().await;
        if let Some(room) = stage.room(&self.id) {
            if room.session.draft(peer, "").is_some() {
                host.draft.send_replace(String::new());
            }
            room.remove(peer, &host.changed);
        }
    }
}

async fn type_into(tab: &mut Option<Attachment>, data: String) -> Result<(), SupportError> {
    let Some(active) = tab else {
        return Err(SupportError::Busy);
    };
    match active.input(data.into_bytes()).await {
        Ok(()) => Ok(()),
        Err(error) if error.kind() == io::ErrorKind::InvalidInput => Err(SupportError::Invalid),
        Err(_) => Err(SupportError::Busy),
    }
}
