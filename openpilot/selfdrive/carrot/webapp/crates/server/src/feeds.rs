//! The car's readings for other programs. One collector reads each asked queue
//! once, however many programs watch it, and none while nobody does. An event is
//! put into each form at most once, and every client shares the result.
use crate::http::stream::{Liveness, write};
use axum::{
    body::Bytes,
    extract::ws::{CloseFrame, Message, WebSocket, WebSocketUpgrade},
    response::Response,
};
use cereal_bridge::{FEEDS, MAX_FEED_BYTES};
use std::{
    collections::VecDeque,
    io,
    sync::{Arc, Mutex},
    time::Duration,
};
use tokio::{
    io::{AsyncReadExt, AsyncWriteExt, BufReader},
    net::{UnixListener, UnixStream},
    sync::{Notify, Semaphore, watch},
    time::{Instant, sleep, timeout},
};

mod road;
#[cfg(test)]
mod tests;

const CLIENTS: usize = 16;
/// A page that reloads, or a program that reconnects, keeps its reader slots.
const LINGER: Duration = Duration::from_secs(5);
/// What changes within one display tick shares a message.
const TICK: Duration = Duration::from_millis(6);
/// Pictures build on each other, so they wait in order, but not forever.
const PICTURES: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// The cereal event as it is.
    Event,
    /// The same behind the length of its service name and the name.
    Named,
    Compact,
    Json,
    Road,
}

#[derive(Clone)]
pub struct FeedHub {
    clients: Arc<Mutex<Vec<Arc<Client>>>>,
    demand: watch::Sender<u64>,
    seats: Arc<Semaphore>,
}

struct Client {
    wanted: u64,
    format: Format,
    period: Option<Duration>,
    waiting: Mutex<Waiting>,
    wake: Notify,
}

#[derive(Default)]
struct Waiting {
    messages: VecDeque<(usize, Message)>,
    next: Vec<(usize, Instant)>,
}

impl Client {
    fn new(wanted: &[usize], format: Format, hz: Option<u16>) -> Self {
        Self {
            wanted: wanted.iter().fold(0, |all, index| all | 1 << index),
            format,
            period: hz.map(|hz| Duration::from_secs(1) / hz.into()),
            waiting: Mutex::default(),
            wake: Notify::new(),
        }
    }

    fn wants(&self, index: usize) -> bool {
        self.wanted & (1 << index) != 0
    }

    /// Counts the event against the rate that the client asked for.
    fn due(&self, index: usize, now: Instant) -> bool {
        let Some(period) = self.period else {
            return true;
        };
        let next = &mut self.waiting.lock().unwrap().next;
        let Some((_, at)) = next.iter_mut().find(|(feed, _)| *feed == index) else {
            next.push((index, now + period));
            return true;
        };
        // Events come in steps of their own. Late ones do not lower the rate.
        if now + Duration::from_millis(2) < *at {
            return false;
        }
        *at = (*at + period).max(now);
        true
    }

    fn put(&self, index: usize, message: Message) {
        let messages = &mut self.waiting.lock().unwrap().messages;
        if self.format != Format::Road {
            // A slow client gets the newest of each feed and nothing older.
            messages.retain(|(feed, _)| *feed != index);
        } else if messages.len() == PICTURES {
            messages.pop_front();
        }
        messages.push_back((index, message));
        self.wake.notify_one();
    }

    fn take(&self) -> Option<Message> {
        let messages = &mut self.waiting.lock().unwrap().messages;
        if self.format == Format::Compact {
            let frames: Vec<_> = messages
                .drain(..)
                .map(|(_, frame)| frame.into_data())
                .collect();
            return (!frames.is_empty()).then(|| {
                Message::binary(cereal_bridge::batch(frames.iter().map(|frame| &frame[..])))
            });
        }
        let (_, message) = messages.pop_front()?;
        if !messages.is_empty() {
            self.wake.notify_one();
        }
        Some(message)
    }

    async fn serve(&self, socket: &mut WebSocket, hello: String) -> Result<(), ()> {
        write(socket, Message::text(hello)).await?;
        let mut liveness = Liveness::new();
        loop {
            tokio::select! {
                received = socket.recv() => match received {
                    Some(Ok(Message::Pong(_))) => liveness.pong(),
                    Some(Ok(Message::Close(_)) | Err(_)) | None => return Ok(()),
                    // Nothing is asked over the socket. Axum answers a ping.
                    Some(Ok(_)) => (),
                },
                _ = liveness.due() => liveness.ping(socket).await?,
                () = self.wake.notified() => {
                    if self.format == Format::Compact {
                        sleep(TICK).await;
                    }
                    if let Some(message) = self.take() {
                        write(socket, message).await?;
                    }
                }
            }
        }
    }
}

/// Ends the client's part of the demand however its connection ends.
struct Seat(FeedHub, Arc<Client>);

impl Drop for Seat {
    fn drop(&mut self) {
        self.0
            .change(|clients| clients.retain(|client| !Arc::ptr_eq(client, &self.1)));
    }
}

impl FeedHub {
    /// Signal true or drop the last sender to end the returned runner.
    pub fn supervised(
        listener: UnixListener,
        mut stop: watch::Receiver<bool>,
    ) -> (Self, impl Future<Output = io::Result<()>>) {
        let hub = Self {
            clients: Arc::default(),
            demand: watch::Sender::new(0),
            seats: Arc::new(Semaphore::new(CLIENTS)),
        };
        let service = hub.clone();
        let run = async move {
            tokio::select! {
                biased;
                _ = stop.wait_for(|stop| *stop) => Ok(()),
                () = service.collect(listener) => Ok(()),
            }
        };
        (hub, run)
    }

    /// The supervisor starts another collector when one ends.
    async fn collect(&self, listener: UnixListener) {
        loop {
            let accepted = listener.accept().await;
            if let Err(error) = &accepted {
                eprintln!("cannot accept the feed collector: {error}");
                sleep(Duration::from_secs(1)).await;
            }
            if let Ok((stream, _)) = accepted {
                let _ = self.relay(stream).await;
            }
        }
    }

    /// None if too many programs are connected.
    pub fn open(
        &self,
        wanted: &[usize],
        format: Format,
        hz: Option<u16>,
        hello: String,
        ws: WebSocketUpgrade,
    ) -> Option<Response> {
        let seat = self.seats.clone().try_acquire_owned().ok()?;
        let client = Arc::new(Client::new(wanted, format, hz));
        let hub = self.clone();
        let serve = move |mut socket: WebSocket| async move {
            let _seat = seat;
            let client = hub.join(client);
            if client.1.serve(&mut socket, hello).await.is_err() {
                let reason = match format {
                    Format::Road => "camera_send_timeout",
                    _ => "state_send_timeout",
                };
                let close = Message::Close(Some(CloseFrame {
                    code: 1011,
                    reason: reason.into(),
                }));
                let _ = timeout(Duration::from_millis(100), socket.send(close)).await;
            }
        };
        Some(
            ws.read_buffer_size(4096)
                .max_message_size(1024)
                .max_frame_size(1024)
                .write_buffer_size(0)
                .max_write_buffer_size(2 * MAX_FEED_BYTES)
                .on_upgrade(serve),
        )
    }

    fn join(&self, client: Arc<Client>) -> Seat {
        self.change(|clients| clients.push(client.clone()));
        Seat(self.clone(), client)
    }

    fn change(&self, change: impl FnOnce(&mut Vec<Arc<Client>>)) {
        let mut clients = self.clients.lock().unwrap();
        change(&mut clients);
        let demand = clients.iter().fold(0, |all, client| all | client.wanted);
        self.demand
            .send_if_modified(|current| std::mem::replace(current, demand) != demand);
    }

    async fn relay(&self, stream: UnixStream) -> io::Result<()> {
        let (read, write) = stream.into_split();
        tokio::select! {
            result = self.ask(write) => result,
            result = self.receive(BufReader::with_capacity(64 * 1024, read)) => result,
        }
    }

    async fn ask(&self, mut to: impl AsyncWriteExt + Unpin) -> io::Result<()> {
        let mut demand = self.demand.subscribe();
        let mut asked = 0;
        loop {
            let wanted = *demand.borrow_and_update();
            if wanted & !asked != 0 {
                asked |= wanted;
                to.write_u64(asked).await?;
            }
            let changed = if asked == wanted {
                demand.changed().await
            } else {
                match timeout(LINGER, demand.changed()).await {
                    Ok(changed) => changed,
                    Err(_) => {
                        asked = wanted;
                        to.write_u64(asked).await?;
                        Ok(())
                    }
                }
            };
            changed.map_err(io::Error::other)?;
        }
    }

    async fn receive(&self, mut from: impl AsyncReadExt + Unpin) -> io::Result<()> {
        let mut forms = Forms::default();
        loop {
            let named = from.read_u32().await?;
            let size = from.read_u32().await? as usize;
            if named != 1 || size > MAX_FEED_BYTES {
                return Err(io::ErrorKind::InvalidData.into());
            }
            let index = usize::from(from.read_u8().await?);
            let mut event = vec![0; size];
            from.read_exact(&mut event).await?;
            if index >= FEEDS.len() {
                return Err(io::ErrorKind::InvalidData.into());
            }
            self.share(index, event.into(), &mut forms);
        }
    }

    fn share(&self, index: usize, event: Bytes, forms: &mut Forms) {
        let now = Instant::now();
        let mut made: Vec<(Format, Option<Message>)> = Vec::new();
        for client in self.clients.lock().unwrap().iter() {
            if !client.wants(index) || !client.due(index, now) {
                continue;
            }
            let known = made.iter().position(|(format, _)| *format == client.format);
            let place = known.unwrap_or_else(|| {
                made.push((client.format, forms.make(client.format, index, &event)));
                made.len() - 1
            });
            if let Some(message) = &made[place].1 {
                client.put(index, message.clone());
            }
        }
    }
}

/// What a form needs to remember between events.
struct Forms {
    sequence: [u16; FEEDS.len()],
    road: road::Road,
}

impl Default for Forms {
    fn default() -> Self {
        Self {
            sequence: [0; FEEDS.len()],
            road: road::Road::default(),
        }
    }
}

impl Forms {
    fn make(&mut self, format: Format, index: usize, event: &Bytes) -> Option<Message> {
        let feed = &FEEDS[index];
        Some(match format {
            Format::Event => Message::Binary(event.clone()),
            Format::Named => {
                let mut named = Vec::with_capacity(1 + feed.name.len() + event.len());
                named.push(feed.name.len() as u8);
                named.extend_from_slice(feed.name.as_bytes());
                named.extend_from_slice(event);
                Message::binary(named)
            }
            Format::Compact => {
                let sequence = self.sequence[index].wrapping_add(1);
                let frame = feed.compact(event, sequence)?;
                self.sequence[index] = sequence;
                Message::binary(frame)
            }
            Format::Json => Message::text(feed.json(event)?),
            Format::Road => Message::binary(self.road.pack(feed.name, event)?),
        })
    }
}
