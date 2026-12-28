//! Navigation frames for the HTTP process, on its demand only. The supervisor
//! supplies a private working directory and closes stdin to release the slots.
use crate::{
    MAX_FRAME_BYTES, NaviService, NaviSubscription, ReadError,
    relay::{self, TICK, send},
};
use std::{
    io::{self, Cursor, Read},
    os::unix::net::UnixStream,
    sync::mpsc,
    time::{Duration, Instant},
};

#[derive(Default)]
struct Readers {
    demand: u8,
    state: Option<NaviSubscription>,
    media: Option<NaviSubscription>,
    retry: Option<Instant>,
}

impl Readers {
    fn demand(&mut self, next: u8) -> io::Result<()> {
        if next > 2 {
            return Err(io::ErrorKind::InvalidData.into());
        }
        if next != self.demand {
            self.demand = next;
            self.retry = None;
            if next < 2 {
                self.media = None;
            }
            if next == 0 {
                self.state = None;
            }
        }
        Ok(())
    }

    fn attach(&mut self, stream: &mut UnixStream) -> io::Result<()> {
        if self.demand == 0 || self.retry.is_some_and(|retry| Instant::now() < retry) {
            return Ok(());
        }
        let both = self.state.is_some() && self.media.is_some();
        if self.state.is_none() {
            self.state = NaviSubscription::attach(NaviService::State).ok();
        }
        if self.demand == 2 && self.media.is_none() {
            self.media = NaviSubscription::attach(NaviService::Media).ok();
        }
        if self.state.is_none() || (self.demand == 2 && self.media.is_none()) {
            self.retry = Some(Instant::now() + Duration::from_millis(100));
        } else if self.demand == 2 && !both {
            send(stream, br#"{"type":"subscribed"}"#, &[])?;
        }
        Ok(())
    }
}

fn collect(
    reader: &mut Option<NaviSubscription>,
    stream: &mut UnixStream,
    scratch: &mut [u8],
    limit: usize,
) -> io::Result<()> {
    let Some(queue) = reader else { return Ok(()) };
    let start = Instant::now();
    for _ in 0..limit {
        match queue.poll(|metadata, payload| {
            // Fixed-capacity output bounds escaping and nested list expansion.
            // A failed projection is discarded before sending any header bytes.
            let mut cursor = Cursor::new(&mut *scratch);
            if serde_json::to_writer(&mut cursor, &metadata).is_err() {
                return Ok(());
            }
            let len = cursor.position() as usize;
            send(stream, &scratch[..len], payload)
        }) {
            Ok(Some(sent)) => sent?,
            Ok(None) => break,
            Err(ReadError::Decode(_)) => (),
            Err(_) => {
                *reader = None;
                break;
            }
        }
        if start.elapsed() >= TICK {
            break;
        }
    }
    Ok(())
}

/// Runs in the collector process after its signal policy is set.
pub fn run() -> io::Result<()> {
    let mut stream = relay::connect("navi.sock")?;
    stream.set_nonblocking(true)?;
    let mut readers = Readers::default();
    let mut scratch = vec![0; MAX_FRAME_BYTES];
    let (stop, shutdown) = mpsc::channel();
    relay::when_released(move || {
        let _ = stop.send(());
    });
    println!("ready");
    let mut commands = [0; 64];
    while shutdown.recv_timeout(TICK) == Err(mpsc::RecvTimeoutError::Timeout) {
        match stream.read(&mut commands) {
            Ok(0) => break,
            Ok(n) => {
                for &next in &commands[..n] {
                    readers.demand(next)?;
                }
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => (),
            Err(e) => return Err(e),
        }
        readers.attach(&mut stream)?;
        collect(&mut readers.state, &mut stream, &mut scratch, 4)?;
        collect(&mut readers.media, &mut stream, &mut scratch, 32)?;
    }
    Ok(())
}
