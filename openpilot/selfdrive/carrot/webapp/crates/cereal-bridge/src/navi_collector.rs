//! Navigation frames for the HTTP process, on its demand only. The supervisor
//! supplies a private working directory and closes stdin to release the slots.
use crate::{MAX_FRAME_BYTES, NaviService, NaviSubscription, ReadError};
use std::{
    fs,
    io::{self, Cursor, IoSlice, Read, Write},
    os::unix::{fs::MetadataExt, net::UnixStream},
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

const TICK: Duration = Duration::from_millis(4);
const WRITE_LIMIT: Duration = Duration::from_millis(250);

fn send(stream: &mut UnixStream, metadata: &[u8], payload: &[u8]) -> io::Result<()> {
    let mut header = [0; 8];
    header[..4].copy_from_slice(&(metadata.len() as u32).to_be_bytes());
    header[4..].copy_from_slice(&(payload.len() as u32).to_be_bytes());
    let mut parts = &mut [
        IoSlice::new(&header),
        IoSlice::new(metadata),
        IoSlice::new(payload),
    ][..if payload.is_empty() { 2 } else { 3 }];
    let deadline = Instant::now() + WRITE_LIMIT;
    // Once any prefix is sent a timeout must close the entire connection.
    // Never skip the tail of one frame and start another on the same stream.
    while !parts.is_empty() {
        if Instant::now() >= deadline {
            return Err(io::ErrorKind::TimedOut.into());
        }
        match stream.write_vectored(parts) {
            Ok(0) => return Err(io::ErrorKind::WriteZero.into()),
            Ok(n) => IoSlice::advance_slices(&mut parts, n),
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => thread::sleep(TICK),
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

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
    if fs::metadata(".")?.mode() & 0o077 != 0 {
        return Err(io::ErrorKind::PermissionDenied.into());
    }
    let mut stream = UnixStream::connect("navi.sock")?;
    stream.set_nonblocking(true)?;
    let mut readers = Readers::default();
    let mut scratch = vec![0; MAX_FRAME_BYTES];
    let (stop, shutdown) = mpsc::channel();
    thread::spawn(move || {
        let _ = io::stdin().read(&mut [0]);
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

#[test]
fn frames_are_delimited_and_a_stalled_peer_cannot_hold_readers_forever() {
    let (mut tx, mut rx) = UnixStream::pair().unwrap();
    tx.set_nonblocking(true).unwrap();
    rx.set_read_timeout(Some(WRITE_LIMIT)).unwrap();
    send(&mut tx, b"{}", &[]).unwrap();
    send(&mut tx, b"{}", &[0xff]).unwrap();
    let mut bytes = [0; 21];
    rx.read_exact(&mut bytes).unwrap();
    assert_eq!(&bytes, b"\0\0\0\x02\0\0\0\0{}\0\0\0\x02\0\0\0\x01{}\xff");
    while tx.write(&[0; 4096]).is_ok() {}
    let error = send(&mut tx, b"{}", &[0; 4096]).unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::TimedOut);
}
