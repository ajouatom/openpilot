//! What the collectors that serve on demand share: one private local stream to
//! the HTTP process, and whole frames only.
use std::{
    fs,
    io::{self, IoSlice, Read, Write},
    os::unix::{fs::MetadataExt, net::UnixStream},
    thread,
    time::{Duration, Instant},
};

pub(crate) const TICK: Duration = Duration::from_millis(4);
const WRITE_LIMIT: Duration = Duration::from_millis(250);

/// The supervisor supplies a private working directory with its socket in it.
pub(crate) fn connect(socket: &str) -> io::Result<UnixStream> {
    if fs::metadata(".")?.mode() & 0o077 != 0 {
        return Err(io::ErrorKind::PermissionDenied.into());
    }
    UnixStream::connect(socket)
}

/// The supervisor closes stdin to stop this process and release its slots.
pub(crate) fn when_released(act: impl FnOnce() + Send + 'static) {
    thread::spawn(move || {
        let _ = io::stdin().read(&mut [0]);
        act();
    });
}

pub(crate) fn send(stream: &mut UnixStream, metadata: &[u8], payload: &[u8]) -> io::Result<()> {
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
