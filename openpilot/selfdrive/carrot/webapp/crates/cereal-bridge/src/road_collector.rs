//! Road pictures for the HTTP process while somebody watches. Without a viewer
//! this process sleeps in one read and holds no queue slot.
use crate::{
    MAX_FRAME_BYTES, ReadError,
    native::Queue,
    relay::{self, TICK, send},
    road::read_road,
};
use std::{
    ffi::CStr,
    io::{self, Read},
    net::Shutdown,
    os::unix::net::UnixStream,
    thread,
    time::{Duration, Instant},
};

const RETRY: Duration = Duration::from_millis(100);

struct Source {
    name: &'static CStr,
    queue: Option<Queue>,
    retry: Option<Instant>,
}

impl Source {
    fn new(name: &'static CStr) -> Self {
        Self {
            name,
            queue: None,
            retry: None,
        }
    }

    /// An encoder may start, stop or be replaced at any time.
    fn forward(&mut self, wanted: bool, stream: &mut UnixStream) -> io::Result<()> {
        if !wanted {
            self.queue = None;
            self.retry = None;
            return Ok(());
        }
        if self.queue.is_none() && self.retry.is_none_or(|at| Instant::now() >= at) {
            self.queue = Queue::attach(self.name, MAX_FRAME_BYTES).ok();
            self.retry = Some(Instant::now() + RETRY);
        }
        while let Some(queue) = &mut self.queue {
            match queue.read(Duration::ZERO) {
                Ok(frame) => {
                    let Some(bytes) = frame.bytes else { break };
                    let sent = read_road(bytes, |header, config, data| {
                        send(stream, &[&header.to_bytes(), config].concat(), data)
                    });
                    if let Ok(sent) = sent {
                        sent?;
                    }
                }
                Err(ReadError::Decode(_)) => (),
                Err(_) => self.queue = None,
            }
        }
        Ok(())
    }
}

/// Runs in the collector process after its signal policy is set. The server
/// asks with single bytes: 0 nobody watches, 1 Carrot Vision, 2 also the small
/// recording stream.
pub fn run() -> io::Result<()> {
    let mut stream = relay::connect("road.sock")?;
    let released = stream.try_clone()?;
    relay::when_released(move || {
        let _ = released.shutdown(Shutdown::Both);
    });
    println!("ready");
    let mut vision = Source::new(c"livestreamRoadEncodeData");
    let mut small = Source::new(c"qRoadEncodeData");
    let mut demand = 0;
    let mut commands = [0; 64];
    loop {
        stream.set_nonblocking(demand != 0)?;
        match stream.read(&mut commands) {
            Ok(0) => return Ok(()),
            Ok(n) => demand = commands[n - 1],
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => thread::sleep(TICK),
            Err(e) if e.kind() == io::ErrorKind::Interrupted => (),
            Err(e) => return Err(e),
        }
        if demand > 2 {
            return Err(io::ErrorKind::InvalidData.into());
        }
        stream.set_nonblocking(true)?;
        vision.forward(demand > 0, &mut stream)?;
        small.forward(demand > 1, &mut stream)?;
    }
}
