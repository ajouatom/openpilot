//! Events for other programs, only while one of them asks. The supervisor supplies
//! a private working directory and closes stdin to release the slots.
//!
//! The server asks with one bit per feed, and gets each event unread behind its
//! place in the list. However many programs share a feed, it has one reader.
use crate::{
    FEEDS, Feed, MAX_FEED_BYTES, MAX_FRAME_BYTES,
    native::Queue,
    relay::{self, send},
};
use std::{
    ffi::CString,
    io::{self, Read},
    os::unix::net::UnixStream,
    sync::mpsc::{self, RecvTimeoutError},
    thread,
    time::{Duration, Instant},
};

/// The publisher is not running, or has nothing to say.
const QUIET: Duration = Duration::from_millis(100);
/// Publishers are not in step with this reader. Do not lose a whole interval.
const EMPTY: Duration = Duration::from_millis(10);
/// Turns that are this close share one wakeup.
const TOGETHER: Duration = Duration::from_millis(2);

enum Command {
    Demand(u64),
    Stop,
}

struct Reader {
    index: usize,
    feed: &'static Feed,
    name: CString,
    queue: Option<Queue>,
    due: Instant,
    last: Instant,
}

impl Reader {
    fn open(index: usize, now: Instant) -> io::Result<Self> {
        let feed = &FEEDS[index];
        Ok(Self {
            index,
            feed,
            name: CString::new(feed.name)?,
            queue: None,
            due: now,
            last: now,
        })
    }

    fn turn(&mut self, now: Instant, stream: &mut UnixStream) -> io::Result<()> {
        let pictures = self.feed.pictures();
        if self.queue.is_none() {
            let capacity = if pictures {
                MAX_FEED_BYTES
            } else {
                MAX_FRAME_BYTES
            };
            self.queue = Queue::attach_feed(&self.name, capacity).ok();
        }
        let mut found = false;
        while let Some(queue) = &mut self.queue {
            match queue.next(!pictures) {
                Ok(Some(event)) => {
                    send(stream, &[self.index as u8], event)?;
                    found = true;
                    if pictures {
                        continue;
                    }
                }
                Ok(None) => (),
                // Overtaken by the publisher, or left behind by one that ended.
                Err(_) => self.queue = None,
            }
            break;
        }
        if found {
            self.last = now;
        }
        self.due = now
            + if found {
                self.feed.interval()
            } else if self.queue.is_none() || now - self.last > Duration::from_secs(2) {
                QUIET
            } else {
                EMPTY
            };
        Ok(())
    }
}

/// Runs in the collector process after its signal policy is set.
pub fn run() -> io::Result<()> {
    let mut stream = relay::connect("feeds.sock")?;
    stream.set_write_timeout(Some(QUIET))?;
    let (commands, next) = mpsc::channel();
    let stop = commands.clone();
    relay::when_released(move || {
        let _ = stop.send(Command::Stop);
    });
    let mut requests = stream.try_clone()?;
    thread::spawn(move || {
        let mut demand = [0; 8];
        while requests.read_exact(&mut demand).is_ok() {
            let _ = commands.send(Command::Demand(u64::from_be_bytes(demand)));
        }
        let _ = commands.send(Command::Stop);
    });
    println!("ready");
    let mut readers: Vec<Reader> = Vec::new();
    loop {
        let command = match readers.iter().map(|reader| reader.due).min() {
            // Nothing wakes this process while nobody asks.
            None => next.recv().map_err(|_| RecvTimeoutError::Disconnected),
            Some(due) => next.recv_timeout(due.saturating_duration_since(Instant::now())),
        };
        let now = Instant::now();
        match command {
            Ok(Command::Demand(demand)) => {
                let wanted = |index: usize| demand & (1 << index) != 0;
                readers.retain(|reader| wanted(reader.index));
                for index in (0..FEEDS.len()).filter(|index| wanted(*index)) {
                    if !readers.iter().any(|reader| reader.index == index) {
                        readers.push(Reader::open(index, now)?);
                    }
                }
            }
            Err(RecvTimeoutError::Timeout) => (),
            Ok(Command::Stop) | Err(RecvTimeoutError::Disconnected) => return Ok(()),
        }
        for reader in &mut readers {
            if reader.due <= now + TOGETHER {
                reader.turn(now, &mut stream)?;
            }
        }
    }
}
