//! 서버로 나가는 줄. 소켓에는 따로 뜬 스레드가 적는다. 받는 쪽이 늦으면 줄이 차고, 그러면 쌓인 장면을 버리고
//! 다음 혼자 풀리는 장면부터 다시 보낸다.

use std::collections::VecDeque;
use std::io::{self, Write};
use std::os::unix::net::UnixStream;
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use wire::packet::Packet;

use crate::orders::Orders;

/// 1초치. 이보다 밀리면 이어 보내는 것보다 새로 시작하는 것이 빠르다.
const LONGEST: usize = 20;

/// 이만큼 한 바이트도 받지 않으면 저쪽이 멈춘 것이다. 끝내면 서버가 다시 띄운다.
const STUCK_AFTER: Duration = Duration::from_secs(5);

/// 첫 스레드가 쥔 쪽. 버리면 줄도 닫힌다.
pub struct Outbox(Arc<Line>);

#[derive(Default)]
struct Line {
    queue: Mutex<Queue>,
    news: Condvar,
}

#[derive(Default)]
struct Queue {
    waiting: VecDeque<Waiting>,
    /// 다 보낸 자리. 장마다 새로 만들지 않는다
    spare: Vec<Vec<u8>>,
    /// 버린 장면이 있어 혼자 풀리는 장면을 기다린다
    broken: bool,
    closed: bool,
}

struct Waiting {
    bytes: Vec<u8>,
    /// 밀리면 버려도 된다. 형식과 상태는 버리지 않는다
    droppable: bool,
}

impl Outbox {
    pub fn open(socket: &UnixStream, orders: Arc<Orders>) -> io::Result<(Self, JoinHandle<()>)> {
        let mut socket = socket.try_clone()?;
        socket.set_write_timeout(Some(STUCK_AFTER))?;
        let line = Arc::new(Line::default());
        let outbox = Self(Arc::clone(&line));
        let writer = thread::Builder::new().name("vision-out".into()).spawn(move || {
            let mut sent = Vec::new();
            while let Some(next) = line.next(sent) {
                sent = next;
                if let Err(error) = socket.write_all(&sent) {
                    // 저쪽이 닫은 것은 보통 있는 일이다.
                    if !matches!(error.kind(), io::ErrorKind::BrokenPipe | io::ErrorKind::ConnectionReset) {
                        eprintln!("vision: the web server does not read: {error}");
                    }
                    break;
                }
            }
            orders.stop();
        })?;
        Ok((outbox, writer))
    }

    /// 줄에 세운다. 기다리지 않는다. 거짓이면 장면을 버렸으니 혼자 풀리는 장면이 필요하다.
    #[must_use]
    pub fn send(&self, packet: &Packet<'_>) -> bool {
        let queue = &mut *self.0.lock();
        let kept = queue.add(packet);
        self.0.news.notify_one();
        kept
    }
}

impl Drop for Outbox {
    fn drop(&mut self) {
        self.0.lock().closed = true;
        self.0.news.notify_one();
    }
}

impl Line {
    fn lock(&self) -> MutexGuard<'_, Queue> {
        self.queue.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// 다음에 보낼 것. 다 보낸 `sent`는 돌려받는다. 줄이 닫히면 남은 것은 두고 끝난다.
    fn next(&self, sent: Vec<u8>) -> Option<Vec<u8>> {
        let mut queue = self.lock();
        if queue.spare.len() < LONGEST {
            queue.spare.push(sent);
        }
        loop {
            if queue.closed {
                return None;
            }
            if let Some(next) = queue.waiting.pop_front() {
                return Some(next.bytes);
            }
            queue = self.news.wait(queue).unwrap_or_else(PoisonError::into_inner);
        }
    }
}

impl Queue {
    fn add(&mut self, packet: &Packet<'_>) -> bool {
        let (droppable, picture, key) = match packet {
            Packet::Picture { shot, .. } => (true, true, shot.key),
            Packet::Values { .. } => (true, false, false),
            Packet::Format { .. } | Packet::State(_) | Packet::Ignition(_) => (false, false, false),
        };
        if droppable && self.waiting.len() >= LONGEST {
            self.waiting.retain(|waiting| !waiting.droppable);
            self.broken = true;
        }
        if picture {
            if self.broken && !key {
                return false;
            }
            self.broken = false;
        }
        let mut bytes = self.spare.pop().unwrap_or_default();
        packet.write(&mut bytes);
        self.waiting.push_back(Waiting { bytes, droppable });
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use wire::packet::{Shot, State};

    fn picture(frame: u32, key: bool) -> Packet<'static> {
        Packet::Picture { shot: Shot { frame, key, wide: false }, values: b"v", unit: b"u" }
    }

    fn numbers(queue: &Queue) -> Vec<Option<u32>> {
        let read = |waiting: &Waiting| match Packet::read(&waiting.bytes[4..]).unwrap() {
            Packet::Picture { shot, .. } | Packet::Values { shot, .. } => Some(shot.frame),
            _ => None,
        };
        queue.waiting.iter().map(read).collect()
    }

    #[test]
    fn a_full_line_starts_again_from_a_key_picture() {
        let mut queue = Queue::default();
        assert!(queue.add(&Packet::Format { width: 1, height: 1, config: b"c" }));
        for frame in 0..19 {
            assert!(queue.add(&picture(frame, frame == 0)));
        }
        assert!(!queue.add(&picture(19, false)));
        assert!(queue.add(&Packet::State(State::NoCamera)));
        assert!(!queue.add(&picture(20, false)));
        assert_eq!(numbers(&queue), [None, None], "형식과 상태는 남는다");
        assert!(queue.add(&picture(21, true)) && queue.add(&picture(22, false)));
        assert_eq!(numbers(&queue), [None, None, Some(21), Some(22)]);
    }

    #[test]
    fn values_alone_never_ask_for_a_key_picture() {
        let mut queue = Queue::default();
        for frame in 0..50 {
            let shot = Shot { frame, ..Shot::default() };
            assert!(queue.add(&Packet::Values { shot, values: b"v" }));
        }
        assert!(queue.waiting.len() <= LONGEST);
    }

    #[test]
    fn a_reader_that_went_away_stops_the_program() {
        let (ours, theirs) = UnixStream::pair().unwrap();
        let orders = Arc::new(Orders::default());
        let (outbox, writer) = Outbox::open(&ours, Arc::clone(&orders)).unwrap();
        drop(theirs);
        let _ = outbox.send(&picture(1, true));
        writer.join().unwrap();
        assert!(orders.stopped());
    }
}
