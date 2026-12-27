//! 서버가 시키는 것과 끝내라는 신호. 첫 스레드는 장마다 한 번씩 들여다본다.

use std::io::{self, Read};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::os::unix::net::UnixStream;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::thread::{self, JoinHandle};

use wire::packet::Order;

#[derive(Debug, Default)]
pub struct Orders {
    stop: AtomicBool,
    key: AtomicBool,
    /// 0 이면 새로 시킨 것이 없다
    bitrate: AtomicU32,
}

impl Orders {
    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }

    pub fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    pub fn take_key(&self) -> bool {
        self.key.swap(false, Ordering::Relaxed)
    }

    pub fn take_bitrate(&self) -> Option<u32> {
        Some(self.bitrate.swap(0, Ordering::Relaxed)).filter(|bitrate| *bitrate > 0)
    }

    fn follow(&self, order: Order) {
        match order {
            Order::KeyFrame => self.key.store(true, Ordering::Relaxed),
            Order::Bitrate(bitrate) => self.bitrate.store(bitrate, Ordering::Relaxed),
        }
    }
}

/// 소켓이 닫히거나 신호가 올 때까지 듣는다. 신호는 이 앞에 막아 두었어야 한다.
pub fn listen(socket: &UnixStream, orders: Arc<Orders>) -> io::Result<JoinHandle<()>> {
    let (socket, signals) = (socket.try_clone()?, stop_signals()?);
    thread::Builder::new().name("vision-orders".into()).spawn(move || {
        // 어떻게 끝나든 첫 스레드도 끝낸다.
        if let Err(error) = hear(&socket, &signals, &orders) {
            eprintln!("vision: orders: {error}");
        }
        orders.stop();
    })
}

fn hear(mut socket: &UnixStream, signals: &OwnedFd, orders: &Orders) -> io::Result<()> {
    let (mut held, mut len) = ([0; Order::LEN], 0);
    loop {
        let ask = |fd| libc::pollfd { fd, events: libc::POLLIN, revents: 0 };
        let mut both = [ask(socket.as_raw_fd()), ask(signals.as_raw_fd())];
        // SAFETY: 두 칸을 주고 두 칸이라고 적었다.
        if unsafe { libc::poll(both.as_mut_ptr(), 2, -1) } < 0 {
            let error = io::Error::last_os_error();
            if error.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return Err(error);
        }
        let [from_server, from_signal] = both;
        if from_signal.revents != 0 {
            return Ok(());
        }
        if from_server.revents == 0 {
            continue;
        }
        match socket.read(&mut held[len..]) {
            Ok(0) => return Ok(()),
            Ok(read) => len += read,
            Err(error) if error.kind() == io::ErrorKind::Interrupted => {}
            // 저쪽이 갑자기 죽은 것도 닫은 것이다.
            Err(error) if error.kind() == io::ErrorKind::ConnectionReset => return Ok(()),
            Err(error) => return Err(error),
        }
        if len == held.len() {
            orders.follow(Order::read(held).map_err(io::Error::other)?);
            len = 0;
        }
    }
}

/// 막아 둔 SIGINT · SIGTERM · SIGHUP 을 읽을 수 있는 fd.
fn stop_signals() -> io::Result<OwnedFd> {
    // SAFETY: 비트 묶음은 `sigemptyset`이 채우고, 받은 fd 는 이 함수만 안다.
    unsafe {
        let mut stop = core::mem::zeroed();
        libc::sigemptyset(&mut stop);
        for signal in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
            libc::sigaddset(&mut stop, signal);
        }
        let fd = libc::signalfd(-1, &stop, libc::SFD_CLOEXEC);
        if fd < 0 { Err(io::Error::last_os_error()) } else { Ok(OwnedFd::from_raw_fd(fd)) }
    }
}
