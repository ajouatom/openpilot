//! 녹화 프로세스의 한 바퀴: 그림을 받아 압축기에 넣고, 나온 것을 파일에 적는다.

use std::io;
use std::os::fd::{AsFd, AsRawFd, OwnedFd};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use crate::encoder::{Encoder, Event};
use crate::mp4::Recording;
use crate::wire::{self, Filled, Freed, Hello, Received};

/// 무엇을 어디에 녹화할지.
#[derive(Clone, Debug)]
pub struct Plan {
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    /// 초당 비트 수
    pub bitrate: u32,
    pub folder: PathBuf,
}

/// 넣은 그림이 이만큼 나오지 않으면 압축 칩이 멈춘 것으로 본다. 주행 영상과 나눠 쓰므로 넉넉히 기다린다.
const STUCK_AFTER: Duration = Duration::from_secs(if cfg!(test) { 1 } else { 5 });

/// 기기의 압축 칩으로 녹화한다. 저쪽이 소켓을 닫을 때까지 돌아오지 않는다.
#[cfg(vidc)]
pub fn run(socket: OwnedFd, plan: &Plan) -> io::Result<()> {
    record(socket, crate::encoder::Chip::open(plan)?, plan)
}

/// PC 에는 압축 칩이 없다.
#[cfg(not(vidc))]
pub fn run(_: OwnedFd, _: &Plan) -> io::Result<()> {
    Err(io::Error::new(io::ErrorKind::Unsupported, "영상 압축 칩이 없습니다"))
}

/// 잘못되어도 그때까지 적은 파일은 마무리한다.
pub fn record(socket: OwnedFd, encoder: impl Encoder, plan: &Plan) -> io::Result<()> {
    let mut recording = Recording::new(plan.folder.clone(), [plan.width, plan.height])?;
    let mut work = Loop { socket, encoder, inside: 0, fed: 0, moved: Instant::now() };
    let result = work.turn(&mut recording);
    let closed = recording.finish();
    eprintln!("screen recorder: {} pictures", work.fed);
    result.and(closed)
}

struct Loop<E> {
    socket: OwnedFd,
    encoder: E,
    /// 압축기가 갖고 있는 그림의 수
    inside: usize,
    /// 넣은 그림의 수
    fed: u64,
    /// 압축기가 마지막으로 무언가 한 때
    moved: Instant,
}

impl<E: Encoder> Loop<E> {
    fn turn(&mut self, recording: &mut Recording) -> io::Result<()> {
        let inputs = self.encoder.inputs();
        let count = inputs.len();
        let hello = Hello { version: wire::VERSION, count: count as u32, layout: self.encoder.layout() };
        if wire::send(self.socket.as_fd(), &hello, &inputs).is_err() {
            // 칩을 여는 사이 녹화를 껐다.
            return Ok(());
        }
        drop(inputs);
        let mut open = true;
        loop {
            self.wait(open)?;
            while open {
                match wire::receive::<Filled>(self.socket.as_fd())? {
                    Received::Message(Filled { index, at_us }, _) => {
                        let index = usize::try_from(index).ok().filter(|index| *index < count);
                        let index = index.ok_or_else(|| io::Error::other("없는 녹화 버퍼입니다"))?;
                        if self.inside == 0 {
                            self.moved = Instant::now();
                        }
                        self.encoder.submit(index, at_us)?;
                        self.inside += 1;
                        self.fed += 1;
                    }
                    Received::Nothing => break,
                    // 넣은 것이 없으면 나올 것도 없다.
                    Received::Closed if self.fed == 0 => return Ok(()),
                    Received::Closed => {
                        open = false;
                        self.moved = Instant::now();
                        self.encoder.finish()?;
                    }
                }
            }
            while let Some(event) = self.encoder.event()? {
                self.moved = Instant::now();
                match event {
                    Event::Freed(index) => {
                        self.inside = self.inside.saturating_sub(1);
                        // 저쪽이 막 끝났으면 다음 바퀴에서 안다.
                        let _ = wire::send(self.socket.as_fd(), &Freed { index: index as u32 }, &[]);
                    }
                    Event::Config(bytes) => recording.configure(bytes),
                    Event::Unit(bytes, at_us) => recording.add(bytes, at_us)?,
                    Event::End => return Ok(()),
                }
            }
            if (self.inside > 0 || !open) && self.moved.elapsed() >= STUCK_AFTER {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "영상 압축이 멈췄습니다"));
            }
        }
    }

    /// 어느 쪽이든 일이 생길 때까지 잔다.
    fn wait(&self, open: bool) -> io::Result<()> {
        let ask = |fd, events| libc::pollfd { fd, events, revents: 0 };
        let encoder = ask(self.encoder.waker().as_raw_fd(), libc::POLLIN | libc::POLLOUT);
        // 음수인 fd 는 보지 않는다.
        let socket = ask(if open { self.socket.as_raw_fd() } else { -1 }, libc::POLLIN);
        let mut both = [encoder, socket];
        // SAFETY: 두 칸을 주고 두 칸이라고 적었다.
        let found = unsafe { libc::poll(both.as_mut_ptr(), 2, STUCK_AFTER.as_millis() as i32) };
        if found < 0 {
            let error = io::Error::last_os_error();
            return if error.kind() == io::ErrorKind::Interrupted { Ok(()) } else { Err(error) };
        }
        let [encoder, _] = both;
        if encoder.revents != 0 && encoder.revents & (libc::POLLIN | libc::POLLOUT) == 0 {
            return Err(io::Error::other("영상 압축 칩이 오류를 알렸습니다"));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
