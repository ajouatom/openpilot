//! 화면을 그리는 쪽. 부르는 스레드를 기다리게 하지 않는다. 버퍼가 모자라면 그 장만 건너뛴다.

use std::io;
use std::os::fd::{AsFd, AsRawFd, OwnedFd};
use std::ptr::NonNull;

use crate::wire::{self, Filled, Freed, Hello, Layout, MAX_BUFFERS, Received};

/// 녹화 프로세스와 이어진 줄. 버리면 녹화가 끝나고 저쪽이 파일을 마무리한다.
pub struct Link {
    socket: OwnedFd,
    ready: Option<Ready>,
}

struct Ready {
    layout: Layout,
    buffers: Vec<Mapped>,
    free: Vec<usize>,
}

impl Link {
    pub fn new(socket: OwnedFd) -> Self {
        Self { socket, ready: None }
    }

    /// 저쪽에서 온 것을 모두 읽는다. 준비가 끝났으면 그림의 모양을 준다. 저쪽이 끝났으면 오류다.
    pub fn poll(&mut self) -> io::Result<Option<Layout>> {
        loop {
            match &mut self.ready {
                None => match wire::receive::<Hello>(self.socket.as_fd())? {
                    Received::Message(hello, fds) => self.ready = Some(Ready::new(&hello, fds)?),
                    Received::Nothing => return Ok(None),
                    Received::Closed => return Err(closed()),
                },
                Some(ready) => match wire::receive::<Freed>(self.socket.as_fd())? {
                    Received::Message(Freed { index }, _) => ready.give_back(index as usize)?,
                    Received::Nothing => return Ok(Some(ready.layout)),
                    Received::Closed => return Err(closed()),
                },
            }
        }
    }

    /// 녹화가 되고 있다.
    pub fn ready(&self) -> bool {
        self.ready.is_some()
    }

    /// 지금 보낼 수 있다.
    pub fn has_room(&self) -> bool {
        self.ready.as_ref().is_some_and(|ready| !ready.free.is_empty())
    }

    /// 그림 한 장을 넘긴다. `at_ns`는 화면에 나간 때다. 빈 버퍼가 없으면 건너뛴다.
    pub fn send(&mut self, picture: &[u8], at_ns: u64) -> io::Result<()> {
        let Some(ready) = &mut self.ready else { return Ok(()) };
        let Some(index) = ready.free.pop() else { return Ok(()) };
        ready.buffers[index].write(picture);
        wire::send(self.socket.as_fd(), &Filled { index: index as u64, at_us: at_ns / 1000 }, &[])
    }
}

impl Ready {
    fn new(hello: &Hello, fds: Vec<OwnedFd>) -> io::Result<Self> {
        let count = hello.count as usize;
        if hello.version != wire::VERSION || !(1..=MAX_BUFFERS).contains(&count) || fds.len() != count {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "녹화 프로그램의 판이 다릅니다"));
        }
        let len = hello.layout.len as usize;
        let buffers = fds.iter().map(|fd| Mapped::new(fd, len)).collect::<io::Result<_>>()?;
        Ok(Self { layout: hello.layout, buffers, free: (0..count).collect() })
    }

    fn give_back(&mut self, index: usize) -> io::Result<()> {
        if index >= self.buffers.len() || self.free.contains(&index) {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "녹화 버퍼의 번호가 맞지 않습니다"));
        }
        self.free.push(index);
        Ok(())
    }
}

fn closed() -> io::Error {
    io::Error::new(io::ErrorKind::BrokenPipe, "녹화 프로그램이 끝났습니다")
}

/// 녹화 프로세스와 함께 보는 메모리.
struct Mapped {
    at: NonNull<u8>,
    len: usize,
}

impl Mapped {
    fn new(fd: &OwnedFd, len: usize) -> io::Result<Self> {
        let protection = libc::PROT_READ | libc::PROT_WRITE;
        // SAFETY: 커널이 자리를 고르게 해서 있던 메모리를 덮지 않는다.
        let at = unsafe {
            libc::mmap(std::ptr::null_mut(), len, protection, libc::MAP_SHARED, fd.as_raw_fd(), 0)
        };
        if at == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        NonNull::new(at.cast()).map(|at| Self { at, len }).ok_or_else(closed)
    }

    fn write(&mut self, bytes: &[u8]) {
        assert!(bytes.len() <= self.len);
        // SAFETY: 길이를 확인했고, 저쪽은 이 버퍼를 돌려준 뒤 건드리지 않는다.
        unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), self.at.as_ptr(), bytes.len()) };
    }
}

impl Drop for Mapped {
    fn drop(&mut self) {
        // SAFETY: 우리가 붙였고 다시 쓰지 않는다.
        unsafe { libc::munmap(self.at.as_ptr().cast(), self.len) };
    }
}
