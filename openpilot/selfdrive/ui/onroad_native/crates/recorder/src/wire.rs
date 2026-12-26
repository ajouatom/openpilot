//! 두 프로세스가 유닉스 소켓(SEQPACKET)으로 주고받는 것. 한 번에 한 묶음이 통째로 간다.

use std::io;
use std::mem::{size_of, zeroed};
use std::os::fd::{AsRawFd, BorrowedFd, FromRawFd, OwnedFd, RawFd};

/// NV12 한 장이 메모리에 놓이는 모양.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Layout {
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    /// 색 평면이 시작하는 바이트
    pub uv_offset: u32,
    /// 버퍼 전체의 바이트 수
    pub len: u32,
}

/// 화면 쪽으로: 준비가 끝났다. 버퍼들의 fd 가 함께 간다.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Hello {
    pub version: u32,
    pub count: u32,
    pub layout: Layout,
}

/// 화면 쪽으로: 이 버퍼를 다시 써도 된다.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Freed {
    pub index: u32,
}

/// 녹화 쪽으로: 이 버퍼에 그림을 적었다.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Filled {
    pub index: u64,
    pub at_us: u64,
}

pub const VERSION: u32 = 1;
pub const MAX_BUFFERS: usize = 16;

/// 숫자로만 된 구조체. 어떤 바이트를 담아도 올바르다.
///
/// # Safety
/// 정수 칸만 있고 칸 사이에 빈 바이트가 없어야 한다.
pub unsafe trait Plain: Copy + Default {}
// SAFETY: 넷 모두 같은 크기의 정수로만 되어 있다.
unsafe impl Plain for Hello {}
// SAFETY: 위와 같다.
unsafe impl Plain for Freed {}
// SAFETY: 위와 같다.
unsafe impl Plain for Filled {}

/// fd 를 담을 자리. `cmsghdr`에 맞춰 줄을 세운다.
#[repr(C, align(8))]
struct Attached([u8; 128]);

const _: () = assert!(size_of::<libc::cmsghdr>() + MAX_BUFFERS * size_of::<RawFd>() <= size_of::<Attached>());

fn retry(mut call: impl FnMut() -> isize) -> io::Result<usize> {
    loop {
        if let Ok(count) = usize::try_from(call()) {
            return Ok(count);
        }
        let error = io::Error::last_os_error();
        if error.kind() != io::ErrorKind::Interrupted {
            return Err(error);
        }
    }
}

/// 기다리지 않고 보낸다. 받는 쪽이 끝났으면 오류다.
pub fn send<T: Plain>(socket: BorrowedFd<'_>, message: &T, fds: &[BorrowedFd<'_>]) -> io::Result<()> {
    assert!(fds.len() <= MAX_BUFFERS);
    let mut attached = Attached([0; 128]);
    let mut part =
        libc::iovec { iov_base: std::ptr::from_ref(message).cast_mut().cast(), iov_len: size_of::<T>() };
    // SAFETY: 숫자와 포인터뿐이라 0 이 올바른 값이다.
    let mut header: libc::msghdr = unsafe { zeroed() };
    header.msg_iov = &mut part;
    header.msg_iovlen = 1;
    if !fds.is_empty() {
        let bytes = size_of_val(fds) as u32;
        header.msg_control = attached.0.as_mut_ptr().cast();
        // SAFETY: 셈만 한다. 자리가 넉넉한 것은 위에서 확인했다.
        header.msg_controllen = unsafe { libc::CMSG_SPACE(bytes) } as usize;
        // SAFETY: 방금 채운 머리말이라 첫 칸이 `attached` 안에 있고, `BorrowedFd`는 정수 하나와 모양이 같다.
        unsafe {
            let first = libc::CMSG_FIRSTHDR(&header);
            (*first).cmsg_level = libc::SOL_SOCKET;
            (*first).cmsg_type = libc::SCM_RIGHTS;
            (*first).cmsg_len = libc::CMSG_LEN(bytes) as usize;
            std::ptr::copy_nonoverlapping(
                fds.as_ptr().cast::<u8>(),
                libc::CMSG_DATA(first),
                size_of_val(fds),
            );
        }
    }
    let flags = libc::MSG_DONTWAIT | libc::MSG_NOSIGNAL;
    // SAFETY: 머리말이 가리키는 것은 모두 이 함수가 끝날 때까지 살아 있다.
    retry(|| unsafe { libc::sendmsg(socket.as_raw_fd(), &header, flags) }).map(drop)
}

#[derive(Debug)]
pub enum Received<T> {
    Message(T, Vec<OwnedFd>),
    Nothing,
    /// 저쪽이 끝났다
    Closed,
}

/// 기다리지 않고 한 묶음을 받는다.
pub fn receive<T: Plain>(socket: BorrowedFd<'_>) -> io::Result<Received<T>> {
    let mut message = T::default();
    let mut attached = Attached([0; 128]);
    let mut part = libc::iovec { iov_base: std::ptr::from_mut(&mut message).cast(), iov_len: size_of::<T>() };
    // SAFETY: 숫자와 포인터뿐이라 0 이 올바른 값이다.
    let mut header: libc::msghdr = unsafe { zeroed() };
    header.msg_iov = &mut part;
    header.msg_iovlen = 1;
    header.msg_control = attached.0.as_mut_ptr().cast();
    header.msg_controllen = size_of::<Attached>();
    let flags = libc::MSG_DONTWAIT | libc::MSG_CMSG_CLOEXEC;
    // SAFETY: 받을 자리 둘 다 길이를 바르게 적었고, `T`는 어떤 바이트든 담을 수 있다.
    let count = match retry(|| unsafe { libc::recvmsg(socket.as_raw_fd(), &mut header, flags) }) {
        Ok(count) => count,
        Err(error) if error.kind() == io::ErrorKind::WouldBlock => return Ok(Received::Nothing),
        Err(error) if error.kind() == io::ErrorKind::ConnectionReset => return Ok(Received::Closed),
        Err(error) => return Err(error),
    };
    // 받은 fd 는 묶음이 이상해도 닫히도록 먼저 챙긴다.
    let mut fds = Vec::new();
    // SAFETY: 커널이 채운 머리말을 따라가고, 받은 fd 는 여기서 한 번만 가진다.
    unsafe {
        let mut next = libc::CMSG_FIRSTHDR(&header);
        while let Some(found) = next.as_ref() {
            if found.cmsg_level == libc::SOL_SOCKET && found.cmsg_type == libc::SCM_RIGHTS {
                let bytes = found.cmsg_len - libc::CMSG_LEN(0) as usize;
                let first = libc::CMSG_DATA(next).cast::<RawFd>();
                let one = |i| OwnedFd::from_raw_fd(first.add(i).read_unaligned());
                fds.extend((0..bytes / size_of::<RawFd>()).map(one));
            }
            next = libc::CMSG_NXTHDR(&header, next);
        }
    }
    match count {
        0 => Ok(Received::Closed),
        _ if count == size_of::<T>() && header.msg_flags & (libc::MSG_TRUNC | libc::MSG_CTRUNC) == 0 => {
            Ok(Received::Message(message, fds))
        }
        _ => Err(io::Error::new(io::ErrorKind::InvalidData, "녹화 소켓의 묶음이 맞지 않습니다")),
    }
}

/// 이어진 소켓 한 쌍. 시험에 쓴다. 기기에서는 파이썬이 만든다.
#[cfg(test)]
pub fn pair() -> (OwnedFd, OwnedFd) {
    let mut fds = [0; 2];
    let kind = libc::SOCK_SEQPACKET | libc::SOCK_CLOEXEC;
    // SAFETY: 두 칸을 받을 자리를 주고, 받은 fd 는 한 번만 가진다.
    unsafe {
        assert_eq!(libc::socketpair(libc::AF_UNIX, kind, 0, fds.as_mut_ptr()), 0);
        (OwnedFd::from_raw_fd(fds[0]), OwnedFd::from_raw_fd(fds[1]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::fd::AsFd;

    #[test]
    fn messages_carry_numbers_and_files() {
        let (near, far) = pair();
        assert!(matches!(receive::<Freed>(far.as_fd()).unwrap(), Received::Nothing));
        let hello = Hello { version: VERSION, count: 2, layout: Layout { width: 4, ..Layout::default() } };
        send(near.as_fd(), &hello, &[near.as_fd(), far.as_fd()]).unwrap();
        send(near.as_fd(), &hello, &[]).unwrap();
        for files in [2, 0] {
            let Received::Message(got, fds) = receive::<Hello>(far.as_fd()).unwrap() else { panic!() };
            assert_eq!((got, fds.len()), (hello, files));
        }
        send(near.as_fd(), &Freed { index: 1 }, &[]).unwrap();
        assert!(receive::<Hello>(far.as_fd()).is_err());
        drop(near);
        assert!(matches!(receive::<Freed>(far.as_fd()).unwrap(), Received::Closed));
        assert!(send(far.as_fd(), &Freed { index: 1 }, &[]).is_err());
    }
}
