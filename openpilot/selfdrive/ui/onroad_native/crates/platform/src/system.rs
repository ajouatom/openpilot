//! 신호에 끊겨도 이어 가는 시스템 호출. UI 프로세스에는 SIGUSR2 가 자주 온다.

use std::io;
use std::os::fd::{AsRawFd, BorrowedFd};

/// 끊기면 다시 부른다.
///
/// # Safety
/// `argument`는 `request`가 정한 모양이어야 하고, 그 안의 주소는 커널이 쓸 만큼 유효해야 한다.
pub unsafe fn ioctl<T>(fd: BorrowedFd<'_>, request: u32, argument: &mut T) -> io::Result<i32> {
    loop {
        // SAFETY: fd 는 열려 있고, 나머지는 부르는 쪽의 약속이다.
        let result = unsafe { libc::ioctl(fd.as_raw_fd(), request as _, argument as *mut T) };
        if result >= 0 {
            return Ok(result);
        }
        let error = io::Error::last_os_error();
        if !matches!(error.raw_os_error(), Some(libc::EINTR | libc::EAGAIN)) {
            return Err(error);
        }
    }
}

/// 지금 있는 만큼 읽는다. 막히지 않는 fd 에 읽을 것이 없으면 0.
pub fn read(fd: BorrowedFd<'_>, buffer: &mut [u8]) -> io::Result<usize> {
    loop {
        // SAFETY: 버퍼의 길이만큼만 쓴다.
        let count = unsafe { libc::read(fd.as_raw_fd(), buffer.as_mut_ptr().cast(), buffer.len()) };
        if let Ok(count) = usize::try_from(count) {
            return Ok(count);
        }
        let error = io::Error::last_os_error();
        match error.kind() {
            io::ErrorKind::Interrupted => {}
            io::ErrorKind::WouldBlock => return Ok(0),
            _ => return Err(error),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::os::fd::AsFd;
    use std::os::unix::net::UnixStream;

    #[test]
    fn reading_does_not_wait() {
        let (mut near, far) = UnixStream::pair().unwrap();
        far.set_nonblocking(true).unwrap();
        let mut buffer = [0; 8];
        assert_eq!(read(far.as_fd(), &mut buffer).unwrap(), 0);
        near.write_all(b"abc").unwrap();
        assert_eq!(read(far.as_fd(), &mut buffer).unwrap(), 3);
    }

    #[test]
    fn a_failed_call_tells_why() {
        let (near, _far) = UnixStream::pair().unwrap();
        // SAFETY: 소켓은 모르는 번호를 거절할 뿐 인자를 건드리지 않는다.
        let error = unsafe { ioctl(near.as_fd(), 0, &mut 0_u32) }.unwrap_err();
        assert!(error.raw_os_error().is_some());
    }
}
