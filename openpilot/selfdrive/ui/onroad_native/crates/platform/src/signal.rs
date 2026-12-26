//! msgq 가 스레드를 깨우는 신호.

use core::marker::PhantomData;
use core::ptr;

/// 살아 있는 동안 이 스레드는 새 메시지에 깨지 않는다. msgq 는 메시지마다 구독한 스레드에 SIGUSR2 를 보내므로,
/// 메시지가 아닌 것을 기다릴 때는 초당 수백 번 헛되이 깬다. 막은 동안 온 것은 버릴 때 한 번에 받는다.
pub struct Undisturbed {
    before: libc::sigset_t,
    /// 막은 스레드에서 풀어야 한다
    _thread: PhantomData<*const ()>,
}

impl Undisturbed {
    #[allow(clippy::new_without_default)]
    pub fn new() -> Self {
        // SAFETY: 비트 묶음이라 0 으로 채운 값이 올바르다. 두 함수는 이 두 값만 읽고 쓰며, 있는 신호를 막는 일은
        // 실패하지 않는다.
        unsafe {
            let (mut wakeup, mut before) = (core::mem::zeroed(), core::mem::zeroed());
            libc::sigemptyset(&mut wakeup);
            libc::sigaddset(&mut wakeup, libc::SIGUSR2);
            libc::pthread_sigmask(libc::SIG_BLOCK, &wakeup, &mut before);
            Self { before, _thread: PhantomData }
        }
    }
}

impl Drop for Undisturbed {
    fn drop(&mut self) {
        // SAFETY: 막기 전에 받아 둔 값을 되돌린다.
        unsafe { libc::pthread_sigmask(libc::SIG_SETMASK, &self.before, ptr::null_mut()) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn is_waiting() -> bool {
        // SAFETY: 비트 묶음을 커널이 채우고 읽기만 한다.
        unsafe {
            let mut waiting = core::mem::zeroed();
            libc::sigpending(&mut waiting);
            libc::sigismember(&waiting, libc::SIGUSR2) == 1
        }
    }

    #[test]
    fn a_wakeup_waits_until_the_end() {
        // SAFETY: 이 프로세스의 다른 시험은 이 신호를 쓰지 않는다. 무시하게 해 두어야 풀 때 죽지 않는다.
        unsafe { libc::signal(libc::SIGUSR2, libc::SIG_IGN) };
        let quiet = Undisturbed::new();
        // SAFETY: 자기 스레드에 보낸다.
        unsafe { libc::raise(libc::SIGUSR2) };
        assert!(is_waiting());
        drop(quiet);
        assert!(!is_waiting());
        // SAFETY: 위와 같다. 이제 막혀 있지 않으니 남지 않는다.
        unsafe { libc::raise(libc::SIGUSR2) };
        assert!(!is_waiting());
    }
}
