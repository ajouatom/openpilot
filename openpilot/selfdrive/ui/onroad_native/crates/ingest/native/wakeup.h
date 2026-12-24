// msgq 가 새 메시지를 알리는 신호(SIGUSR2)를 부른 스레드에서 막거나 연다.
#pragma once

#include <csignal>
#include <pthread.h>

inline sigset_t wakeup_signal() {
  sigset_t set;
  sigemptyset(&set);
  sigaddset(&set, SIGUSR2);
  return set;
}

// 살아 있는 동안만 바꾸고 전의 상태로 되돌린다. 만든 스레드에서 없애야 한다.
class WakeupMask {
public:
  explicit WakeupMask(int how) {
    const sigset_t wakeup = wakeup_signal();
    pthread_sigmask(how, &wakeup, &previous_);
  }
  ~WakeupMask() { pthread_sigmask(SIG_SETMASK, &previous_, nullptr); }
  WakeupMask(const WakeupMask &) = delete;
  WakeupMask &operator=(const WakeupMask &) = delete;

private:
  sigset_t previous_;
};
