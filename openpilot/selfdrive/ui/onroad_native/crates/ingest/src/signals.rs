//! 스레드가 받을 신호. 그리는 스레드는 msgq 가 깨우는 SIGUSR2 만 받는다.

unsafe extern "C" {
    safe fn ingest_block_stop_signals();
}

/// 끝내라는 신호(SIGINT · SIGTERM · SIGHUP)를 부른 스레드와 그 스레드가 만드는 스레드가 받지 않게 한다.
/// 파이썬의 메인 스레드가 받아 차례대로 끝낸다.
pub fn block_stop_signals() {
    ingest_block_stop_signals();
}
