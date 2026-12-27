//! 이 프로그램이 도는 기기와 그 안에서의 차례.

use model::Device;

/// 화면을 고르는 `HARDWARE.get_device_type()`과 같은 파일. PC 에는 없다.
fn name() -> Option<String> {
    std::fs::read_to_string("/sys/firmware/devicetree/base/model").ok().filter(|name| name.contains("comma "))
}

pub fn device() -> Device {
    match name() {
        Some(name) if name.trim_end_matches('\0').ends_with("comma mici") => Device::C4,
        _ => Device::C3,
    }
}

/// 주행 프로그램에 자리를 내준다. 전의 비전 압축기처럼 CPU 0 에서 보통 순서로 돌고, 같은 순서끼리는 뒤로 물러난다.
/// 이 뒤에 만드는 스레드도 따른다. 안 되어도 돌기는 하므로 결과는 보지 않는다.
pub fn step_back() {
    // SAFETY: 부른 스레드의 순서만 바꾼다. 구조체는 0 으로 채운 값이 올바르다.
    unsafe {
        if name().is_some() {
            let mut first: libc::cpu_set_t = core::mem::zeroed();
            libc::CPU_SET(0, &mut first);
            libc::sched_setaffinity(0, size_of::<libc::cpu_set_t>(), &first);
        }
        let normal: libc::sched_param = core::mem::zeroed();
        libc::sched_setscheduler(0, libc::SCHED_OTHER, &normal);
        libc::nice(5);
    }
}

/// CLOCK_MONOTONIC 나노초. 메시지의 `logMonoTime`과 카메라 장면의 시각이 따르는 시계다.
pub fn now_ns() -> u64 {
    let mut now = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: 쓸 수 있는 자리를 준다. 이 시계는 늘 있어 실패하지 않는다.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut now) };
    now.tv_sec as u64 * 1_000_000_000 + now.tv_nsec as u64
}
