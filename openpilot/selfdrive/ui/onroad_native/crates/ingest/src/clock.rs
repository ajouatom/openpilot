use model::Clock;

use crate::files::Now;

#[repr(C)]
struct RawNow {
    monotonic_s: f64,
    hour: u8,
    minute: u8,
    month: u8,
    day: u8,
    weekday: u8,
}

unsafe extern "C" {
    safe fn ingest_now() -> RawNow;
}

/// 기기의 지금 시각. `FileReader::spawn`에 넘긴다.
pub fn now() -> Now {
    let RawNow { monotonic_s, hour, minute, month, day, weekday } = ingest_now();
    Now { monotonic_s, local: Clock { hour, minute, month, day, weekday } }
}
