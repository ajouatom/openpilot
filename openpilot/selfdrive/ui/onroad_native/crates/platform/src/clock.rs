//! 시계 두 가지. 그리는 시각은 뒤로 가지 않는 시계를, 화면에 적는 시각은 지역 시각을 쓴다.

use model::Clock;

unsafe extern "C" {
    fn tzset();
}

fn read(clock: libc::clockid_t) -> libc::timespec {
    let mut now = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: 쓸 수 있는 자리를 준다. 쓰는 시계 둘은 늘 있어 실패하지 않는다.
    unsafe { libc::clock_gettime(clock, &mut now) };
    now
}

/// CLOCK_MONOTONIC 나노초. 메시지의 `logMonoTime`과 같은 시계다.
pub fn monotonic_ns() -> u64 {
    let now = read(libc::CLOCK_MONOTONIC);
    now.tv_sec as u64 * 1_000_000_000 + now.tv_nsec as u64
}

/// CLOCK_MONOTONIC 초.
pub fn monotonic_s() -> f64 {
    let now = read(libc::CLOCK_MONOTONIC);
    now.tv_sec as f64 + now.tv_nsec as f64 / 1e9
}

/// 지역 시각. 분이 바뀔 때만 시간대 파일을 다시 보므로 프레임마다 불러도 된다.
#[derive(Debug, Default)]
pub struct WallClock {
    minute: Option<i64>,
    shown: Clock,
}

impl WallClock {
    pub fn read(&mut self) -> Clock {
        self.at(read(libc::CLOCK_REALTIME).tv_sec)
    }

    fn at(&mut self, seconds: i64) -> Clock {
        let minute = seconds.div_euclid(60);
        if self.minute != Some(minute) {
            self.minute = Some(minute);
            self.shown = local(seconds);
        }
        self.shown
    }
}

fn local(seconds: i64) -> Clock {
    // SAFETY: 모두 숫자와 포인터라 0 으로 채운 값이 올바르다.
    let mut parts: libc::tm = unsafe { core::mem::zeroed() };
    // SAFETY: 두 주소 모두 부르는 동안 살아 있다. 주행 중에 시간대가 정해질 수 있어 tzset 을 먼저 부른다.
    unsafe {
        tzset();
        libc::localtime_r(&seconds, &mut parts);
    }
    Clock {
        hour: parts.tm_hour as u8,
        minute: parts.tm_min as u8,
        month: parts.tm_mon as u8 + 1,
        day: parts.tm_mday as u8,
        weekday: parts.tm_wday as u8,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn monotonic_clocks_agree_and_never_go_back() {
        let (a, s, b) = (monotonic_ns(), monotonic_s(), monotonic_ns());
        assert!(a <= b);
        assert!(s >= a as f64 / 1e9 - 1e-6 && s <= b as f64 / 1e9 + 1e-6);
    }

    #[test]
    fn local_time_follows_the_minute_and_a_clock_set_back() {
        let mut clock = WallClock::default();
        // 시간대가 15분 단위라 분은 어디서나 15 로 나눈 나머지가 같다.
        let start = 1_766_534_400;
        assert_eq!(clock.at(start).minute % 15, 0);
        assert_eq!(clock.at(start + 59), clock.at(start));
        assert_eq!(clock.at(start + 60).minute % 15, 1);
        assert_eq!(clock.at(start).minute % 15, 0);
    }

    #[test]
    fn local_time_is_a_real_date() {
        let now = WallClock::default().read();
        assert!(now.hour < 24 && now.minute < 60 && now.weekday < 7);
        assert!((1..=12).contains(&now.month) && (1..=31).contains(&now.day));
    }
}
