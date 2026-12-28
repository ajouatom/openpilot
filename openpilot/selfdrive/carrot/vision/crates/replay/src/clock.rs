//! 기록의 시각을 화면에 적을 날짜와 시각으로 바꾼다.

use model::Clock;

const MINUTE_NS: u64 = 60_000_000_000;
/// 2020-01-01. 이보다 앞서면 기기의 시계가 맞기 전이다.
const EARLIEST_NS: u64 = 1_577_836_800_000_000_000;

/// 1970년부터의 시각(ns)을 `zone_minutes`만큼 앞선 곳의 시각으로. 믿을 수 없는 시각이면 없다.
pub fn local(wall_ns: u64, zone_minutes: i32) -> Option<Clock> {
    if wall_ns < EARLIEST_NS {
        return None;
    }
    let minutes = (wall_ns / MINUTE_NS) as i64 + i64::from(zone_minutes);
    let (days, minute) = (minutes.div_euclid(1440), minutes.rem_euclid(1440));
    let (month, day) = month_and_day(days);
    Some(Clock {
        hour: (minute / 60) as u8,
        minute: (minute % 60) as u8,
        month,
        day,
        // 1970-01-01 은 목요일이다.
        weekday: (days + 4).rem_euclid(7) as u8,
    })
}

/// 1970-01-01 부터 센 날의 월과 일. 3월 1일에 시작하는 해로 세면 윤일이 늘 끝에 온다.
fn month_and_day(days: i64) -> (u8, u8) {
    let days = days + 719_468;
    let era_day = days.rem_euclid(146_097);
    let year = (era_day - era_day / 1460 + era_day / 36_524 - era_day / 146_096) / 365;
    let year_day = era_day - (365 * year + year / 4 - year / 100);
    let month = (5 * year_day + 2) / 153;
    let day = year_day - (153 * month + 2) / 5 + 1;
    ((if month < 10 { month + 3 } else { month - 9 }) as u8, day as u8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dates_and_hours_follow_the_zone() {
        let at = |seconds: u64, zone| local(seconds * 1_000_000_000, zone).unwrap();
        // 2026-12-24 15:30 UTC 는 한국의 12월 25일 0시 30분, 금요일이다.
        let christmas = Clock { hour: 0, minute: 30, month: 12, day: 25, weekday: 5 };
        assert_eq!(at(1_798_126_200, 540), christmas);
        let leap = Clock { hour: 23, minute: 59, month: 2, day: 29, weekday: 4 };
        assert_eq!(at(1_709_251_140, 0), leap);
        assert_eq!(local(1_000_000_000, 540), None);
    }
}
