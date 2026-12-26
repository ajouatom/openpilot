use core::fmt::Write;

use crate::layout::Row;

/// a 에서 b 까지 k 만큼 간 값.
pub fn lerp(a: f32, b: f32, k: f32) -> f32 {
    a + (b - a) * k
}

/// `from`에서 0, `to`에서 1 이 되는 비율.
pub fn share(value: f32, from: f32, to: f32) -> f32 {
    ((value - from) / (to - from)).clamp(0.0, 1.0)
}

/// JS 의 Math.round 와 같다. 딱 절반이면 위로 올린다.
pub fn round(value: f32) -> i32 {
    (value + 0.5).floor() as i32
}

/// 999m 까지는 미터, 그 뒤는 소수 한 자리 킬로미터. 기존 UI 의 파이썬 서식과 같은 값이 나온다.
pub fn distance_text(meters: f32) -> Row {
    let mut out = Row::new();
    let _ = match meters {
        m if m < 0.0 || m.is_nan() => Ok(()),
        m if m < 1000.0 => write!(out, "{}m", round(m)),
        m => write!(out, "{:.1}km", f64::from(m) / 1000.0),
    };
    out
}

/// 1609m 까지는 피트, 그 뒤는 소수 한 자리 마일.
pub fn miles_text(meters: f32) -> Row {
    let mut out = Row::new();
    let _ = match f64::from(meters) {
        m if m < 0.0 || m.is_nan() => Ok(()),
        m if m < 1609.0 => write!(out, "{}ft", (m * 3.28084) as i32),
        m => write!(out, "{:.1}mi", m / 1609.344),
    };
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances_match_the_python_format() {
        for (meters, text) in [
            (-1.0, ""),
            (0.4, "0m"),
            (999.4, "999m"),
            (1250.0, "1.2km"),
            (1450.0, "1.4km"),
            (12345.0, "12.3km"),
        ] {
            assert_eq!(distance_text(meters).as_str(), text);
        }
        for (meters, text) in [(100.0, "328ft"), (1608.0, "5275ft"), (3218.7, "2.0mi")] {
            assert_eq!(miles_text(meters).as_str(), text);
        }
    }
}
